// SPDX-License-Identifier: GPL-3.0-or-later
// ensemble.mode = batched (core/ensemble_batch.hpp, cases/ensemble.cpp):
//  (a) the rendezvous (every build): members that hand the same launches step after step get one launch per round
//      with every member in it, in member order; a member with an extra launch in a step gets a group of its own
//      (each member's launches stay in its order, the members meet again at the next step); a member that leaves
//      (done or failed) is no longer waited for; a member late beyond the timeout is launched in a later round; an
//      error of a launch is rethrown in the members of that launch only; same_shape keeps the first member's shape;
//  (b) CUDA FP64 / FP32 identity builds: 4 member threads on one stream (mode = batched) launch a 3-D parallel_for
//      and a column_for (with the column work slots of column_for_work) over their own arrays, each with its own
//      coefficients, inside StepScope with a fatal check after the column kernel: every launch of a step one kernel
//      for all members (counted), every member's arrays byte-identical to the same launches of a single run; a fatal
//      code raised by member 3's batched kernel in step 2 stops member 3 only (its own slot, at its own check), the
//      others run all their steps and see none.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "core/backend.hpp"
#include "core/column_work.hpp"
#include "core/ensemble_batch.hpp"
#include "core/precision.hpp"

using namespace cppwrf;
static int fails = 0;
#define CHECK(c, ...)                                                                                       \
  do {                                                                                                      \
    if (!(c)) { std::printf("FAIL %s:%d %s ", __FILE__, __LINE__, #c); std::printf(__VA_ARGS__); std::printf("\n"); ++fails; } \
  } while (0)

// ---- (a) the rendezvous with a recording fire ----
namespace {
struct Log {
  std::vector<std::vector<int>> per_member;  // the keys each member's launches ran, in order
  std::vector<int> group_sizes;
  std::vector<std::vector<int>> group_members;
};
Log* g_log = nullptr;
std::mutex g_log_m;
int g_fail_key = -1;
void fire_rec(const ebatch::Entry* const* es, int n) {
  std::lock_guard<std::mutex> lk(g_log_m);
  std::vector<int> ms;
  for (int q = 0; q < n; ++q) {
    const int key = *static_cast<const int*>(es[q]->functor);
    g_log->per_member[std::size_t(es[q]->member)].push_back(key);
    ms.push_back(es[q]->member);
    if (q > 0 && es[q]->key != es[0]->key) throw std::logic_error("mixed group");
  }
  g_log->group_sizes.push_back(n);
  g_log->group_members.push_back(ms);
  if (*static_cast<const int*>(es[0]->functor) == g_fail_key) throw std::runtime_error("launch failed");
}
const int kKeys[8] = {0, 1, 2, 3, 4, 5, 6, 7};
ebatch::Entry entry(int key) {
  ebatch::Entry e;
  e.key = &kKeys[key];
  e.fire = &fire_rec;
  e.functor = &kKeys[key];
  e.r[0] = 0;
  e.r[1] = 10;
  return e;
}

// members x steps; seq(m, step) gives member m's keys of a step; leave_after(m): its last step (-1: all)
template <class Seq>
void run_members(ebatch::Rendezvous& rv, int nm, int steps, Seq seq, std::vector<int> last, int delay_member = -1,
                 int delay_ms = 0, std::vector<std::string>* errs = nullptr) {
  std::vector<std::thread> th;
  for (int m = 0; m < nm; ++m)
    th.emplace_back([&, m] {
      const ebatch::MemberGuard part(&rv, m);
      for (int s = 0; s < steps; ++s) {
        if (last[std::size_t(m)] >= 0 && s > last[std::size_t(m)]) break;
        const ebatch::StepGuard g(&rv, m);
        for (int key : seq(m, s)) {
          if (m == delay_member && s == 1) std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
          try {
            rv.submit(m, entry(key));
          } catch (const std::exception& e) {
            if (errs) (*errs)[std::size_t(m)] += e.what();
          }
        }
      }
    });
  for (auto& t : th) t.join();
}
}  // namespace

static void test_rendezvous() {
  // lockstep: 4 members, 5 steps of keys 1, 2, 3
  {
    Log log;
    log.per_member.resize(4);
    g_log = &log;
    ebatch::Rendezvous rv(4);
    run_members(rv, 4, 5, [](int, int) { return std::vector<int>{1, 2, 3}; }, {-1, -1, -1, -1});
    const ebatch::Stats st = rv.stats();
    CHECK(st.launches == 15 && st.entries == 60 && st.full == 15 && st.split == 0 && st.timeouts == 0,
          "lockstep: %ld launches %ld entries %ld full %ld split %ld timeouts", st.launches, st.entries, st.full,
          st.split, st.timeouts);
    for (int m = 0; m < 4; ++m) CHECK(log.per_member[std::size_t(m)].size() == 15, "member %d ran %zu", m, log.per_member[std::size_t(m)].size());
    bool ordered = true;
    for (const auto& g : log.group_members)
      for (std::size_t q = 0; q < g.size(); ++q) ordered = ordered && g[q] == int(q);
    CHECK(ordered, "members in member order in every group");
  }
  // divergent: member 2 has an extra key 7 between 1 and 2 in step 1; then all in lockstep again
  {
    Log log;
    log.per_member.resize(4);
    g_log = &log;
    ebatch::Rendezvous rv(4);
    auto seq = [](int m, int s) { return (m == 2 && s == 1) ? std::vector<int>{1, 7, 2, 3} : std::vector<int>{1, 2, 3}; };
    run_members(rv, 4, 4, seq, {-1, -1, -1, -1});
    for (int m = 0; m < 4; ++m) {
      std::vector<int> want;
      for (int s = 0; s < 4; ++s)
        for (int k : seq(m, s)) want.push_back(k);
      CHECK(log.per_member[std::size_t(m)] == want, "member %d's launches in its order", m);
    }
    const ebatch::Stats st = rv.stats();
    CHECK(st.split >= 1 && st.timeouts == 0, "divergent: %ld split rounds, %ld timeouts", st.split, st.timeouts);
    // steps 2 and 3: lockstep again (the last 6 groups have 4 members each)
    bool tail = log.group_sizes.size() >= 6;
    for (std::size_t q = log.group_sizes.size() - 6; tail && q < log.group_sizes.size(); ++q) tail = log.group_sizes[q] == 4;
    CHECK(tail, "the members meet again at the next step");
  }
  // a member that leaves after step 0 and one after step 2: never waited for afterwards
  {
    Log log;
    log.per_member.resize(3);
    g_log = &log;
    ebatch::Rendezvous rv(3);
    run_members(rv, 3, 5, [](int, int) { return std::vector<int>{4, 5}; }, {0, -1, 2});
    CHECK(log.per_member[0].size() == 2 && log.per_member[1].size() == 10 && log.per_member[2].size() == 6,
          "leave: %zu %zu %zu launches", log.per_member[0].size(), log.per_member[1].size(), log.per_member[2].size());
    CHECK(rv.stats().timeouts == 0, "leave: no timeout");
  }
  // a late member (beyond the timeout): launched in a later round, every member's order kept
  {
    Log log;
    log.per_member.resize(3);
    g_log = &log;
    ebatch::Rendezvous rv(3, 50);
    run_members(rv, 3, 3, [](int, int) { return std::vector<int>{1, 2}; }, {-1, -1, -1}, 1, 300);
    for (int m = 0; m < 3; ++m) CHECK((log.per_member[std::size_t(m)] == std::vector<int>{1, 2, 1, 2, 1, 2}), "late: member %d order", m);
    CHECK(rv.stats().timeouts >= 1, "late: a timeout");
  }
  // an error of one launch: rethrown in the members of that launch only (member 1's key 6)
  {
    Log log;
    log.per_member.resize(3);
    g_log = &log;
    g_fail_key = 6;
    ebatch::Rendezvous rv(3);
    std::vector<std::string> errs(3);
    run_members(rv, 3, 2, [](int m, int) { return m == 1 ? std::vector<int>{1, 6} : std::vector<int>{1, 2}; },
                {-1, -1, -1}, -1, 0, &errs);
    CHECK(errs[0].empty() && errs[2].empty() && errs[1].find("launch failed") != std::string::npos,
          "errors: '%s' '%s' '%s'", errs[0].c_str(), errs[1].c_str(), errs[2].c_str());
    g_fail_key = -1;
  }
  {
    ebatch::Rendezvous rv(2);
    CHECK(rv.same_shape({119, 89, 44, 60000000}), "first shape");
    CHECK(rv.same_shape({119, 89, 44, 60000000}), "same shape");
    CHECK(!rv.same_shape({119, 89, 45, 60000000}), "another nz");
  }
  g_log = nullptr;
}

#if defined(CPPWRF_ENSEMBLE_BATCHED) && defined(CPPWRF_GPUCC)
// ---- (b) batched launches on the device against single launches ----
namespace {
constexpr int NX = 37, NY = 23, NZ = 11;
struct K3 {  // a 3-D kernel with a stencil in i and j
  real* out;
  const real* in;
  real c;
  CPPWRF_HD void operator()(int i, int j, int k) const {
    const int p = (k * NY + j) * NX + i;
    const real l = i > 0 ? in[p - 1] : in[p];
    const real n = j + 1 < NY ? in[p + NX] : in[p];
    out[p] = (in[p] * c + l / (real(1) + n * n)) - std::sqrt(std::fabs(l - c));
  }
};
struct K2 {  // a column kernel with work arrays in the column work buffer (column_for_work) and a fatal stop
  static constexpr std::size_t kWorkBytes = sizeof(real) * NZ * 2;
  real* out;
  const real* in;
  real c;
  int raise;  // raises kFatalGodXland at column (3, 2)
  ColumnWork work;
  CPPWRF_HD void operator()(int i, int j) const {
    CPPWRF_COLUMN_SLOTS(work, i, j)
    CPPWRF_COLUMN_ARRAY(real, a, NZ)
    CPPWRF_COLUMN_ARRAY(real, b, NZ)
    for (int k = 0; k < NZ; ++k) a[k] = in[(k * NY + j) * NX + i] * c;
    b[0] = a[0];
    for (int k = 1; k < NZ; ++k) b[k] = b[k - 1] * real(0.5) + a[k] / (real(1) + b[k - 1] * b[k - 1]);
    for (int k = 0; k < NZ; ++k) out[(k * NY + j) * NX + i] = b[k];
    if (raise && i == 3 && j == 2) raise_fatal(kFatalGodXland);
  }
};
struct Member {
  real *in = nullptr, *o3 = nullptr, *o2 = nullptr;
  std::vector<real> h3, h2;
  int code = 0;
};
constexpr std::size_t kN = std::size_t(NX) * NY * NZ;
void setup(Member& m, int id) {
  std::vector<real> h(kN);
  for (std::size_t p = 0; p < kN; ++p) h[p] = real(std::sin(0.37 * double(p) + id) * (1.0 + 0.1 * id));
  m.in = static_cast<real*>(dev_alloc(kN * sizeof(real)));
  m.o3 = static_cast<real*>(dev_alloc(kN * sizeof(real)));
  m.o2 = static_cast<real*>(dev_alloc(kN * sizeof(real)));
  copy_to_dev(m.in, h.data(), kN * sizeof(real));
}
const int kStepKey = 0;
void steps(Member& m, int id, ebatch::Rendezvous* rv) {
  try {
    for (int s = 0; s < 3; ++s) {
      // a model step: StepScope (graphs in a single run; the fatal checks inside it read at the step's end or the
      // next wait), the check after the column kernel as the schemes' drivers make it
      const ebatch::StepGuard g(rv, id);
      StepScope sc(&kStepKey);
      parallel_for(Range3D{0, NX, 0, NY, 0, NZ}, K3{m.o3, m.in, real(1.25) + real(id) / real(7)});
      column_for_work(Range2D{0, NX, 0, NY}, K2{m.o2, m.o3, real(0.75) + real(id) / real(5), id == 2 && s == 1, ColumnWork{}});
      fatal_check();
      parallel_for(Range3D{0, NX, 0, NY, 0, NZ}, K3{m.in, m.o2, real(0.5) - real(id) / real(11)});
      sc.end();
    }
    dev_sync();
    fatal_check();
  } catch (const FatalError& e) {
    m.code = e.code;
    dev_sync();
  }
  m.h3.resize(kN);
  m.h2.resize(kN);
  copy_to_host(m.h3.data(), m.in, kN * sizeof(real));
  copy_to_host(m.h2.data(), m.o2, kN * sizeof(real));
  dev_free(m.in);
  dev_free(m.o3);
  dev_free(m.o2);
}
}  // namespace

static void test_device() {
  constexpr int B = 4;
  column_work_reserve(Range2D{0, NX, 0, NY}, K2::kWorkBytes);
  // single runs, one after the other (this thread's stream, slot 0)
  std::vector<Member> single(B);
  for (int id = 0; id < B; ++id) {
    setup(single[std::size_t(id)], id);
    steps(single[std::size_t(id)], id, nullptr);
  }
  // the batched ensemble: B threads, one stream, slots 1..B
  std::vector<Member> ens(B);
  ebatch::Rendezvous rv(B);
  void* stream = gpu_stream_create();
  const int dev = current_device();
  std::vector<std::thread> th;
  for (int id = 0; id < B; ++id)
    th.emplace_back([&, id] {
      (void)gpuSetDevice(dev);
      set_thread_stream(stream);
      set_thread_graphs(false);
      set_thread_stream_sync(true);
      set_fatal_slot(id + 1);
      {
        const ebatch::MemberGuard part(&rv, id);
        column_work_reserve(Range2D{0, NX, 0, NY}, K2::kWorkBytes);
        setup(ens[std::size_t(id)], id);
        steps(ens[std::size_t(id)], id, &rv);
      }
      release_thread_device();
    });
  for (auto& t : th) t.join();
  gpu_stream_destroy(stream);
  const ebatch::Stats st = rv.stats();
  // steps 1 and 2 of all members batched (member 3 stops in step 2 or 3, at the reading of its check)
  CHECK(st.full >= 6 && st.entries >= 6 * B && st.entries <= 9 * B && st.timeouts == 0,
        "device: %ld kernels for %ld member launches (%ld full, %ld timeouts)", st.launches, st.entries, st.full,
        st.timeouts);
  for (int id = 0; id < B; ++id) {
    const Member& a = single[std::size_t(id)];
    const Member& b = ens[std::size_t(id)];
    if (id != 2) {  // (member 3 stops where its check is read, which graphs move in its single run)
      CHECK(std::memcmp(a.h3.data(), b.h3.data(), kN * sizeof(real)) == 0, "member %d: 3-D field differs from its single run", id);
      CHECK(std::memcmp(a.h2.data(), b.h2.data(), kN * sizeof(real)) == 0, "member %d: column field differs from its single run", id);
    }
    const int want = id == 2 ? int(kFatalGodXland) : 0;
    CHECK(a.code == want && b.code == want, "member %d: fatal codes single %d batched %d (want %d)", id, a.code, b.code, want);
  }
  bool differ = std::memcmp(ens[0].h3.data(), ens[1].h3.data(), kN * sizeof(real)) != 0;
  CHECK(differ, "the members' fields differ from each other");
}
#endif

int main() {
  test_rendezvous();
#if defined(CPPWRF_ENSEMBLE_BATCHED) && defined(CPPWRF_GPUCC)
  test_device();
  std::printf("test_ensemble_batch: rendezvous and device batches (%s)\n", backend_name());
#else
  std::printf("test_ensemble_batch: rendezvous (this build has no batched launches)\n");
#endif
  if (fails) {
    std::printf("test_ensemble_batch: %d FAILED\n", fails);
    return 1;
  }
  std::printf("test_ensemble_batch: OK\n");
  return 0;
}
