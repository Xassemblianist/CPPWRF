// SPDX-License-Identifier: GPL-3.0-or-later
// The writer's batched gathers in a keyed tile::Service scope (core/tiles.hpp Service(key), MGPU6), on 2 x 2 tiles:
// every download in a keyed scope gives the bytes the plain request gives (an unkeyed scope), from the second scope
// with the key on (groups of the first scope's fields), with
//   - groups of one field each (CPPWRF_IO_GATHER_BATCH_MB=1 and 3-D fields of more than 1 MiB) and of several fields
//     (the 2-D fields),
//   - an upload inside the scope (the field's fetched copy is dropped: the next download has the uploaded points),
//   - the fields in another order than the plan's, a field twice, and a field the plan lacks.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <vector>

#include "core/field.hpp"
#include "core/tiles.hpp"

using namespace cppwrf;
static int fails = 0;
static std::mutex m;
#define CHECK(c, ...)                                                                                  \
  do {                                                                                                 \
    if (!(c)) {                                                                                        \
      const std::lock_guard<std::mutex> lk(m);                                                        \
      std::printf("FAIL %s:%d %s: ", __FILE__, __LINE__, #c); std::printf(__VA_ARGS__); std::printf("\n"); \
      ++fails;                                                                                         \
    }                                                                                                  \
  } while (0)

namespace {
struct Whole {
  std::vector<char> b;
  Layout L;
};
Whole get(const void* base) {
  Whole w;
  tile::download(base, w.b, w.L);
  return w;
}
bool same(const Whole& a, const Whole& b) {
  return a.b.size() == b.b.size() && std::memcmp(a.b.data(), b.b.data(), a.b.size()) == 0 && a.L.total == b.L.total &&
         a.L.offset == b.L.offset && a.L.sj == b.L.sj && a.L.sk == b.L.sk;
}
}  // namespace

int main() {
  setenv("CPPWRF_IO_GATHER_BATCH", "1", 0);  // (the environment may set others: the result must not change)
  setenv("CPPWRF_IO_GATHER_BATCH_MB", "1", 0);
  tile::Options o;
  o.px = 2;
  o.py = 2;
  tile::run(o, [&](int t) {
    Grid g;
    g.nx = 46; g.ny = 33; g.nz = 120; g.dx = g.dy = 1000.0; g.bc_x = BC::Specified; g.bc_y = BC::Specified;
    tile::set_domain(g);
    Field3 a(g, Stagger::M, "a"), u(g, Stagger::U, "u"), w(g, Stagger::W, "w");  // 1.4 - 1.5 MiB whole each
    Field2 p(g, Stagger::M, "p"), q(g, Stagger::V, "q"), r(g, Stagger::U, "r"), s(g, Stagger::M, "s");
    auto val = [t](int i, int j, int k, double f) { return f + 1000.0 * k + 37.0 * j + i + 0.25 * t; };
    // every worker its own values everywhere it holds points (an owner's points, the halos' copies differ by t)
    double f = 1;
    for (Field3* x : {&a, &u, &w}) { x->fill_host([&](int i, int j, int k) { return val(i, j, k, f); }); f += 1e5; }
    for (Field2* x : {&p, &q, &r, &s}) { x->fill_host([&](int i, int j, int) { return val(i, j, 0, f); }); f += 1e5; }
    // with 1 MiB groups: a, u, w one each, then p, q, r together
  const std::vector<const void*> order = {a.base(), u.base(), w.base(), p.base(), q.base(), r.base()};
    std::vector<Whole> ref;
    {  // the plain requests (no key)
      tile::Service svc;
      if (!svc.served()) {
        for (const void* b : order) ref.push_back(get(b));
        ref.push_back(get(s.base()));
      }
    }
    for (int scope = 0; scope < 3; ++scope) {
      tile::Service svc("test d01");
      if (svc.served()) continue;
      if (scope < 2) {  // the plan's order (scope 0 records it, scope 1 takes the fields from groups)
        for (std::size_t n = 0; n < order.size(); ++n)
          CHECK(same(get(order[n]), ref[n]), "scope %d: field %zu differs from the plain request", scope, n);
      } else {  // reversed, a field twice, a field the plan lacks
        for (std::size_t n = order.size(); n-- > 0;)
          CHECK(same(get(order[n]), ref[n]), "scope %d (reversed): field %zu differs", scope, n);
        CHECK(same(get(order[0]), ref[0]), "scope %d: the second download of a field differs", scope);
        CHECK(same(get(s.base()), ref.back()), "scope %d: a field outside the plan differs", scope);
      }
    }
    {  // an upload inside the scope: the next download has the uploaded points
      tile::Service svc("test d01");
      if (!svc.served()) {
        Whole x = get(p.base());  // with its group (p, q, r)
        CHECK(same(x, ref[3]), "upload scope: p before the upload differs");
        std::vector<real> h(x.b.size() / sizeof(real));
        std::memcpy(h.data(), x.b.data(), x.b.size());
        for (real& v : h) v = v * 2 + 1;
        tile::upload(p.base(), reinterpret_cast<const char*>(h.data()), x.L);
        Whole y = get(p.base());
        // the domain's points come back (the lateral halo is the edge patches', which upload leaves)
        int bad = 0;
        const Layout& L = y.L;
        for (int j = 0; j < g.ny; ++j)
          for (int i = 0; i < g.nx; ++i) {
            real v;
            std::memcpy(&v, y.b.data() + std::size_t(L.index(i, j, 0)) * sizeof(real), sizeof v);
            if (v != h[std::size_t(L.index(i, j, 0))]) ++bad;
          }
        CHECK(bad == 0, "upload scope: %d points of p are not the uploaded ones (a stale fetched copy)", bad);
        CHECK(same(get(q.base()), ref[4]), "upload scope: q (same group as p) differs");
      }
    }
    return 0;
  });
  if (fails == 0) std::printf("test_tiles_batch: PASS\n");
  return fails == 0 ? 0 : 1;
}
