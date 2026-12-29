// SPDX-License-Identifier: GPL-3.0-or-later
// cppwrf: ./cppwrf <config.ini> [--set section.key=value ...] | --version
//         ./cppwrf run [WRF run directory | namelist.input] [cppwrf-run options] (also ./cppwrf .../namelist.input):
//         the one-command run of a WRF case, by tools/cppwrf-run
#include <algorithm>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include <unistd.h>

#include "cases/dfi.hpp"
#include "cases/domain_runner.hpp"
#include "cases/ensemble.hpp"
#include "cases/model.hpp"
#include "cases/nest_driver.hpp"
#include "cases/verified_run.hpp"
#include "core/backend.hpp"
#include "core/precision.hpp"
#include "core/tiles.hpp"
#include "io/config.hpp"
#include "io/option_tiers.hpp"
#include "io/verified_combos.hpp"
#ifdef CPPWRF_HAVE_NETCDF
#include "wrf_io/output_queue.hpp"
#endif

using namespace cppwrf;

// One worker of a decomposed run (core/tiles.hpp): the run of a single domain on the worker's patch. The writer
// (patch 0) writes the output in out_dir, the check's reference run in out_dir.ref.
static int run_tile(const io::Config& cfg, const std::string& out_dir, int t) {
  // tiles: the start, the input and the output one tile at a time (tile::Serial); the time steps together
  tile::Serial serial;
  const std::string dir = t >= 0 ? out_dir : out_dir + ".ref";
  cases::Model m = cases::Model::build(cfg);
  cases::DomainRunner r(cfg, m, dir, "d01");
  if (!r.start()) return 3;
  tile::exchange_all();
  serial.unlock();
  for (long n = r.start_step + 1; n <= m.nsteps; ++n) {
    {
      tile::Serial s;
      r.before_step(n);
    }
    {
      tile::Step step;
      m.rk->step(*m.st, *m.tend, *m.base);
    }
    // CUDA graphs (an MPI rank: core/backend.cpp graphs_mode): the host prepares the next step while the device runs
    // this one, as one process does; else (tiles) the step is waited for
    if (!step_graphs_on() || n == m.nsteps) dev_sync();
    tile::Serial s;
    if (!r.after_step(n)) return 3;
  }
  tile::Serial s;
  r.finish();
  return 0;
}

// One process (a build without CPPWRF_MPI, a plain start, or an mpirun of another MPI library than the build links,
// which starts every process as a world of its own): a layout of several ranks (run.ranks, CPPWRF_RANKS) is an error,
// never one process running the whole case (several of them writing the same files)
static void check_one_process(const io::Config& cfg) {
  std::string t = cfg.get_string("run.ranks", "");
  const char* e = std::getenv("CPPWRF_RANKS");
  const bool env = e && *e;
  if (env) t = e;
  if (t.empty()) return;
  const std::string key = env ? "CPPWRF_RANKS" : "run.ranks";
  int px = 0, py = 0;
  if (!tile::parse_ranks(t, px, py))
    throw std::runtime_error(key + ": PxQ (patches along x and y), not '" + t + "'");
  if (long(px) * py == 1) return;
  throw std::runtime_error(key + " = " + t + " needs " + std::to_string(long(px) * py) +
                           " MPI ranks, but this process is the only one (" +
#if defined(CPPWRF_MPI)
                           "does mpirun belong to the MPI library the build links?"
#else
                           "a build without CPPWRF_MPI: cmake -DCPPWRF_MPI=ON, docs/MPI.md"
#endif
                           "); one process: leave it out or 1x1");
}

// cppwrf --check-combination [--build B] [--decomposed] <config.ini> [--set section.key=value ...]: the verified-
// combination check of the run (io/verified_combos.hpp) and the check of its option values (io/verified_options.hpp:
// the FP32 builds) without running it, for this build or the build B (cpu_dp, cuda_dp, cpu_sp, cuda_sp_id,
// cuda_fast). Prints "verified: ..." or "not verified: ..." for the combination, then "options verified: ...",
// "options not verified: ..." or "options not checked: ..." (a build without the rule); exit 0 when both pass.
// cppwrf --check-combination --list FILE: one run per line, tab-separated: build, configuration file, then its --set
// entries (tests/verify/combo_cases_test.py: every suite run of every build); the combination's line of each; exit 1
// when any is not verified. With --options: the option values' line of each instead ("N verified: ..." / "N not
// verified: <build> options: <key>=<value>@<domain>,<domain> ..."). A line whose configuration is refused before the
// check prints "N error: <message>".
static bool check_one_combination(const std::string& build, bool decomposed, const io::Config& cfg,
                                  const std::string& label, int mode) {
  // mode 0: the combination's line (a list); 1: the options' line (a list with --options); 2: both (one run)
  const tile::Options tiles = tile::options(cfg.get_string("run.tiles", "1"));
  const cases::RunCombination c = cases::run_combination(cfg, decomposed || tiles.count() > 1, build);
  bool ok = true;
  if (mode != 1) {
    const io::ComboVerdict v =
        io::combination_verdict(io::verified_combos(), c.build, c.features, c.domains, c.nest_layout);
    std::string why;
    for (const std::string& r : v.reasons) why += (why.empty() ? "" : "; ") + r;
    std::printf("%s%s: %s features %s physics %s%s%s%s%s\n", label.c_str(), v.verified ? "verified" : "not verified",
                c.build.c_str(), io::feature_names(c.features).c_str(), io::domains_text(c.domains).c_str(),
                why.empty() ? "" : ": ", why.c_str(), v.verified || !v.nearest ? "" : "; nearest ",
                v.verified || !v.nearest ? "" : v.nearest->case_name.c_str());
    ok = v.verified;
  }
  if (mode != 0) {
    const std::string ob = cases::option_rule_build(build);
    const char* pre = mode == 2 ? "options " : "";
    if (ob.empty()) {
      std::printf("%s%s%s: %s options (an FP64 build: no rule of data/verified_options.txt)\n", label.c_str(), pre,
                  mode == 2 ? "not checked" : "verified", c.build.c_str());
    } else {
      const std::vector<io::OptionMiss> miss = cases::run_option_misses(c, ob);
      std::string text;
      if (mode == 1) {  // a list: one token per value, <key>=<value>@<domain>,<domain>
        for (const io::OptionMiss& m : miss) {
          text += (text.empty() ? "" : " ") + m.key + "=" + m.value + "@";
          for (std::size_t i = 0; i < m.domains.size(); ++i) text += (i ? "," : "") + std::to_string(m.domains[i]);
        }
      } else {
        text = io::option_misses_text(miss, ob, c.domains.size() > 1);
      }
      std::printf("%s%s%s: %s options%s%s\n", label.c_str(), pre, miss.empty() ? "verified" : "not verified",
                  ob.c_str(), miss.empty() ? "" : ": ", text.c_str());
      ok = ok && miss.empty();
    }
  }
  return ok;
}

static bool check_one_combination(const std::string& build, bool decomposed, const std::string& path,
                                  const std::vector<std::string>& ov, const std::string& label, int mode) {
  return check_one_combination(build, decomposed, io::Config::load(path, ov), label, mode);
}

static int check_combination(int argc, char** argv) {
  std::string build = cases::combo_build(), path, list;
  bool decomposed = false, options = false;
  std::vector<std::string> ov;
  for (int a = 2; a < argc; ++a) {
    const std::string s = argv[a];
    if (s == "--build" && a + 1 < argc) build = argv[++a];
    else if (s == "--options") options = true;
    else if (s == "--list" && a + 1 < argc) list = argv[++a];
    else if (s == "--decomposed") decomposed = true;
    else if (s == "--set" && a + 1 < argc) ov.push_back(argv[++a]);
    else if (s.rfind("--set=", 0) == 0) ov.push_back(s.substr(6));
    else if (path.empty() && s.rfind("--", 0) != 0) path = s;
    else throw std::runtime_error("--check-combination: unknown argument " + s);
  }
  if (!list.empty()) {
    std::FILE* f = std::fopen(list.c_str(), "r");
    if (!f) throw std::runtime_error("--check-combination --list: cannot read " + list);
    bool all = true;
    std::string line;
    int n = 0;
    for (int ch = std::fgetc(f);; ch = std::fgetc(f)) {
      if (ch != '\n' && ch != EOF) {
        line += char(ch);
        continue;
      }
      ++n;
      std::vector<std::string> fields;
      for (std::size_t p = 0;;) {
        const std::size_t t = line.find('\t', p);
        fields.push_back(line.substr(p, t == std::string::npos ? std::string::npos : t - p));
        if (t == std::string::npos) break;
        p = t + 1;
      }
      if (fields.size() >= 2) {
        const std::vector<std::string> sets(fields.begin() + 2, fields.end());
        try {
          all = check_one_combination(fields[0], false, fields[1], sets, std::to_string(n) + " ", options ? 1 : 0) && all;
        } catch (const std::exception& e) {  // a refusal of the configuration itself (parse_nest_specs, a key)
          std::printf("%d error: %s\n", n, e.what());
          all = false;
        }
      }
      line.clear();
      if (ch == EOF) break;
    }
    std::fclose(f);
    return all ? 0 : 1;
  }
  if (path.empty()) throw std::runtime_error("--check-combination: no configuration file");
  const io::Config cfg = io::Config::load(path, ov);
  if (!cases::is_ensemble(cfg)) return check_one_combination(build, decomposed, cfg, "", 2) ? 0 : 1;
  // an ensemble: each member's configuration (cases/ensemble.cpp checks each member so at its start)
  bool all = true;
  const int n = int(cfg.get_int("ensemble.members", 1));
  for (int i = 1; i <= n; ++i)
    all = check_one_combination(build, decomposed, cases::ensemble_member_config(path, ov, cfg, i),
                                "member " + std::to_string(i) + ": ", 2) &&
          all;
  return all ? 0 : 1;
}

static int run(int argc, char** argv, bool mpi) {
  if (argc >= 2 && std::string(argv[1]) == "--check-combination") return check_combination(argc, argv);
  if (argc == 2 && std::string(argv[1]) == "--version") {  // the drop-in tools choose the binary of a mode by it
    // build: the verified-combination key (cpu_dp, cpu_sp, cuda_dp, cuda_sp_id, cuda_fast, ...): the verify tool
    // checks a binary against the build it is given as (tools/verify/verify_my_machine.py)
    std::printf("cppwrf %s commit %s backend %s precision %s build %s\n", CPPWRF_VERSION, CPPWRF_COMMIT,
                backend_name(), precision_name, cases::combo_build().c_str());
    return 0;
  }
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <config.ini> [--set section.key=value ...]\n", argv[0]);
    return 2;
  }
  std::vector<std::string> ov;
  for (int a = 2; a < argc; ++a) {
    std::string s = argv[a];
    if (s == "--set" && a + 1 < argc) ov.push_back(argv[++a]);
    else if (s.rfind("--set=", 0) == 0) ov.push_back(s.substr(6));
    else throw std::runtime_error("unknown argument: " + s);
  }
  io::Config cfg = io::Config::load(argv[1], ov);
  if (!mpi) check_one_process(cfg);
  // an [ensemble] section (cases/ensemble.hpp): every member in this process, or member ensemble.member alone
  if (cases::is_ensemble(cfg)) {
    if (mpi) throw std::runtime_error("ensemble: not in an MPI run (run the members in one process)");
    if (!cfg.has("ensemble.member")) return cases::run_ensemble(argv[1], ov, cfg);
    cfg = cases::ensemble_member_config(argv[1], ov, cfg, int(cfg.get_int("ensemble.member")));
    check_one_process(cfg);  // the member's own run.ranks (ensemble.memberN = run.ranks=...)
  }
  const std::string cname = cfg.get_string("run.case");
  const std::string out_dir = cfg.get_string("output.dir", "out/" + cname);
  // options below the verified tier stop here without cppwrf.allow_unverified (a nested run: per domain, run_nested)
  // domain 1 with input_from_file = .false. in tiles or ranks: no case (a nested run: run_nested)
  if (!cases::has_nests(cfg) && cfg.get_string("run.case") == "real" && !cfg.get_bool("real.input_from_file", true) &&
      (mpi || tile::options(cfg.get_string("run.tiles", "1")).on())) {
    cfg.set("real.parent_input_physics", "other");
    cfg.mark_accessed("real.parent_input_physics");
  }
  if (!cases::has_nests(cfg)) io::check_option_tiers(cfg);
  if (!cases::has_nests(cfg)) cases::input_from_restart(cfg, out_dir, "d01");  // (a nested run: per domain, run_nested)

  const tile::Options tiles = tile::options(cfg.get_string("run.tiles", "1"));
  const std::string ranks = cfg.get_string("run.ranks", "");  // the layout of an MPI run (a known key in every run)
  // digital filter initialisation (src/cases/dfi.hpp): one domain in one patch
  const int dfi = cases::dfi_opt(cfg);
  if (dfi != 0 && (mpi || tiles.on() || cases::has_nests(cfg)))
    throw std::runtime_error("dfi.opt (digital filter initialisation) is supported for one domain in one process "
                             "without run.tiles / run.ranks");
  // the FP32 build's filtered state differs from WRF real*4's (suite cases DFI2 / DFI3 against WRF -r8 only)
  if (dfi != 0 && sizeof(real) == sizeof(float))
    throw std::runtime_error("dfi.opt (digital filter initialisation) is supported in FP64 only (not identical to "
                             "WRF real*4)");
  if (dfi != 0) cases::check_dfi_config(cfg);
  // the verified combinations (io/verified_combos.hpp): a run whose physics and composition no suite case compares
  // with WRF stops without cppwrf.allow_unverified, when its first model is built (after the specific refusals
  // above, a nested run's domain checks and each scheme's own checks of the configuration)
  cases::arm_run_combination(cfg, tiles.count() > 1 || mpi);
  // an MPI run's halo transport: device buffers to a GPU-aware MPI, or pinned host buffers (docs/MPI.md)
  const std::string gpu_aware = cfg.get_string("run.gpu_aware_mpi", "auto");
#ifdef CPPWRF_HAVE_NETCDF
  // a decomposed run writes its files in the model's thread (output.write_queue_mb has no effect)
  if (mpi || tiles.on()) wrf_io::output_queue::forbid();
#endif
  if (mpi) {  // several MPI ranks: each is the worker of one patch (docs/MPI.md)
    if (tiles.on()) throw std::runtime_error("run.tiles: an MPI run has one patch per rank (run.ranks)");
    const bool nests = cases::has_nests(cfg);  // every domain in the same P x Q patches
    return tile::mpi_run(ranks, gpu_aware,
                         [&](int t) { return nests ? cases::run_nested(cfg, out_dir) : run_tile(cfg, out_dir, t); });
  }
  if (tiles.on()) {
    const bool nests = cases::has_nests(cfg);
    if (nests && tiles.check) throw std::runtime_error("CPPWRF_TILE_CHECK: not with nests");
    return tile::run(tiles, [&](int t) { return nests ? cases::run_nested(cfg, out_dir) : run_tile(cfg, out_dir, t); });
  }

  if (cases::has_nests(cfg)) {
    return cases::run_nested(cfg, out_dir);
  }

  // DFI: the forecast model of the filtered start (DFL: the forecast's diffusion options); the run's keys it read
  const io::Config cfg_f = dfi != 0 ? cases::dfi_forecast_config(cfg) : io::Config{};
  cases::Model m = cases::Model::build(dfi != 0 ? cfg_f : cfg);
  if (dfi != 0) {
    cases::run_dfi(cfg, cfg_f, m);
    const std::vector<std::string> unread = cfg_f.unaccessed_keys();
    for (const auto& [k, v] : cfg.entries())
      if (std::find(unread.begin(), unread.end(), k) == unread.end()) cfg.mark_accessed(k);
  }
  cases::DomainRunner r(cfg, m, out_dir, "d01");
  if (!r.start()) return 3;

  // CUDA graphs: the host prepares step n + 1 while the device runs step n (every read of device data waits for
  // it; the step's fatal checks are read once the next step is launched); the last step is waited for
  const bool overlap = step_graphs_on();
  for (long n = r.start_step + 1; n <= m.nsteps; ++n) {
    r.before_step(n);
    {
#ifdef CPPWRF_HAVE_NETCDF
      const wrf_io::NcReleased io;  // the time step makes no NetCDF call: the output writer thread may (output_queue)
#endif
      m.rk->step(*m.st, *m.tend, *m.base);
      if (!overlap || n == m.nsteps) dev_sync();
    }
    if (!r.after_step(n)) return 3;
  }
  r.finish();
  return 0;
}

// `cppwrf run ...` and `cppwrf <dir>/namelist.input ...`: hand over to cppwrf-run (python/cppwrf/dropin.py), which
// translates the WRF namelist, runs real.exe's step if needed, picks the build and runs it. Looked for next to this
// binary (an installation's bin/), in ../tools (a build directory inside the source tree), then on PATH; this
// binary's directory is passed as CPPWRF_BIN_DIR so that cppwrf-run finds its sibling builds.
static bool is_namelist_input(const std::string& a) {
  const std::string n = "namelist.input";
  return a.size() >= n.size() && a.compare(a.size() - n.size(), n.size(), n) == 0 &&
         (a.size() == n.size() || a[a.size() - n.size() - 1] == '/');
}
static int exec_run_tool(int argc, char** argv) {
  const bool sub = std::string(argv[1]) == "run";
  std::string dir;
  char buf[PATH_MAX];
  const ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
  if (n > 0) {
    buf[n] = 0;
    dir = buf;
    dir = dir.substr(0, dir.find_last_of('/'));
  }
  std::vector<std::string> cands;
  if (!dir.empty()) {
    cands.push_back(dir + "/cppwrf-run");
    cands.push_back(dir + "/../tools/cppwrf-run");
    if (!std::getenv("CPPWRF_BIN_DIR")) setenv("CPPWRF_BIN_DIR", dir.c_str(), 1);
  }
  std::vector<char*> args;
  args.push_back(const_cast<char*>("cppwrf-run"));
  for (int a = sub ? 2 : 1; a < argc; ++a) args.push_back(argv[a]);
  args.push_back(nullptr);
  for (const std::string& c : cands)
    if (access(c.c_str(), X_OK) == 0) execv(c.c_str(), args.data());
  execvp("cppwrf-run", args.data());
  std::fprintf(stderr, "cppwrf: cppwrf-run not found (next to %s, in ../tools, or on PATH)\n", argv[0]);
  return 2;
}

int main(int argc, char** argv) {
  if (argc >= 2 && (std::string(argv[1]) == "run" || is_namelist_input(argv[1]))) return exec_run_tool(argc, argv);
  int rc = 2;
  try {
    const bool mpi = tile::mpi_start(&argc, &argv);
    rc = run(argc, argv, mpi);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "cppwrf: error: %s\n", e.what());
#ifdef CPPWRF_HAVE_NETCDF
    (void)wrf_io::output_queue::finish();  // the records queued before the error are written, as the synchronous writer had
#endif
    tile::mpi_abort(2);
    rc = 2;
  }
#ifdef CPPWRF_HAVE_NETCDF
  // a writer error that surfaces only now (after a non-finite stop, exit 3, that skipped the drain): an error, 2
  if (!wrf_io::output_queue::finish()) rc = 2;
#endif
  tile::mpi_finish();
  return rc;
}
