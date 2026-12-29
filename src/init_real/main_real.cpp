// SPDX-License-Identifier: GPL-3.0-or-later
// cppwrf_real: WRF real.exe in C++. Reads namelist.input and met_em.d01.<date>.nc, writes wrfinput_d01
// (and wrfbdy_d01 for more than one time).
//   cppwrf_real [--namelist namelist.input] [--met-dir dir] [--out-dir dir] [--precision double|float]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <set>
#include <iostream>
#include <stdexcept>
#include <string>

#include <netcdf.h>

#include "core/data_dir.hpp"
#include "core/strings.hpp"
#include "io/option_tiers.hpp"
#include "init_real/met_em.hpp"
#include "init_real/wrf_io_names.hpp"
#include "init_real/real_domain.hpp"
#include "init_real/real_output.hpp"

using namespace cppwrf::init_real;

namespace fs = std::filesystem;

// A boundary file cppwrf_real wrote: its TITLE (wrfinput has it too), the boundary arrays and their record times.
static bool own_boundary(const fs::path& path) {
  if (!fs::is_regular_file(path)) return false;
  int id, v;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) return false;
  constexpr char title[] = " OUTPUT FROM CPPWRF REAL V4.8.0 PREPROCESSOR";
  char buf[sizeof title]{};
  size_t len;
  const bool ours = nc_inq_attlen(id, NC_GLOBAL, "TITLE", &len) == NC_NOERR && len == sizeof title - 1 &&
                    nc_get_att_text(id, NC_GLOBAL, "TITLE", buf) == NC_NOERR && !std::strcmp(title, buf) &&
                    nc_inq_varid(id, "T_BXS", &v) == NC_NOERR && nc_inq_varid(id, "T_BTXS", &v) == NC_NOERR &&
                    nc_inq_varid(id, "md___nextbdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_", &v) == NC_NOERR;
  nc_close(id);
  return ours;
}

// The file a write to p would reach, through links and through links to a file that is not there yet.
static fs::path write_target(fs::path p) {
  for (int hops = 0; hops < 40; ++hops) {
    const fs::path dir = p.has_parent_path() ? p.parent_path() : fs::path(".");
    if (!fs::is_directory(dir)) throw std::runtime_error("real: no directory " + dir.string() + " for " + p.string());
    p = fs::canonical(dir) / p.filename();
    if (!fs::is_symlink(fs::symlink_status(p))) return p;
    const fs::path t = fs::read_symlink(p);
    p = t.is_absolute() ? t : p.parent_path() / t;
  }
  throw std::runtime_error("real: too many links: " + p.string());
}

// What the real step may write to. real_em.F:1005-1010 creates bdy_inname whatever is there; here the names &time_control
// can give must not reach an input, another output of the run or a file that is not an earlier boundary file of ours.
// wrfbdy_d01 as a plain file is replaced as always. The boundary file is written beside its place and renamed when
// complete, so that nothing is ever opened for writing under the name the user gave.
struct RealOutputs {
  std::set<fs::path> inputs;
  fs::path bdy, stage;
  bool replace = false;

  bool is_input(const fs::path& target) const {
    if (inputs.count(target)) return true;
    if (fs::exists(target))
      for (const fs::path& i : inputs)
        if (fs::equivalent(i, target)) return true;
    return false;
  }

  std::string output(const std::string& p) const {  // wrfinput / wrflowinp / wrffdda
    if (is_input(write_target(p))) throw std::runtime_error("real: " + p + " is an input of this run: not overwritten");
    return p;
  }

  void take_inputs(const std::string& met, const std::string& nml, const std::string& schema) {
    for (const std::string& f : {nml, schema})
      if (fs::exists(f)) inputs.insert(fs::canonical(f));
    if (fs::is_directory(met))
      for (const auto& e : fs::directory_iterator(met))
        if (e.path().filename().string().rfind("met_em.", 0) == 0 && e.exists()) inputs.insert(fs::canonical(e.path()));
  }

  void prepare_boundary(const RealOptions& o, const std::string& out) {
    const fs::path dest = fs::path(out) / o.bdy_name;
    auto refuse = [&](const std::string& why) {
      throw std::runtime_error("real: the boundary file " + dest.string() + " (bdy_inname) " + why + ": not overwritten");
    };
    bdy = write_target(dest);
    replace = fs::exists(fs::symlink_status(bdy));
    if (is_input(bdy)) refuse("is an input of this run");
    for (int id = 1; id <= o.max_dom; ++id) {
      char dn[16];
      std::snprintf(dn, sizeof dn, "d%02d", id);
      for (const char* prefix : {"wrfinput_", "wrflowinp_", "wrffdda_"})
        if (write_target(fs::path(out) / (std::string(prefix) + dn)) == bdy) refuse("is another output of this run");
    }
    const bool plain = o.bdy_name == "wrfbdy_d01" && fs::is_regular_file(fs::symlink_status(dest));
    if (replace && !plain && !own_boundary(bdy))
      refuse(bdy == fs::canonical(dest.parent_path().empty() ? "." : dest.parent_path()) / dest.filename()
                 ? "exists and is not a boundary file of cppwrf_real (remove it, or give another name)"
                 : "leads to " + bdy.string() + ", which is not a boundary file of cppwrf_real");
    std::string tmp = (bdy.parent_path() / ".cppwrf_real_XXXXXX").string();
    if (!::mkdtemp(tmp.data())) throw std::runtime_error("real: cannot write in " + bdy.parent_path().string());
    stage = tmp;
  }

  std::string staged() const { return (stage / "bdy").string(); }

  void publish() const {
    if (!replace) {  // a name that was free: a link fails when it was taken since
      std::error_code ec;
      fs::create_hard_link(staged(), bdy, ec);
      if (!ec) return;
      if (fs::exists(fs::symlink_status(bdy)))
        throw std::runtime_error("real: " + bdy.string() + " was created by another program: not overwritten");
    }  // (a file system without hard links)
    fs::rename(staged(), bdy);
  }

  RealOutputs() = default;
  RealOutputs(const RealOutputs&) = delete;
  ~RealOutputs() {
    if (stage.empty()) return;
    std::error_code ec;
    fs::remove(stage / "bdy", ec);
    fs::remove(stage, ec);
  }
};

template <typename T>
static int run(const RealOptions& o, const Namelist& nl, const WrfSchema& sc, const std::string& met_dir,
               const std::string& out_dir, const std::string& nml_dir, RealOutputs& files) {
  RealDomain<T> dom(o);
  WrfConfig cfg(nl, sc.defaults(), o.dom, &sc.entries());
  cfg.set_real4(sizeof(T) == 4);
  char dn[8];
  std::snprintf(dn, sizeof dn, "d%02d", o.dom);
  for (const char* opt : {"vert_refine_method", "tracer_opt", "chem_opt"})
    if (cfg.integer(opt) != 0) throw std::runtime_error(std::string("real: ") + opt + " is not ported");
  cppwrf::wrf_io::derive_config(cfg, o.max_dom, true);
  cfg.set("num_soil_layers", std::to_string(o.num_soil_layers));  // set_physics_rconfigs
  for (auto [k, v] : {std::pair<const char*, double>{"dx", o.dx}, {"dy", o.dy}}) {  // check_nml_consistency's nest dx / dy
    char b[32];
    std::snprintf(b, sizeof b, "%.17g", v);
    cfg.set(k, b);
  }
  {  // iofields_filename (input_wrf / output_wrf: modify_io_masks): met_em (i:1), wrfinput (i:0), wrflowinp (i:4)
     // and wrffdda (i:10) are read and written whole
    WrfSchema io = sc;
    cppwrf::wrf_io::apply_iofields_option(io, cfg, nml_dir, {25, 26, 29, 35});
  }
  const Dims& d = dom.d;
  // compute_si_start_and_end (real_em.F): the times start, start + interval, ... up to end
  if (o.end_date < o.start_date)
    throw std::runtime_error("real: ending date in namelist " + o.end_date + " prior to beginning date " + o.start_date);
  int nsteps = 0;
  for (std::string t = o.start_date; t <= o.end_date; t = add_seconds(t, o.interval_seconds)) ++nsteps;
  if (nsteps == 1 && o.start_date != o.end_date)
    throw std::runtime_error("real: make the end time at least one 'interval_seconds' beyond the start time");
  // a nest leaves the time loop after the first time unless grid_fdda, sst_update or qna_update need its times
  const bool nest_times = o.grid_fdda != 0 || o.sst_update != 0 || o.qna_update != 0;
  const int time_loop_max = o.dom > 1 && !nest_times ? 1 : nsteps;
  const int w = o.spec_bdy_width;
  const T dt_bdy = T(o.interval_seconds);
  F3<T> ub1(1, d.ide, 1, d.kde, 1, d.jde), vb1 = ub1, tb1 = ub1, pb1 = ub1, qb1 = ub1, mb1(1, d.ide, 1, 1, 1, d.jde);
  F3<T> ub2 = ub1, vb2 = ub1, tb2 = ub1, pb2 = ub1, qb2 = ub1, mb2 = mb1;
  BdyVar<T> bu, bv, bt, bp, bq, bm, tu, tv, tt, tp, tq, tm;
  for (auto [b, k1] : {std::pair<BdyVar<T>*, int>{&bu, d.kde}, {&bv, d.kde}, {&bt, d.kde}, {&bp, d.kde}, {&bq, d.kde},
                       {&tu, d.kde}, {&tv, d.kde}, {&tt, d.kde}, {&tp, d.kde}, {&tq, d.kde}})
    b->alloc(d, 1, k1, w);
  bm.alloc(d, 1, 1, w);
  tm.alloc(d, 1, 1, w);
  auto do_couple = [&](F3<T>& u, F3<T>& v, F3<T>& t, F3<T>& p, F3<T>& q) {
    couple(dom.mu_2, dom.mub, u, dom.u_2, 'u', dom.msfuy, dom.c1h, dom.c2h, dom.c1f, dom.c2f, d);
    couple(dom.mu_2, dom.mub, v, dom.v_2, 'v', dom.msfvx, dom.c1h, dom.c2h, dom.c1f, dom.c2f, d);
    couple(dom.mu_2, dom.mub, t, dom.t_2, 't', dom.msfty, dom.c1h, dom.c2h, dom.c1h, dom.c2h, d);
    couple(dom.mu_2, dom.mub, p, dom.ph_2, 'h', dom.msfty, dom.c1h, dom.c2h, dom.c1f, dom.c2f, d);
    couple(dom.mu_2, dom.mub, q, dom.qv, 't', dom.msfty, dom.c1h, dom.c2h, dom.c1h, dom.c2h, d);
  };
  auto do_stuff = [&]() {
    stuff(bu, 'U', w, 1, d.kde, d, [&](int i, int k, int j) { return ub1(i, k, j); });
    stuff(bv, 'V', w, 1, d.kde, d, [&](int i, int k, int j) { return vb1(i, k, j); });
    stuff(bt, 'T', w, 1, d.kde, d, [&](int i, int k, int j) { return tb1(i, k, j); });
    stuff(bp, 'W', w, 1, d.kde, d, [&](int i, int k, int j) { return pb1(i, k, j); });
    stuff(bq, 'T', w, 1, d.kde, d, [&](int i, int k, int j) { return qb1(i, k, j); });
    stuff(bm, 'M', w, 1, 1, d, [&](int i, int k, int j) { return mb1(i, k, j); });
  };
  std::unique_ptr<WrfBdyWriter<T>> bdy;
  std::unique_ptr<WrfLowinpWriter<T>> lowinp;  // real_em.F: output_auxinput4 at every time with sst_update = 1
  std::unique_ptr<WrfFddaWriter<T>> fdda;       // real_em.F: output_auxinput10 at every time after the first
  std::unique_ptr<typename WrfFddaWriter<T>::Analysis> fdda_old;
  std::string date = o.start_date, prev = o.start_date;
  for (int loop = 1; loop <= time_loop_max; ++loop) {
    {  // real_em.F: geth_julgmt at every time (the GMT / JULDAY of the files; its February persists)
      int jy, jd;
      double gm;
      cppwrf::wrf_io::julgmt(date, jy, jd, gm, int(sizeof(T)));
    }
    const MetEm m = MetEm::read(met_dir + "/met_em." + dn + "." + date + ".nc");
    if (m.time != date)  // the data of the file are those of its Times, which must be the date it is read for
      throw std::runtime_error("real: " + m.path + " holds the time " + m.time + ", not " + date);
    dom.read_input(m);
    {  // input_wrf.F:635-731 (auxinput1): the namelist must match the metgrid file's dimensions (count_fatal_error)
      int nlc = m.att_int("NUM_LAND_CAT", -1);
      if (nlc < 1 || nlc > 1000) nlc = dom.mminlu == "MODIFIED_IGBP_MODIS_NOAH" ? 20 : 24;  // old WPS data
      if (cfg.integer("num_land_cat") != nlc)
        throw std::runtime_error("real: mismatch between namelist and wrf input files for dimension NUM_LAND_CAT "
                                 "(namelist " + std::to_string(cfg.integer("num_land_cat")) + ", " + m.path + " " +
                                 std::to_string(nlc) + ")");
      const int nsl = m.att_int("NUM_METGRID_SOIL_LEVELS", -1);
      if (loop == 1 && nsl == 1) throw std::runtime_error("real: NUM_METGRID_SOIL_LEVELS must be greater than 1");
      if (loop == 1 && nsl != -1 && nsl != cfg.integer("num_metgrid_soil_levels"))
        throw std::runtime_error("real: mismatch between namelist and global attribute NUM_METGRID_SOIL_LEVELS");
      const int ed = m.att_int("EROSION_DIM", -1);
      if (ed != -1 && ed != cfg.integer("erosion_dim"))
        throw std::runtime_error("real: mismatch between namelist and global attribute EROSION_DIM");
    }
    dom.init_domain(loop, date);
    if (cfg.integer("sst_update") == 1 && time_loop_max != 1) {  // assemble_output: wrflowinp with several times
      if (!lowinp)
        lowinp = std::make_unique<WrfLowinpWriter<T>>(files.output(out_dir + "/wrflowinp_" + dn), dom, m, sc, cfg, o.start_date);
      lowinp->write(dom, m, date);
    }
    if (loop == 1) {
      write_wrfinput(dom, m, sc, cfg, files.output(out_dir + "/wrfinput_" + dn), date);
      std::cout << "cppwrf_real: wrote " << out_dir << "/wrfinput_" << dn << "\n";
      if (time_loop_max > 1 && o.dom == 1) {
        do_couple(ub1, vb1, tb1, pb1, qb1);
        for (int j = 1; j <= d.jde - 1; ++j)
          for (int i = 1; i <= d.ide - 1; ++i) mb1(i, 1, j) = dom.mu_2(i, j);
        do_stuff();
      }
    } else if (o.dom == 1) {  // the boundary file of domain 1 only
      if (loop == 2) bdy = std::make_unique<WrfBdyWriter<T>>(files.staged(), dom, m, sc, cfg, o.start_date, w);
      do_couple(ub2, vb2, tb2, pb2, qb2);
      for (int j = 1; j <= d.jde; ++j)
        for (int i = 1; i <= d.ide; ++i) mb2(i, 1, j) = dom.mu_2(i, j);
      auto tend = [&](BdyVar<T>& b, char st, int k1, const F3<T>& n2, const F3<T>& n1) {
        stuff(b, st, w, 1, k1, d, [&](int i, int k, int j) { return (n2(i, k, j) - n1(i, k, j)) / dt_bdy; });
      };
      tend(tu, 'U', d.kde, ub2, ub1); tend(tv, 'V', d.kde, vb2, vb1); tend(tt, 'T', d.kde, tb2, tb1);
      tend(tp, 'W', d.kde, pb2, pb1); tend(tq, 'T', d.kde, qb2, qb1); tend(tm, 'M', 1, mb2, mb1);
      bdy->write(std::size_t(loop - 2), prev, date,
                 {{"U", {&bu, &tu}}, {"V", {&bv, &tv}}, {"T", {&bt, &tt}}, {"PH", {&bp, &tp}}, {"QVAPOR", {&bq, &tq}},
                  {"MU", {&bm, &tm}}});
      if (loop < time_loop_max) {
        ub1 = ub2; vb1 = vb2; tb1 = tb2; pb1 = pb2; qb1 = qb2; mb1 = mb2;
        do_stuff();
      }
    }
    if (o.grid_fdda >= 1) {  // assemble_output: *_NDG_OLD at loop 1, *_NDG_NEW and the record at later loops
      auto now = std::make_unique<typename WrfFddaWriter<T>::Analysis>(dom);
      if (loop >= 2) {
        if (loop == 2) {
          fdda = std::make_unique<WrfFddaWriter<T>>(files.output(out_dir + "/wrffdda_" + dn), dom, m, sc, cfg, o.start_date);
        }
        fdda->write(prev, *fdda_old, *now);
      }
      fdda_old = std::move(now);  // OLD = NEW for the next time
    }
    prev = date;
    date = add_seconds(date, o.interval_seconds);
  }
  if (bdy) {
    bdy.reset();
    files.publish();
    std::cout << "cppwrf_real: wrote " << (std::filesystem::path(out_dir) / o.bdy_name).string() << " (" << time_loop_max - 1 << " times)\n";
  }
  if (fdda) std::cout << "cppwrf_real: wrote " << out_dir << "/wrffdda_" << dn << " (" << time_loop_max - 1 << " times)\n";
  return 0;
}

int main(int argc, char** argv) {
  std::string nml = "namelist.input", met_dir = ".", out_dir = ".", prec = "double";
  std::string schema = cppwrf::data_dir() + "/wrf_schema/wrf-4.8.0.tsv";
  for (int a = 1; a < argc; ++a) {
    std::string s = argv[a];
    auto next = [&]() -> std::string {
      if (a + 1 >= argc) throw std::runtime_error("missing value for " + s);
      return argv[++a];
    };
    if (s == "--namelist") nml = next();
    else if (s == "--met-dir") met_dir = next();
    else if (s == "--out-dir") out_dir = next();
    else if (s == "--precision") prec = next();
    else if (s == "--schema") schema = next();
    else {
      std::cerr << "usage: cppwrf_real [--namelist f] [--met-dir d] [--out-dir d] [--precision double|float]\n";
      return 2;
    }
  }
  try {
    const Namelist nl = Namelist::read(nml);
    const WrfSchema sc = WrfSchema::load(schema);
    // WRF's namelist read (inc/config_reads.inc) stops on a name its group does not have, and on more values
    // than a single-entry option holds; groups WRF does not read (&cppwrf, ...) are skipped
    std::set<std::string> wrf_groups;
    for (const auto& [name, gd] : sc.defaults())
      if (gd.first != "derived") wrf_groups.insert(gd.first);
    for (const auto& [grp, keys] : nl.groups())
      for (const auto& [key, vals] : keys) {
        if (wrf_groups.count(grp)) {
          auto d = sc.defaults().find(key);
          if (d == sc.defaults().end() || d->second.first != grp)
            throw std::runtime_error("real: error while reading namelist " + grp + ": " + key +
                                     " is not a WRF 4.8.0 option of &" + grp);
        }
        auto e = sc.entries().find(key);
        if (e != sc.entries().end() && e->second == "1" && vals.size() > 1)
          throw std::runtime_error("real: error while reading namelist " + grp + ": " + key + " takes one value");
      }
    {  // setup_physics_suite stops on an unknown physics_suite before the options are set from it
      WrfConfig c0(nl, sc.defaults(), 1, &sc.entries());
      if (!cppwrf::wrf_io::physics_suite_known(c0.get("physics_suite")))
        throw std::runtime_error("real: Unrecognized physics suite (check_a_mundo)");
    }
    const RealOptions o1 = RealOptions::from_namelist(nl, sc, 1, prec == "float");
    if (o1.interval_seconds <= 0) throw std::runtime_error("real: namelist value for interval_seconds must be > 0");
    {  // verification tiers (io/option_tiers.hpp): options below verified need &cppwrf allow_unverified = .true.
      const std::string a = cppwrf::to_lower(cppwrf::trim(nl.raw("cppwrf", "allow_unverified").value_or("")));
      const bool allow = a == ".true." || a == "t" || a == ".t." || a == "true";
      for (int id = 1; id <= o1.max_dom; ++id) {
        char tag[16];
        std::snprintf(tag, sizeof tag, "real: d%02d: ", id);
        cppwrf::io::enforce_option_tiers(
            cppwrf::io::namelist_tier_hits([&](const std::string& g, const std::string& k) {
              return nl.raw(g, k, id).value_or("");
            }),
            allow, tag, "&cppwrf allow_unverified = .true.");
      }
    }
    {  // check_a_mundo / real_em.F checks over every domain (also those real.exe gives no input file)
      WrfConfig c1(nl, sc.defaults(), 1, &sc.entries());
      if (c1.integer("vert_refine_fact") != 1)
        throw std::runtime_error("real: vert_refine_fact (ndown) is not ported");
      // setup_physics_suite and check_nml_consistency: the fatal physics checks (real.exe stops before writing any file)
      const std::string inconsistent = cppwrf::wrf_io::physics_domain_consistency(c1, o1.max_dom);
      if (!inconsistent.empty()) throw std::runtime_error("real: " + inconsistent + " (check_a_mundo)");
      for (int id = 1; id <= o1.max_dom; ++id) {
        for (const char* opt : {"vert_refine_method", "tracer_opt", "chem_opt"})
          if (c1.integer(opt, id) != 0)
            throw std::runtime_error(std::string("real: ") + opt + " is not ported (domain " + std::to_string(id) + ")");
        // real_em.F:250-258: without vertical nesting a nest's e_vert is its parent's
        const int pid = c1.integer("parent_id", id);
        if (id > 1 && pid >= 1 && pid < id && c1.integer("e_vert", id) != c1.integer("e_vert", pid))
          throw std::runtime_error("real: e_vert must be the same for each domain");
      }
    }
    RealOutputs files;
    files.take_inputs(met_dir, nml, schema);
    if (o1.start_date < o1.end_date && add_seconds(o1.start_date, o1.interval_seconds) <= o1.end_date)
      files.prepare_boundary(o1, out_dir);  // before any file is written
    for (int id = 1; id <= o1.max_dom; ++id) {
      const RealOptions o = RealOptions::from_namelist(nl, sc, id, prec == "float");
      if (id > 1 && !o.input_from_file) continue;  // real_em.F: only domains with input_from_file
      const std::string nml_dir = std::filesystem::path(nml).parent_path().string();
      const int rc = prec == "float" ? run<float>(o, nl, sc, met_dir, out_dir, nml_dir, files)
                                     : run<double>(o, nl, sc, met_dir, out_dir, nml_dir, files);
      if (rc != 0) return rc;
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "cppwrf_real: " << e.what() << "\n";
    return 1;
  }
}
