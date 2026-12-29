// SPDX-License-Identifier: GPL-3.0-or-later
#include "cases/domain_runner.hpp"
#include "core/tiles.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

#ifdef CPPWRF_HAVE_NETCDF
#include <netcdf.h>

#include "io_netcdf/nc_read.hpp"
#include "io_netcdf/netcdf_common.hpp"
#endif

#include <algorithm>
#include <cctype>
#include <map>
#include <type_traits>
#include <utility>

#include "cases/config_keys.hpp"
#include "io/verified_combos.hpp"
#include "core/constants.hpp"
#include "core/halo.hpp"
#include "core/precision.hpp"
#include "dyn/diagnostics.hpp"
#include "wrf_io/global_atts.hpp"
#include "wrf_io/output_queue.hpp"

namespace cppwrf::cases {

namespace {

const char* bc_name(BC b) {
  return b == BC::Periodic ? "periodic" : (b == BC::Symmetric ? "symmetric" : "specified");
}

#ifdef CPPWRF_HAVE_NETCDF
// A WRF restart file (wrfrst_d0N): FLAG_RESTART and WRF's Times variable (CPPWRF's own restart files
// have FLAG_RESTART without Times)
bool is_wrfrst(const std::string& path) {
  int id;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) return false;
  int flag = 0, vid;
  const bool r = nc_get_att_int(id, NC_GLOBAL, "FLAG_RESTART", &flag) == NC_NOERR &&
                 nc_inq_varid(id, "Times", &vid) == NC_NOERR;
  nc_close(id);
  return r;
}

// WRF alarm a of a restart file (output_wrf's WRF_ALARM_ISRINGING_a, WRF_ALARM_SECS_TIL_NEXT_RING_a):
// {ringing, seconds to the next ring}; seconds -1 when the file has no such alarm
// a scalar variable of a WRF restart file (Time = 0); 0 when the file has none
double wrf_scalar(const std::string& path, const char* name) {
  int id, vid;
  double v = 0;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) throw std::runtime_error("cannot open " + path);
  if (nc_inq_varid(id, name, &vid) == NC_NOERR) nc_get_var_double(id, vid, &v);
  nc_close(id);
  return v;
}

// every value of variable `name` of a NetCDF file (all records), present = false and {} without such a variable
std::vector<double> wrf_var_values(const std::string& path, const char* name, bool& present) {
  int id, vid;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) throw std::runtime_error("cannot open " + path);
  std::vector<double> v;
  present = nc_inq_varid(id, name, &vid) == NC_NOERR;
  if (present) {
    int nd = 0;
    nc_inq_varndims(id, vid, &nd);
    std::vector<int> dims(static_cast<std::size_t>(nd));
    nc_inq_vardimid(id, vid, dims.data());
    std::size_t n = 1;
    for (int d : dims) {
      std::size_t l = 0;
      nc_inq_dimlen(id, d, &l);
      n *= l;
    }
    v.assign(n, 0.0);
    if (n > 0 && nc_get_var_double(id, vid, v.data()) != NC_NOERR) {
      nc_close(id);
      throw std::runtime_error(path + ": cannot read " + name);
    }
  }
  nc_close(id);
  return v;
}

// whether variable `name` of a NetCDF file has a value other than 0 (false when the file has no such variable)
bool wrf_var_nonzero(const std::string& path, const char* name) {
  bool present = false;
  for (double x : wrf_var_values(path, name, present))
    if (x != 0.0) return true;
  return false;
}

std::pair<int, long> wrf_alarm(const std::string& path, int a) {
  std::pair<int, long> r{0, -1};
  int id, v;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) return r;
  char n1[40], n2[40];
  std::snprintf(n1, sizeof n1, "WRF_ALARM_ISRINGING_%02d", a);
  std::snprintf(n2, sizeof n2, "WRF_ALARM_SECS_TIL_NEXT_RING_%02d", a);
  if (nc_get_att_int(id, NC_GLOBAL, n1, &v) == NC_NOERR) r.first = v;
  if (nc_get_att_int(id, NC_GLOBAL, n2, &v) == NC_NOERR) r.second = v;
  nc_close(id);
  return r;
}

// input_wrf (share/input_wrf.F:238-242, 291-295): the alarms of a WRF restart file are taken only when its
// MAX_WRF_ALARMS is the code's (frame/module_streams.F: 55); else every alarm stays as set_timekeeping created it
// (a file without the attribute, which neither WRF nor CPPWRF writes: no match either)
bool wrf_alarms_match(const std::string& path) {
  int id, v = 0;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) return false;
  const bool ok = nc_get_att_int(id, NC_GLOBAL, "MAX_WRF_ALARMS", &v) == NC_NOERR && v == 55;
  nc_close(id);
  return ok;
}

// alarm a of a WRF restart file as input_wrf leaves it, {ringing, seconds to the next ring}: the file's, or, with
// another alarm inventory, set_timekeeping's of an input or auxiliary history stream with an interval of iv_s seconds
// (0: none) and no begin time: ringing at the run's start (WRFU_AlarmRingerOn), then every interval from there
std::pair<int, long> resumed_alarm(const std::string& path, int a, double iv_s) {
  if (wrf_alarms_match(path)) return wrf_alarm(path, a);
  return iv_s > 0 ? std::pair<int, long>{1, std::lround(iv_s)} : std::pair<int, long>{0, -1};
}

// Times(0) of a WRF file ("" without one)
std::string wrf_times(const std::string& path) {
  int id, vid;
  std::string t;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) return t;
  char b[20] = {};
  const std::size_t st[2] = {0, 0}, ct[2] = {1, 19};
  if (nc_inq_varid(id, "Times", &vid) == NC_NOERR && nc_get_vara_text(id, vid, st, ct, b) == NC_NOERR) t.assign(b, 19);
  nc_close(id);
  return t;
}

// a global text attribute of a NetCDF file ("" without one)
std::string global_text(const std::string& path, const char* name) {
  int id;
  std::string t;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) return t;
  std::size_t n = 0;
  nc_type ty;
  if (nc_inq_att(id, NC_GLOBAL, name, &ty, &n) == NC_NOERR && ty == NC_CHAR) {
    t.resize(n);
    if (n > 0 && nc_get_att_text(id, NC_GLOBAL, name, t.data()) != NC_NOERR) t.clear();
  }
  nc_close(id);
  return t;
}

// The WRF variable of a restart field (names of save_restart_file)
std::vector<std::string> wrf_names(const std::string& n) {
  auto up = [](std::string x) {
    std::transform(x.begin(), x.end(), x.begin(), [](unsigned char c) { return char(std::toupper(c)); });
    return x;
  };
  static const std::map<std::string, std::string> moist = {
      {"qv", "QVAPOR"}, {"qc", "QCLOUD"}, {"qr", "QRAIN"}, {"qi", "QICE"}, {"qs", "QSNOW"},
      {"qg", "QGRAUP"}, {"qni", "QNICE"}, {"qnr", "QNRAIN"}, {"qke_adv", "qke_adv"},
      {"qnc", "QNCLOUD"}, {"qnwfa", "QNWFA"}, {"qnifa", "QNIFA"}, {"qnbca", "QNBCA"}, {"qns", "QNSNOW"},
      {"qng", "QNGRAUPEL"}, {"qir", "QIR"}, {"qib", "QIB"},
      {"qh", "QHAIL"}, {"qndrop", "QNDROP"}, {"qnh", "QNHAIL"}, {"qnn", "QNCCN"}, {"qvolg", "QVGRAUPEL"},
      {"qvolh", "QVHAIL"}, {"qt", "CWM"}};
  if (n.rfind("q1_", 0) == 0 || n.rfind("q2_", 0) == 0) {  // moist/scalar arrays have one time level (q_1 = q_2
    const std::string q = n.substr(3);                      // at the step start); tke_1 / tke_2
    auto it = moist.find(q);
    if (it != moist.end()) return {it->second};
    return {up(q) + (n[1] == '1' ? "_1" : "_2"), up(q)};
  }
  static const std::map<std::string, std::string> renamed = {
      {"t_1", "THM_1"}, {"t_2", "THM_2"}, {"sfc_t1_lag", "THM_1"},  // grid%t_1 of first_rk_step_part2
      {"sfc_xice", "SEAICE"}, {"sfc_sfcrunoff", "SFROFF"}, {"sfc_udrunoff", "UDROFF"},
      {"sfc_xlat_sfc", "XLAT"}, {"sfc_xlong_sfc", "XLONG"}, {"sfc_rthratenlw", "RTHRATLW"},
      {"sfc_rthratensw", "RTHRATSW"}, {"sfc_rthratenlwc", "RTHRATLWC"}, {"sfc_rthratenswc", "RTHRATSWC"},
      {"sfc_t2mvxy", "T2V"}, {"sfc_t2mbxy", "T2B"}, {"sfc_q2mvxy", "Q2V"}, {"sfc_q2mbxy", "Q2B"},
      {"sfc_ht_shad", "HGT_SHAD"}, {"sfc_topo_slope", "SLOPE"}, {"sfc_topo_slp_azi", "SLP_AZI"},
      {"sfc_var2d", "VAR"},  // VAR2D (Registry i012rhd)
      // grid%ch is in no stream (WRF restarts it at 0); a Noah-MP file's CH is CHXY
      {"sfc_ch", "ch"},
      // the UCM's state (Registry names TR_URB2D, ...: the restart stream's TR_URB, ...)
      {"sfc_tr_urb2d", "TR_URB"}, {"sfc_tb_urb2d", "TB_URB"}, {"sfc_tg_urb2d", "TG_URB"}, {"sfc_tc_urb2d", "TC_URB"},
      {"sfc_qc_urb2d", "QC_URB"}, {"sfc_uc_urb2d", "UC_URB"}, {"sfc_xxxr_urb2d", "XXXR_URB"},
      {"sfc_xxxb_urb2d", "XXXB_URB"}, {"sfc_xxxg_urb2d", "XXXG_URB"}, {"sfc_xxxc_urb2d", "XXXC_URB"},
      {"sfc_sh_urb2d", "SH_URB"}, {"sfc_lh_urb2d", "LH_URB"}, {"sfc_g_urb2d", "G_URB"}, {"sfc_rn_urb2d", "RN_URB"},
      {"sfc_ts_urb2d", "TS_URB"}, {"sfc_flxhumr_urb2d", "FLXHUMR_URB"}, {"sfc_flxhumb_urb2d", "FLXHUMB_URB"},
      {"sfc_flxhumg_urb2d", "FLXHUMG_URB"}, {"sfc_tgr_urb2d", "TGR_URB"}, {"sfc_tvg_urb2d", "TVG_URB"},
      {"sfc_tt_urb2d", "TT_URB"}, {"sfc_trl_urb3d", "TRL_URB"}, {"sfc_tbl_urb3d", "TBL_URB"},
      {"sfc_tgl_urb3d", "TGL_URB"}, {"sfc_tgrl_urb3d", "TGRL_URB"}, {"sfc_tvgl_urb3d", "TVGL_URB"},
      {"sfc_smr_urb3d", "SMR_URB"}, {"sfc_smg_urb3d", "SMG_URB"}, {"sfc_utype_urb2d", "UTYPE_URB"},
      {"sfc_hgt_urb2d", "BUILD_HEIGHT"},
      // BEP+BEM's fields whose restart-stream names differ from their Registry names
      {"sfc_dg_urb3d", "DG_URB4D"}, {"sfc_qgr_urb3d", "QGR_URB4D"}, {"sfc_tgr_urb3d", "TGR_URB4D"}};
  auto r = renamed.find(n);
  if (r != renamed.end()) return {r->second};
  if (n.rfind("sfc_", 0) == 0) {
    const std::string u = up(n.substr(4));
    if (u.size() > 2 && u.compare(u.size() - 2, 2, "XY") == 0) return {u, u.substr(0, u.size() - 2)};
    return {u};
  }
  return {up(n)};
}

// CPPWRF's own restart file keeps the halo points of its fields as well (HALO_<name>: the points of the allocation
// outside the domain, k, j, i order): the dycore's halos are filled at fixed points of the step (set_physical_bc),
// so after the last updates of a step (the boundary rows of spec_bdy_final, the microphysics) they are not a copy of
// the final values, and the next step reads them (WRF's resumed run fills them anew from the file's values).
// h, L: a whole field (tile::download_any; a decomposed run gathers the lateral halo from the edge patches), so the
// file does not depend on the decomposition
template <class V>
std::vector<double> halo_points(const V& h, const Layout& L) {
  std::vector<double> o;
  for (int k = 0; k < std::max(1, L.nz); ++k)
    for (int j = L.wj0; j < L.wj1; ++j)
      for (int i = L.wi0; i < L.wi1; ++i)
        if (i < 0 || i >= L.nx || j < 0 || j >= L.ny) o.push_back(double(h[L.index(i, j, k)]));
  return o;
}

// the number of halo points of the whole field of layout L (halo_points' length)
std::size_t halo_count(const Layout& L) {
  const Layout W = tile::whole_layout(L);
  std::size_t n = 0;
  for (int k = 0; k < std::max(1, W.nz); ++k)
    for (int j = W.wj0; j < W.wj1; ++j)
      for (int i = W.wi0; i < W.wi1; ++i) n += (i < 0 || i >= W.nx || j < 0 || j >= W.ny) ? 1 : 0;
  return n;
}

// the halo points o (halo_points of the whole field) into f: a decomposed run's worker sets those its allocation
// holds. False when o does not fit the field.
template <class F>
bool set_halo_points(F& f, const std::vector<double>& o) {
  const Layout& L = f.layout();
  const Layout W = tile::whole_layout(L);
  if (halo_count(L) != o.size()) return false;
  std::vector<real> h;
  f.download(h);
  std::size_t n = 0;
  for (int k = 0; k < std::max(1, W.nz); ++k)
    for (int j = W.wj0; j < W.wj1; ++j)
      for (int i = W.wi0; i < W.wi1; ++i)
        if (i < 0 || i >= W.nx || j < 0 || j >= W.ny) {
          if (L.holds(i, j)) h[L.index(i, j, k)] = real(o[n]);
          ++n;
        }
  copy_to_dev(f.data() - L.offset, h.data(), L.total * sizeof(real));
  return true;
}

// U_FRAME / V_FRAME of a WRF restart file (Registry ir: input and restart stream; a resumed wrf.exe takes the file's
// values): the column physics drivers take 0 (u_phytmp = u_phy + u_frame), so a moving frame is refused here as it
// is in the wrfinput file (init_real_physics)
void check_no_frame(const std::string& path) {
  io_netcdf::ScopedNcFile id;
  if (nc_open(path.c_str(), NC_NOWRITE, id.ptr()) != NC_NOERR) throw std::runtime_error("cannot open " + path);
  for (const char* n : {"U_FRAME", "V_FRAME"}) {
    bool present = false;
    const std::vector<double> v = io_netcdf::read_record(id, path, n, {{"Time", 0}}, 0, &present);
    if (present && v[0] != 0.0)
      throw std::runtime_error(path + ": " + n + " = " + io_netcdf::value_str(v[0]) +
                               ", not 0: a moving frame (u_frame / v_frame) is not supported");
  }
}

// Restart fields from a WRF wrfrst file (Time = 0); WRF's kms:kme arrays give their first nz levels
void read_wrfrst(const std::string& path, io_netcdf::RestartMeta& meta, std::vector<io_netcdf::VarView>& vars) {
  int id;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) throw std::runtime_error("cannot open " + path);
  auto dimlen = [&](const char* d) {
    int did;
    std::size_t l = 0;
    if (nc_inq_dimid(id, d, &did) == NC_NOERR) nc_inq_dimlen(id, did, &l);
    return int(l);
  };
  meta.nx = dimlen("west_east"); meta.ny = dimlen("south_north"); meta.nz = dimlen("bottom_top");
  float dt = 0;
  nc_get_att_float(id, NC_GLOBAL, "DT", &dt);
  meta.dt = dt;
  int vid, it = 0;
  if (nc_inq_varid(id, "ITIMESTEP", &vid) == NC_NOERR) nc_get_var_int(id, vid, &it);
  meta.step = it;
  double xt = 0;
  if (nc_inq_varid(id, "XTIME", &vid) == NC_NOERR) nc_get_var_double(id, vid, &xt);
  meta.time_sec = xt * 60.;
  std::vector<std::string> missing;
  std::vector<double> buf;
  for (io_netcdf::VarView& v : vars) {
    int var = -1;
    for (const std::string& wn : wrf_names(v.name))
      if (nc_inq_varid(id, wn.c_str(), &var) == NC_NOERR) break; else var = -1;
    if (var < 0) {  // not in WRF's restart stream: WRF's initial value 0, or what phy_init sets on
      missing.push_back(v.name);  // restarts too (myjsfcinit: LOWLYR = 1), which the model's init has
      if (v.name == "sfc_lowlyr") continue;
      real* d = static_cast<real*>(const_cast<void*>(v.data));
      for (int k = 0; k < std::max(1, v.nz); ++k)
        for (int j = 0; j < v.ny; ++j)
          for (int i = 0; i < v.nx; ++i) d[k * v.sk + j * v.sj + i] = real(0);
      continue;
    }
    int nd;
    nc_inq_varndims(id, var, &nd);
    std::vector<int> dids(static_cast<std::size_t>(nd));
    nc_inq_vardimid(id, var, dids.data());
    std::vector<std::size_t> len(static_cast<std::size_t>(nd));
    for (int d = 0; d < nd; ++d) nc_inq_dimlen(id, dids[std::size_t(d)], &len[std::size_t(d)]);
    // (Time, [k,] j, i); a 2-D field of the fdda2d array (MU_NDG_OLD/NEW): (Time, one_stag = 1, j, i)
    const bool onestag = nd == 4 && len[1] == 1 && v.nz <= 1 && int(len[2]) == v.ny && int(len[3]) == v.nx;
    if (onestag) {
      const std::size_t st4[4] = {0, 0, 0, 0}, ct4[4] = {1, 1, len[2], len[3]};
      buf.resize(len[2] * len[3]);
      if (nc_get_vara_double(id, var, st4, ct4, buf.data()) != NC_NOERR)
        throw std::runtime_error("wrfrst: cannot read " + v.name);
      real* d = static_cast<real*>(const_cast<void*>(v.data));
      for (int j = 0; j < v.ny; ++j)
        for (int i = 0; i < v.nx; ++i) d[j * v.sj + i] = real(buf[std::size_t(j) * std::size_t(v.nx) + std::size_t(i)]);
      continue;
    }
    const bool three = nd == 4;
    if (nd < 3 || int(len[std::size_t(nd - 1)]) != v.nx || int(len[std::size_t(nd - 2)]) != v.ny ||
        (three && int(len[1]) < v.nz) || (!three && v.nz > 1))
      throw std::runtime_error("wrfrst: " + std::string(path) + ": shape of " + v.name + " differs");
    const int nk = three ? v.nz : 1;
    std::vector<std::size_t> st(std::size_t(nd), 0), ct(len);
    ct[0] = 1;
    if (three) ct[1] = std::size_t(nk);
    buf.resize(std::size_t(nk) * std::size_t(v.ny) * std::size_t(v.nx));
    if (nc_get_vara_double(id, var, st.data(), ct.data(), buf.data()) != NC_NOERR)
      throw std::runtime_error("wrfrst: cannot read " + v.name);
    real* d = static_cast<real*>(const_cast<void*>(v.data));
    for (int k = 0; k < nk; ++k)
      for (int j = 0; j < v.ny; ++j)
        for (int i = 0; i < v.nx; ++i)
          d[k * v.sk + j * v.sj + i] = real(buf[(std::size_t(k) * std::size_t(v.ny) + std::size_t(j)) * std::size_t(v.nx) + std::size_t(i)]);
  }
  nc_close(id);
  if (!missing.empty()) {
    std::string m;
    for (const std::string& x : missing) m += " " + x;
    if (tile::writer()) std::fprintf(stderr, "cppwrf: %s: not in the restart stream, start from 0:%s\n", path.c_str(), m.c_str());
  }
}
#endif

#ifdef CPPWRF_HAVE_NETCDF
#ifndef CPPWRF_COMMIT
#define CPPWRF_COMMIT "unknown"
#endif

// The options a CPPWRF restart file records and a resumed run must have as well: every configuration key except the
// run, restart, output and input settings ([run], [restart], [output], [real], time.history_interval_s,
// phys.auxhist3_interval, phys.table_dir), as sorted "section.key = value" lines
std::string restart_options(const io::Config& cfg) {
  // dfi.: the digital filter initialisation shapes the start only (a resumed run runs none, as check_a_mundo's);
  // cppwrf.: cppwrf.allow_unverified lets a combination run and changes no value
  static const char* const skip_sections[] = {"run.", "restart.", "output.", "real.", "dfi.", "cppwrf."};
  static const char* const skip_keys[] = {"time.history_interval_s", "phys.auxhist3_interval", "phys.table_dir"};
  std::string o;
  for (const auto& [k, v] : cfg.entries()) {
    bool skip = false;
    for (const char* p : skip_sections) skip = skip || k.rfind(p, 0) == 0;
    for (const char* p : skip_keys) skip = skip || k == p;
    if (!skip) o += k + " = " + v + "\n";
  }
  return o;
}

std::map<std::string, std::string> option_lines(const std::string& o) {
  std::map<std::string, std::string> m;
  std::istringstream in(o);
  for (std::string line; std::getline(in, line);) {
    const std::size_t eq = line.find(" = ");
    if (eq != std::string::npos) m[line.substr(0, eq)] = line.substr(eq + 3);
  }
  return m;
}

// A CPPWRF restart file must be of this format version, from this commit (unless run.restart_any_commit) and of a run
// with the same options; WRF's wrfrst files are the restart across versions and option changes
void check_native_restart(const std::string& path, const io_netcdf::RestartMeta& f, const io::Config& cfg) {
  if (f.version != io_netcdf::kRestartVersion)
    throw std::runtime_error(path + ": CPPWRF restart format version " + std::to_string(f.version) +
                             (f.version == 0 ? " (none recorded)" : "") + ", this build reads version " +
                             std::to_string(io_netcdf::kRestartVersion) +
                             " (a CPPWRF restart file belongs to the sources that wrote it, CHANGELOG.md): resume "
                             "from the run's wrfrst file");
  if (f.commit != CPPWRF_COMMIT && !cfg.get_bool("run.restart_any_commit", false))
    throw std::runtime_error(path + ": written by commit " + f.commit + ", this build is " + CPPWRF_COMMIT +
                             ": resume from the run's wrfrst file (or set run.restart_any_commit = true)");
  // the build's REAL (CPPWRF_DOUBLE): the same commit builds FP32 and FP64; the file's NC_FLOAT / NC_DOUBLE fields
  // would be converted on reading
  const double bytes = f.scalar("REAL_BYTES", 0.0);
  if (bytes != 0.0 && bytes != double(sizeof(real)))
    throw std::runtime_error(path + ": written by a " + (bytes == 4.0 ? "FP32" : "FP64") + " build, this build is " +
                             (sizeof(real) == 4 ? "FP32" : "FP64") + " (CPPWRF_DOUBLE): resume from the run's wrfrst file");
  const std::string mine = restart_options(cfg);
  if (f.options == mine) return;
  const auto a = option_lines(f.options), b = option_lines(mine);
  std::string d;
  for (const auto& [k, v] : a)
    if (!b.count(k) || b.at(k) != v) d += "; " + k + " = " + v + " in the file, " + (b.count(k) ? b.at(k) : "unset") + " here";
  for (const auto& [k, v] : b)
    if (!a.count(k)) d += "; " + k + " = " + v + " here, unset in the file";
  throw std::runtime_error(path + ": written by a run with other options (" + d.substr(2) + ")");
}
#endif

// WRF's timing label of an output file: "Writing <file name> for domain <I8>"
std::string writing(const std::string& path, const std::string& tag) {
  char b[64];
  std::snprintf(b, sizeof b, " for domain %8d", std::stoi(tag.substr(1)));
  return "Writing " + std::filesystem::path(path).filename().string() + b;
}

}  // namespace

std::string wrfrst_resume_refusal(const std::string& path, int sf_urban_physics, int isfflx,
                                  const std::vector<std::string>& carried, double qnn_fill) {
#ifdef CPPWRF_HAVE_NETCDF
  // a file of time step 0 (write_restart_at_0h): the resumed run's first step is itimestep 1, where CPPWRF's
  // schemes take their cold start (MYNN's initflag 1 re-initialises QKE, the variances and the mixing length; WRF
  // keeps them with restart = .true.: module_bl_mynnedmf.F:456, module_bl_mynnedmf_driver.F:425)
  bool step0 = false;
  {
    int id, vid, it = -1;
    if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) return "cannot open the file";
    if (nc_inq_varid(id, "ITIMESTEP", &vid) == NC_NOERR && nc_get_var_int(id, vid, &it) == NC_NOERR) step0 = it == 0;
    nc_close(id);
  }
  if (step0)
    return "a WRF restart file of time step 0 (ITIMESTEP = 0, write_restart_at_0h) is not supported; resume from a "
           "later restart time";
  // BEP / BEP+BEM with isfflx = 0: SF_BEP and VL_BEP are not in the restart stream and urban_var_init sets them only
  // when not restarting (module_sf_urban.F:3966-3984), isfflx = 0 skips the urban scheme that would set them
  // (module_surface_driver.F:2622), so WRF's PBL scheme then divides by their 0 (bl_ysu.F90:1069-1070: 0/0)
  if ((sf_urban_physics == 2 || sf_urban_physics == 3) && isfflx == 0)
    return "resuming a wrfrst file with sf_urban_physics = " + std::to_string(sf_urban_physics) +
           " and isfflx = 0 is not supported (WRF's SF_BEP / VL_BEP are 0 then: the PBL scheme divides 0 by 0)";
  // RE_CLOUD, RE_ICE, RE_SNOW are always in WRF's restart stream (Registry r, no package) and WRF keeps the file's
  // values when its scheme does not write them (use_mp_re = 0); a run that does not carry them writes 0 there
  for (const char* re : {"RE_CLOUD", "RE_ICE", "RE_SNOW"})
    if (std::find(carried.begin(), carried.end(), re) == carried.end() && wrf_var_nonzero(path, re))
      return std::string(re) + " is not 0, but this run does not carry it (use_mp_re = 0 or a microphysics without "
             "it): resuming a file written with other effective-radius options is not supported";
  // the grid-scale snow and graupel accumulations are in WRF's restart stream whatever the microphysics (Registry
  // SNOWNC, GRAUPELNC r, no package) and zeroed only at the simulation start (module_physics_init.F:4662-4669): a run
  // whose microphysics has no ice (Kessler) would drop the file's values
  for (const char* acc : {"SNOWNC", "GRAUPELNC"})
    if (std::find(carried.begin(), carried.end(), acc) == carried.end() && wrf_var_nonzero(path, acc))
      return std::string(acc) + " is not 0, but this run's microphysics does not carry it: resuming a file written "
             "with an ice microphysics is not supported";
  // start_domain (start_em.F:1802-1813, a restart too): with QNN, NN = ccn_conc everywhere when its maximum is below 1
  // (NSSL: 0); qnn_fill < 0: the run has no QNN
  if (qnn_fill >= 0.0) {
    bool present = false;
    const std::vector<double> nn = wrf_var_values(path, "QNCCN", present);
    if (present && !nn.empty()) {
      const double mx = *std::max_element(nn.begin(), nn.end());
      if (mx < 1.0 && std::any_of(nn.begin(), nn.end(), [&](double x) { return x != qnn_fill; }))
        return "QNCCN has its maximum below 1 (wrf.exe's start_domain then sets it to ccn_conc everywhere): resuming "
               "such a file is not supported";
    }
  }
  return "";
#else
  (void)path; (void)sf_urban_physics; (void)isfflx; (void)carried; (void)qnn_fill;
  return "";
#endif
}

std::string wrfrst_static_refusal(const std::string& rst_path, const std::string& input_path,
                                  const std::vector<std::string>& names) {
#ifdef CPPWRF_HAVE_NETCDF
  for (const std::string& n : names) {
    bool in_rst = false, in_input = false;
    const std::vector<double> r = wrf_var_values(rst_path, n.c_str(), in_rst);
    if (!in_rst) continue;
    const std::vector<double> w = wrf_var_values(input_path, n.c_str(), in_input);
    // as the model holds them: an FP32 run writes the wrfrst file's real*4 values from an input file of real*8 ones
    const auto same = [](double a, double b) { return static_cast<real>(a) == static_cast<real>(b); };
    if (in_input && !std::equal(r.begin(), r.end(), w.begin(), w.end(), same))
      return n + " differs from that of " + input_path + " (wrf.exe takes the restart file's; CPPWRF keeps the "
             "input's): resuming with another input file is not supported";
  }
  return "";
#else
  (void)rst_path; (void)input_path; (void)names;
  return "";
#endif
}

int restart_file_kind(const std::string& path) {
#ifdef CPPWRF_HAVE_NETCDF
  int id;
  if (nc_open(path.c_str(), NC_NOWRITE, &id) != NC_NOERR) return -1;
  nc_close(id);
  return is_wrfrst(path) ? 1 : 0;
#else
  (void)path;
  return -1;
#endif
}

DomainRunner::DomainRunner(const io::Config& cfg, cases::Model& m, const std::string& out_dir,
                           std::string domain_tag)
    : cfg_(cfg), m_(m), out_dir_(out_dir), domain_tag_(std::move(domain_tag)) {
  cname_ = cfg_.get_string("run.case");
  out_fmt_ = cfg_.get_string("output.format", "native");
  write_native_ = (out_fmt_ == "native" || out_fmt_ == "both");
  write_wrfout_ = (out_fmt_ == "wrfout" || out_fmt_ == "both");
  if (out_fmt_ != "native" && out_fmt_ != "wrfout" && out_fmt_ != "both") {
    throw std::runtime_error("unknown output.format: '" + out_fmt_ + "' (native|wrfout|both)");
  }
}

DomainRunner::~DomainRunner() = default;

#ifdef CPPWRF_HAVE_NETCDF
void DomainRunner::save_restart_file(const std::string& path, long step, double time_sec, bool ring) {
  // a decomposed run: the writer's code with the whole fields (tile::Service)
  const tile::Service svc;
  if (svc.served()) return;
  const Grid& g = m_.g;
  dyn::State& st = *m_.st;
  dyn::RK3* rk = m_.rk.get();

  io_netcdf::RestartMeta meta;
  meta.step = step;
  meta.time_sec = time_sec;
  meta.nx = g.nx; meta.ny = g.ny; meta.nz = g.nz;
  meta.dx = g.dx; meta.dy = g.dy; meta.dt = g.dt;
  meta.case_name = cname_;
  meta.date_str = wrf_io::add_seconds(start_date_, std::lround(time_sec));
  meta.sim_start_date = start_date_.substr(0, 19);  // a run resumed from the file dates its files from it
  meta.commit = CPPWRF_COMMIT;
  meta.options = restart_options(cfg_);
  meta.restart_secs_to_ring = m_.adapt ? rst_secs_to_ring_adapt(step, ring) : rst_secs_to_ring(step, ring);
  if (m_.suite) {  // Registry r scalars of WRF's restart stream: grid%nsteps; grid%declin, grid%solcon (DECLINX, SOLCONX
    // of the last radiation call: the surface driver's TOPO_RAD_ADJ and urban read them until the next call)
    meta.scalars.emplace_back("NSTEPS", double(m_.suite->nsteps));
    if (m_.suite->options().lightning_option != 0)  // grid%ltngacttime (lightning_driver)
      meta.scalars.emplace_back("LTNGACTTIME", double(m_.suite->ltngacttime));
    if (m_.suite->rad_) {
      meta.scalars.emplace_back("DECLIN", double(m_.suite->rad_->declin()));
      meta.scalars.emplace_back("SOLCON", double(m_.suite->rad_->solcon()));
    }
    // and what the run carries that WRF's restart stream does not (a run resumed from this file goes on as this
    // one): the step its curr_secs2 counts from (buckets, prec_acc_dt, CLWRF, the FDDA interpolation),
    // convtrans_prep's averaging counter
    meta.scalars.emplace_back("STEPAVE_COUNT", double(m_.suite->convtrans_stepave_count()));
  }
  // the step the run started at (also without column physics: the history's START_DATE and alarm 55 count from it)
  meta.scalars.emplace_back("RUN_START_STEP", double(run_start_step_));
  meta.scalars.emplace_back("REAL_BYTES", double(sizeof(real)));  // check_native_restart
  // the alarms as this run has them: the history streams' (HA<N>_*, times in s since the simulation start; a run resumed
  // from a wrfrst file has the file's) with the interval, begin and end of its configuration, the restart alarm's PrevRingTime
  // and pending one-shot RingTime, the auxinput4 / auxinput10 schedules and whether this step's record was read
  // before this file was written
  for (const HistStream& h : streams_) {
    const wrf_time::Alarm& a = h.alarm.at(step);
    const std::string k = "HA" + std::to_string(h.stream) + "_";
    auto put = [&](const std::string& name, const wrf_time::Interval& t) {
      meta.scalars.emplace_back(k + name + "_S", double(t.S));
      meta.scalars.emplace_back(k + name + "_SN", double(t.Sn));
      meta.scalars.emplace_back(k + name + "_SD", double(t.Sd));
    };
    meta.scalars.emplace_back(k + "CFG_IV", cfg_iv(h));
    meta.scalars.emplace_back(k + "CFG_BEGIN", double(h.begin_s));
    meta.scalars.emplace_back(k + "CFG_END", double(h.end_s));
    put("IV", a.interval);
    put("PREV", a.prev);
    meta.scalars.emplace_back(k + "RING_SET", a.ring_time_set ? 1.0 : 0.0);
    put("RING", a.ring_time);
    meta.scalars.emplace_back(k + "STOP_SET", a.stop_set ? 1.0 : 0.0);
    put("STOP", a.stop);
    if (h.stream == kAuxinput11) meta.scalars.emplace_back(k + "RINGER", a.ringing ? 1.0 : 0.0);
  }
  meta.scalars.emplace_back("RST_PREV", rst_prev_);
  meta.scalars.emplace_back("RST_RING_TIME", rst_ring_time_);
  meta.scalars.emplace_back("RST_IV_CFG", rst_iv_s_);
  meta.scalars.emplace_back("AUX4_FIRST_S", aux4_first_s_);
  meta.scalars.emplace_back("AUX4_READ", aux4_read_step_ == step ? 1.0 : 0.0);
  meta.scalars.emplace_back("AUX10_FIRST_S", aux10_first_s_);
  meta.scalars.emplace_back("AUX10_READ", aux10_read_step_ == step ? 1.0 : 0.0);
  meta.scalars.emplace_back("AUX10_NO_STOP", aux10_no_stop_ ? 1.0 : 0.0);
  meta.scalars.emplace_back("AUX9_FIRST_S", aux9_first_s_);
  meta.scalars.emplace_back("AUX9_READ", aux9_read_step_ == step ? 1.0 : 0.0);
  meta.scalars.emplace_back("AUX9_NO_STOP", aux9_no_stop_ ? 1.0 : 0.0);

  const io_netcdf::DType dt = sizeof(real) == 8 ? io_netcdf::DType::F64 : io_netcdf::DType::F32;
  std::vector<std::vector<real>> bufs;
  std::vector<io_netcdf::VarView> vars;

  std::vector<std::pair<std::string, std::vector<double>>> halos;  // the halo points (halo_points)
  auto add_field3 = [&](const std::string& name, const Field3& f) {
    bufs.emplace_back();
    const Layout L = tile::download_any(f, bufs.back());
    halos.emplace_back(name, halo_points(bufs.back(), L));
    char stag = f.stagger() == Stagger::U ? 'U' : (f.stagger() == Stagger::V ? 'V' : (f.stagger() == Stagger::W ? 'W' : 'M'));
    vars.emplace_back(name, stag, L.nx, L.ny, L.nz, bufs.back().data() + L.offset, dt, L.sj, L.sk);
  };

  auto add_field2 = [&](const std::string& name, const Field2& f) {
    bufs.emplace_back();
    const Layout L = tile::download_any(f, bufs.back());
    halos.emplace_back(name, halo_points(bufs.back(), L));
    vars.emplace_back(name, 'M', L.nx, L.ny, 1, bufs.back().data() + L.offset, dt, L.sj, 0);
  };

  add_field3("u_1", st.u_1); add_field3("u_2", st.u_2);
  add_field3("v_1", st.v_1); add_field3("v_2", st.v_2);
  add_field3("w_1", st.w_1); add_field3("w_2", st.w_2);
  add_field3("t_1", st.t_1); add_field3("t_2", st.t_2);
  add_field3("ph_1", st.ph_1); add_field3("ph_2", st.ph_2);
  add_field2("mu_1", st.mu_1); add_field2("mu_2", st.mu_2);
  add_field3("p", st.p);
  add_field3("al", st.al);
  // WRF's restart stream also carries the last step's WW, WW_M, PHP, ALT (load_restart_file reads them from either
  // file); the base state of one domain (CPPWRF's file: no nests) is the initial one, rebuilt from the input
  add_field3("ww", st.ww); add_field3("ww_m", st.ww_m); add_field3("php", st.php); add_field3("alt", st.alt);

  for (int n = 0; n < st.n_scalars(); ++n) {
    add_field3("q1_" + st.q_names[n], st.q_1[n]);
    add_field3("q2_" + st.q_names[n], st.q_2[n]);
  }
  if (st.n_moist > 0) {
    add_field3("h_diabatic", st.h_diabatic);
  }
  if (rk && rk->physics()) {
    add_field2("rainnc", rk->physics()->rainnc);
    add_field2("rainncv", rk->physics()->rainncv);
    if (rk->physics()->ice_precip()) {
      add_field2("snownc", rk->physics()->snownc);
      add_field2("snowncv", rk->physics()->snowncv);
      add_field2("graupelnc", rk->physics()->graupelnc);
      add_field2("graupelncv", rk->physics()->graupelncv);
      add_field2("sr", rk->physics()->sr);
    }
    if (rk->physics()->hail()) {  // Registry HAILNC (rhdu), HAILNCV (r)
      add_field2("hailnc", rk->physics()->hailnc);
      add_field2("hailncv", rk->physics()->hailncv);
    }
    if (rk->physics()->params().mp_physics == 28) {  // Registry i01rhdu: in the restart stream
      add_field2("qnwfa2d", rk->physics()->qnwfa2d);
      add_field2("qnifa2d", rk->physics()->qnifa2d);
    }
    // REFL_10CM (Registry hdu: not in WRF's restart stream) of the last history step, which the native snapshots
    // show until the next one
    if (rk->physics()->refl_10cm.layout().total > 0) add_field3("refl_10cm", rk->physics()->refl_10cm);
    if (const dyn::PhysicsCoupling* pc = rk->physics(); pc->god()) {
      // Goddard: RE_*_GSFC (rh), ACPHYS* (r); PHYS_TOT (h: the native snapshots); RE_CLOUD / RE_ICE / RE_SNOW (r)
      // without RRTMG's coupling (has_reqc = 0; with it the column physics carries them)
      for (const Field3* f : {&pc->re_cloud_gsfc, &pc->re_rain_gsfc, &pc->re_ice_gsfc, &pc->re_snow_gsfc,
                              &pc->re_graupel_gsfc, &pc->re_hail_gsfc, &pc->acphysc, &pc->acphyse, &pc->acphysd,
                              &pc->acphyss, &pc->acphysm, &pc->acphysf, &pc->acphys_tot, &pc->phys_tot})
        add_field3(f->name(), *f);
      if (!pc->params().microp_re)
        for (const Field3* f : {&pc->re_cloud, &pc->re_ice, &pc->re_snow}) add_field3(f->name(), *f);
    }
    if (rk->physics()->fer()) {  // Registry rhdu: F_ICE_PHY, F_RAIN_PHY, F_RIMEF_PHY
      add_field3("f_ice_phy", rk->physics()->f_ice_phy);
      add_field3("f_rain_phy", rk->physics()->f_rain_phy);
      add_field3("f_rimef_phy", rk->physics()->f_rimef_phy);
    }
    if (rk->physics()->p3()) {  // Registry rusd: TH_OLD, QV_OLD; RE_CLOUD / RE_ICE (r) without RRTMG's coupling
      add_field3("th_old", rk->physics()->th_old);
      add_field3("qv_old", rk->physics()->qv_old);
      if (!rk->physics()->params().microp_re) {
        add_field3("re_cloud", rk->physics()->re_cloud);
        add_field3("re_ice", rk->physics()->re_ice);
      }
    }
  }

  if (m_.diff)  // SMS-3DTKE (km_opt 5): GAMU, GAMV (Registry r: the nonlocal momentum terms persist where not convective)
    for (auto& [name, f] : m_.diff->restart_fields2()) add_field2(name, *f);
  if (m_.suite) {  // column physics state (soil, surface, PBL, lagged t_1)
    for (auto& [name, f] : m_.suite->carried2()) add_field2(name, *f);
    for (auto& [name, f] : m_.suite->carried3()) add_field3(name, *f);
    // P_HYD / P_HYD_W (Registry irh / r): start_em's pld / zld of a resumed run read them
    if (level_diags()) {
      add_field3("sfc_p_hyd", m_.suite->prep.p_hyd);
      add_field3("sfc_p_hyd_w", m_.suite->prep.p_hyd_w);
    }
    for (auto& [name, f] : m_.suite->carried_int(true)) {  // integers stored as reals (exact)
      std::vector<int> hi;
      const Layout L = tile::download_any(*f, hi);
      bufs.emplace_back(hi.begin(), hi.end());
      vars.emplace_back(name, 'M', L.nx, L.ny, 1, bufs.back().data() + L.offset, dt, L.sj, 0);
    }
  }

  // WRF's dfi_moist (Registry DFI_QVAPOR ... DFI_QGRAUP, r, of mp_physics_dfi): in every restart file of a configuration
  // with a digital filter, also of a resumed run, whose own dfi_opt is 0 (check_a_mundo)
  for (const std::string& name : dfi_moist_names()) {
    const auto it = m_.init_out.find(name);
    const std::size_t n = std::size_t(g.nx) * g.ny * g.nz;
    if (it == m_.init_out.end() || it->second.size() != n)
      throw std::logic_error("restart file: no " + name + " of the digital filter");
    bufs.emplace_back(it->second.begin(), it->second.end());
    vars.emplace_back(name, 'M', g.nx, g.ny, g.nz, bufs.back().data(), dt);
  }

  // the whole file (fields, then their halo points) under a temporary name, renamed to path once complete: a run
  // stopped while writing leaves no restart_<step>.nc without its halos
  const std::string part = path + ".partial";
  try {
    io_netcdf::write_restart(part, meta, vars);
    if (!halos.empty()) {  // HALO_<name> (halo_points), one dimension per length
      io_netcdf::ScopedNcFile id;
      if (nc_open(part.c_str(), NC_WRITE, id.ptr()) != NC_NOERR) throw std::runtime_error("cannot reopen " + part);
      if (nc_redef(id) != NC_NOERR) throw std::runtime_error(part + ": cannot define the halo points");
      std::vector<int> vids(halos.size(), -1);
      std::map<std::size_t, int> dims;
      for (std::size_t n = 0; n < halos.size(); ++n) {
        const std::size_t len = halos[n].second.size();
        if (len == 0) continue;
        auto d = dims.find(len);
        if (d == dims.end()) {
          int dim;
          if (nc_def_dim(id, ("halo_" + std::to_string(len)).c_str(), len, &dim) != NC_NOERR)
            throw std::runtime_error(part + ": cannot define halo_" + std::to_string(len));
          d = dims.emplace(len, dim).first;
        }
        if (nc_def_var(id, ("HALO_" + halos[n].first).c_str(), NC_DOUBLE, 1, &d->second, &vids[n]) != NC_NOERR)
          throw std::runtime_error(part + ": cannot define HALO_" + halos[n].first);
      }
      if (nc_enddef(id) != NC_NOERR) throw std::runtime_error(part + ": cannot define the halo points");
      for (std::size_t n = 0; n < halos.size(); ++n)
        if (vids[n] >= 0 && nc_put_var_double(id, vids[n], halos[n].second.data()) != NC_NOERR)
          throw std::runtime_error(part + ": cannot write HALO_" + halos[n].first);
      if (nc_close(id.release()) != NC_NOERR) throw std::runtime_error(part + ": cannot close");
    }
    std::filesystem::rename(part, path);
  } catch (...) {
    std::error_code ec;
    std::filesystem::remove(part, ec);
    throw;
  }
}

std::vector<std::string> DomainRunner::dfi_moist_names() const {
  std::vector<std::string> r;
  if (cfg_.get_int("dfi.opt", 0) == 0) return r;
  for (const std::string& q : m_.st->q_names)
    for (const char* n : {"qv", "qc", "qr", "qi", "qs", "qg"})
      if (q == n) r.push_back("DFI_" + wrf_names("q2_" + q)[0]);
  return r;
}

void DomainRunner::load_restart_file(const std::string& path) {
  // the UCM (sf_urban_physics = 1), BEP (2) and BEP+BEM (3) resume from either file: their state is carried
  // (PhysicsSuite::carried2 / 3 / int), a wrfrst file's then goes through urban_var_init's restart path
  // (PhysicsSuite::restarted). Verified with URBPARM.TBL (suite cases U4R, UCN3R, BP4R, BM4R); with URBPARM_LCZ.TBL
  // (use_wudapt_lcz = 1, the UCM only) it is not
  if (m_.suite && m_.suite->options().sf_urban_physics != 0 && m_.suite->options().use_wudapt_lcz != 0)
    throw std::runtime_error("restart with sf_urban_physics = 1 and use_wudapt_lcz = 1 is not supported: " + path);
  // WRF's override_restart_timers = .true. resets the restart file's alarms from the namelist intervals
  // (share/input_wrf.F:259-287: init_alarms, the restart alarm below) and write_hist_at_0h_rst = .true. writes history
  // frames at the restart time (share/mediation_integrate.F:94-133: write_start_streams); tools/wrf2cppwrf.py passes
  // them on from a resumed drop-in namelist: compared with WRF for a few runs only (suite cases dropin_p03*), unverified
  using KeyWhat = std::pair<const char*, const char*>;
  static const KeyWhat kRestartTimers[] = {
      {"restart.override_restart_timers",
       "resets the restart file's history and restart alarms from the namelist intervals (compared with WRF for a few "
       "runs only)"},
      {"restart.write_hist_at_0h_rst", "writes history frames at the restart time (compared with WRF for a few runs only)"}};
  for (const KeyWhat& kw : kRestartTimers) {
    const char* const key = kw.first;
    const char* const what = kw.second;
    if (!cfg_.get_bool(key, false)) continue;
    if (!is_wrfrst(path))
      throw std::runtime_error(std::string(key) + " = true has no effect on a run resumed from CPPWRF's own restart file (" +
                               path + "): resume from the run's wrfrst file, or leave it out");
    const std::string msg = std::string(key) + " = true in a resumed run (run.restart_file): WRF " + what;
    if (!cfg_.get_bool("cppwrf.allow_unverified", false))
      throw std::runtime_error(msg + "; unverified: set cppwrf.allow_unverified = true (namelist.input: &cppwrf "
                               "allow_unverified = .true. /) to run it");
    std::fprintf(stderr, "cppwrf: warning: %s; run because cppwrf.allow_unverified = true is set\n", msg.c_str());
    const std::string entry = std::string(key) + "=true:unverified";
    io::append_combination_attribute(entry);
    if (wrfout_) wrfout_->add_unverified(entry);
  }
  const Grid& g = m_.g;
  dyn::State& st = *m_.st;
  dyn::RK3* rk = m_.rk.get();

  io_netcdf::RestartMeta meta;
  const io_netcdf::DType dt = sizeof(real) == 8 ? io_netcdf::DType::F64 : io_netcdf::DType::F32;
  std::vector<std::vector<real>> bufs;
  std::vector<io_netcdf::VarView> vars;

  struct Target3 { std::string name; Field3* f; size_t buf_idx; };
  struct Target2 { std::string name; Field2* f; size_t buf_idx; };
  std::vector<Target3> targets3;
  std::vector<Target2> targets2;

  auto reg_field3 = [&](const std::string& name, Field3& f) {
    size_t idx = bufs.size();
    bufs.emplace_back();
    const Layout L = tile::local_whole(f, bufs.back());
    char stag = f.stagger() == Stagger::U ? 'U' : (f.stagger() == Stagger::V ? 'V' : (f.stagger() == Stagger::W ? 'W' : 'M'));
    vars.emplace_back(name, stag, L.nx, L.ny, L.nz, bufs.back().data() + L.offset, dt, L.sj, L.sk);
    targets3.push_back({name, &f, idx});
  };

  auto reg_field2 = [&](const std::string& name, Field2& f) {
    size_t idx = bufs.size();
    bufs.emplace_back();
    const Layout L = tile::local_whole(f, bufs.back());
    vars.emplace_back(name, 'M', L.nx, L.ny, 1, bufs.back().data() + L.offset, dt, L.sj, 0);
    targets2.push_back({name, &f, idx});
  };

  reg_field3("u_1", st.u_1); reg_field3("u_2", st.u_2);
  reg_field3("v_1", st.v_1); reg_field3("v_2", st.v_2);
  reg_field3("w_1", st.w_1); reg_field3("w_2", st.w_2);
  reg_field3("t_1", st.t_1); reg_field3("t_2", st.t_2);
  reg_field3("ph_1", st.ph_1); reg_field3("ph_2", st.ph_2);
  reg_field2("mu_1", st.mu_1); reg_field2("mu_2", st.mu_2);
  reg_field3("p", st.p);
  reg_field3("al", st.al);
  const bool wrf_file = is_wrfrst(path);
  // base-state fields of a WRF restart file (nest feedback changes the parent's)
  struct TargetB { BaseFieldT<3>* f3; BaseFieldT<2>* f2; size_t buf_idx; };
  std::vector<TargetB> targets_b;
  // the restart stream also carries these diagnostics of the last step (CPPWRF's file too, save_restart_file)
  reg_field3("ww", st.ww);
  reg_field3("ww_m", st.ww_m);
  reg_field3("php", st.php);
  reg_field3("alt", st.alt);
  if (wrf_file) {  // and the base state (nest feedback changes the parent's)
    dyn::BaseState& b = *m_.base;
    auto reg_base = [&](const std::string& name, auto& f, char stag) {
      if (f.uniform()) return;
      size_t idx = bufs.size();
      bufs.emplace_back();
      const Layout L = tile::local_whole(f, bufs.back());
      vars.emplace_back(name, stag, L.nx, L.ny, L.nz, bufs.back().data() + L.offset, dt, L.sj, L.sk);
      if constexpr (std::is_same_v<std::decay_t<decltype(f)>, BaseFieldT<3>>) targets_b.push_back({&f, nullptr, idx});
      else targets_b.push_back({nullptr, &f, idx});
    };
    reg_base("PHB", b.phb, 'W'); reg_base("PB", b.pb, 'M'); reg_base("ALB", b.alb, 'M'); reg_base("T_INIT", b.t_init, 'M');
    reg_base("MUB", b.mub, 'M'); reg_base("HGT", b.ht, 'M');
    if (b.mapped) {
      reg_base("MAPFAC_MX", b.msftx, 'M'); reg_base("MAPFAC_MY", b.msfty, 'M'); reg_base("MAPFAC_UX", b.msfux, 'U');
      reg_base("MAPFAC_UY", b.msfuy, 'U'); reg_base("MAPFAC_VX", b.msfvx, 'V'); reg_base("MAPFAC_VY", b.msfvy, 'V');
      reg_base("MF_VX_INV", b.msfvx_inv, 'V'); reg_base("F", b.f, 'M'); reg_base("E", b.e, 'M');
      reg_base("SINALPHA", b.sina, 'M'); reg_base("COSALPHA", b.cosa, 'M');
    }
  }

  for (int n = 0; n < st.n_scalars(); ++n) {
    reg_field3("q1_" + st.q_names[n], st.q_1[n]);
    reg_field3("q2_" + st.q_names[n], st.q_2[n]);
  }
  if (st.n_moist > 0) {
    reg_field3("h_diabatic", st.h_diabatic);
  }
  if (rk && rk->physics()) {
    reg_field2("rainnc", rk->physics()->rainnc);
    reg_field2("rainncv", rk->physics()->rainncv);
    if (rk->physics()->ice_precip()) {
      reg_field2("snownc", rk->physics()->snownc);
      reg_field2("snowncv", rk->physics()->snowncv);
      reg_field2("graupelnc", rk->physics()->graupelnc);
      reg_field2("graupelncv", rk->physics()->graupelncv);
      reg_field2("sr", rk->physics()->sr);
    }
    if (rk->physics()->hail()) {
      reg_field2("hailnc", rk->physics()->hailnc);
      reg_field2("hailncv", rk->physics()->hailncv);
    }
    if (dyn::PhysicsCoupling* pc = rk->physics(); pc->god()) {
      for (Field3* f : {&pc->re_cloud_gsfc, &pc->re_rain_gsfc, &pc->re_ice_gsfc, &pc->re_snow_gsfc,
                        &pc->re_graupel_gsfc, &pc->re_hail_gsfc, &pc->acphysc, &pc->acphyse, &pc->acphysd,
                        &pc->acphyss, &pc->acphysm, &pc->acphysf, &pc->acphys_tot})
        reg_field3(f->name(), *f);
      if (!wrf_file) reg_field3("phys_tot", pc->phys_tot);  // Registry h: not in wrfrst
      if (!pc->params().microp_re)
        for (Field3* f : {&pc->re_cloud, &pc->re_ice, &pc->re_snow}) reg_field3(f->name(), *f);
    }
    if (rk->physics()->fer()) {
      reg_field3("f_ice_phy", rk->physics()->f_ice_phy);
      reg_field3("f_rain_phy", rk->physics()->f_rain_phy);
      reg_field3("f_rimef_phy", rk->physics()->f_rimef_phy);
    }
    if (rk->physics()->p3()) {
      reg_field3("th_old", rk->physics()->th_old);
      reg_field3("qv_old", rk->physics()->qv_old);
      if (!rk->physics()->params().microp_re) {
        reg_field3("re_cloud", rk->physics()->re_cloud);
        reg_field3("re_ice", rk->physics()->re_ice);
      }
    }
    if (rk->physics()->params().mp_physics == 28) {
      reg_field2("qnwfa2d", rk->physics()->qnwfa2d);
      reg_field2("qnifa2d", rk->physics()->qnifa2d);
    }
    if (!wrf_file && rk->physics()->refl_10cm.layout().total > 0) reg_field3("refl_10cm", rk->physics()->refl_10cm);
  }

  struct TargetI { phys::driver::IntField2* f; size_t buf_idx; };
  std::vector<TargetI> targets_i;
  // HGT_URB2D (Registry ir, BUILD_HEIGHT) of a wrfrst file into the UCM's scratch field: urban_var_init's restart
  // path refuses NUDAPT morphology there as the initialisation does (PhysicsSuite::restarted)
  if (wrf_file && m_.suite && m_.suite->urb_) reg_field2("sfc_hgt_urb2d", m_.suite->urb_->u10_urb);
  if (m_.diff)
    for (auto& [name, f] : m_.diff->restart_fields2()) reg_field2(name, *f);
  // BN2 of a frame written at the restart time: the file's, until the first step evaluates it
  if (Field3* bn2 = m_.diff && wrf_file ? m_.diff->bn2() : nullptr;
      bn2 && (cfg_.get_bool("restart.write_hist_at_0h_rst", false) ||
              cfg_.get_string("output.stream_alarms", "none") != "none"))
    reg_field3("bn2", *bn2);
  if (m_.suite) {
    for (auto& [name, f] : m_.suite->carried2()) reg_field2(name, *f);
    for (auto& [name, f] : m_.suite->carried3()) reg_field3(name, *f);
    // start_em's pld / zld of this resumed run (save_restart_file); P_HYD of a frame written at the restart time, before
    // the first step's phy_prep
    if (level_diags() || (wrf_file && (cfg_.get_bool("restart.write_hist_at_0h_rst", false) ||
                                       cfg_.get_string("output.stream_alarms", "none") != "none"))) {
      reg_field3("sfc_p_hyd", m_.suite->prep.p_hyd);
      reg_field3("sfc_p_hyd_w", m_.suite->prep.p_hyd_w);
    }
    for (auto& [name, f] : m_.suite->carried_int(!wrf_file)) {
      std::vector<int> hi;
      const Layout L = tile::local_whole(*f, hi);
      size_t idx = bufs.size();
      bufs.emplace_back(hi.begin(), hi.end());
      vars.emplace_back(name, 'M', L.nx, L.ny, 1, bufs.back().data() + L.offset, dt, L.sj, 0);
      targets_i.push_back({f, idx});
    }
  }

  // the digital filter's DFI_Q* of either file (save_restart_file), written again by this run's restart files
  std::vector<std::pair<std::string, std::size_t>> targets_dfi;
  for (const std::string& name : dfi_moist_names()) {
    targets_dfi.emplace_back(name, bufs.size());
    bufs.emplace_back(std::size_t(g.nx) * g.ny * g.nz, real(0));
    vars.emplace_back(name, 'M', g.nx, g.ny, g.nz, bufs.back().data(), dt, g.nx, std::ptrdiff_t(g.nx) * g.ny);
  }

  if (m_.suite && m_.suite->options().tmn_update == 1 && !wrf_file)  // NYEAR / NDAY: WRF's restart stream only
    throw std::runtime_error("tmn_update: resume from the wrfrst file of the run, not " + path);
  if (m_.suite && m_.suite->obs_ && !wrf_file)  // WRF reads the observations again from the restart time
    throw std::runtime_error("obs_nudge_opt: resume from the wrfrst file of the run, not " + path);
  if (m_.adapt && !wrf_file)  // the adaptive state (LAST_DT_SEC, ...) is in WRF's restart stream only
    throw std::runtime_error("time.adaptive: resume from the wrfrst file of the run, not " + path);
  long native_run_start = 0;  // CPPWRF's own file: the step the run that wrote it started at
  if (wrf_file) {
    if (m_.suite) check_no_frame(path);
    // the wrfrst files a resumed run cannot continue as wrf.exe does (wrfrst_resume_refusal)
    {
      std::vector<std::string> carried;
      for (const io_netcdf::VarView& v : vars)
        for (const std::string& wn : wrf_names(v.name)) carried.push_back(wn);
      const int urb = m_.suite ? m_.suite->options().sf_urban_physics : 0;
      const int isf = m_.suite ? m_.suite->options().isfflx : 1;
      const int mp = rk && rk->physics() ? rk->physics()->params().mp_physics : 0;
      const double qnn_fill = st.P_QNN < 0 ? -1.0 : mp == 18 ? 0.0 : cfg_.get_wrf_real("phys.ccn_conc", 1.0e8);
      if (const std::string why = wrfrst_resume_refusal(path, urb, isf, carried, qnn_fill); !why.empty())
        throw std::runtime_error(path + ": " + why);
      // the input fields the run keeps from wrfinput where wrf.exe reads the restart file's (Registry ...r): GWDO's
      // statistics (gwd_opt = 1; VAR is a restart field here) and the Pleim-Xiu inputs
      std::vector<std::string> statics;
      if (m_.suite && m_.suite->options().gwd_opt == 1)
        statics = {"CON", "OA1", "OA2", "OA3", "OA4", "OL1", "OL2", "OL3", "OL4", "ELVMAX"};
      if (m_.suite && m_.suite->options().sf_surface_physics == 7)
        for (const char* n : {"LANDUSEF", "SOILCBOT", "IMPERV", "CANFRA"}) statics.emplace_back(n);
      if (!statics.empty()) {
        const std::string wi = cfg_.get_string("real.dir", ".") + "/" + cfg_.get_string("real.wrfinput", "wrfinput_d01");
        if (const std::string why = wrfrst_static_refusal(path, wi, statics); !why.empty())
          throw std::runtime_error(path + ": " + why);
      }
    }
    read_wrfrst(path, meta, vars);
    meta.dx = g.dx; meta.dy = g.dy;
    // phy_init on a restart too (module_physics_init.F:1411-1419): U10E = U10, V10E = V10 for MYJSFC and QNSESFC;
    // U10E / V10E are not in the restart stream (Registry hdu), so read_wrfrst left them at 0
    if (m_.suite && (m_.suite->options().sf_sfclay_physics == 2 || m_.suite->options().sf_sfclay_physics == 4)) {
      auto view = [&](const char* n) -> io_netcdf::VarView* {
        for (io_netcdf::VarView& v : vars)
          if (v.name == n) return &v;
        return nullptr;
      };
      for (const auto& [from, to] : {std::pair{"sfc_u10", "sfc_u10e"}, std::pair{"sfc_v10", "sfc_v10e"}}) {
        const io_netcdf::VarView* a = view(from);
        io_netcdf::VarView* b = view(to);
        if (!a || !b) throw std::runtime_error(std::string("wrfrst: no ") + (a ? to : from) + " to set (phy_init)");
        const real* src = static_cast<const real*>(a->data);
        real* dst = static_cast<real*>(const_cast<void*>(b->data));
        for (int j = 0; j < b->ny; ++j)
          for (int i = 0; i < b->nx; ++i) dst[j * b->sj + i] = src[j * a->sj + i];
      }
    }
    // &stoch: the spectral coefficients and seeds of WRF's restart stream, then INITIALIZE_STOCH's restart path
    if (m_.suite && m_.suite->stoch()) load_stoch_wrfrst(path, *m_.suite->stoch());
  } else {
    if (m_.suite && m_.suite->stoch())  // the pattern generator's state is not in CPPWRF's own file
      throw std::runtime_error("stochastic physics (&stoch): resume from the run's wrfrst file, not " + path);
    check_native_restart(path, io_netcdf::read_restart_meta(path), cfg_);
    io_netcdf::read_restart(path, meta, vars);
    if (m_.suite) {  // the scalars save_restart_file stores (WRF's wrfrst: NSTEPS, DECLIN, SOLCON below)
      m_.suite->nsteps = int(std::lround(meta.scalar("NSTEPS", 0.0)));
      if (m_.suite->options().lightning_option != 0)
        m_.suite->ltngacttime = real(meta.scalar("LTNGACTTIME", double(m_.suite->ltngacttime)));
      if (m_.suite->rad_) m_.suite->rad_->set_solar(meta.scalar("DECLIN", 0.0), meta.scalar("SOLCON", 0.0));
      m_.suite->set_convtrans_stepave_count(int(std::lround(meta.scalar("STEPAVE_COUNT", 0.0))));
    }
    native_run_start = std::lround(meta.scalar("RUN_START_STEP", double(meta.step)));
    for (const auto& [k, v] : meta.scalars)  // the history streams' alarms: init_alarms
      if (k.rfind("HA", 0) == 0) native_alarms_[k] = v;
    // the restart alarm as the run that wrote the file has it (its PrevRingTime, a pending one-shot RingTime of a
    // wrfrst resume): the resumed run rings where the uninterrupted one rings
    // A restart interval changed in this run's configuration (restart.* are not among the recorded options): the
    // alarm as a run resumed from WRF's file has it (input_wrf: RingTime = the restart time +
    // WRF_ALARM_SECS_TIL_NEXT_RING_51 of the file, PrevRingTime = the restart time)
    native_rst_iv_same_ = std::abs(meta.scalar("RST_IV_CFG", rst_iv_s_) - rst_iv_s_) <= 1e-9 * std::max(1.0, rst_iv_s_);
    if (native_rst_iv_same_) {
      native_rst_prev_ = meta.scalar("RST_PREV", double(meta.step) * g.clock_dt());
      native_rst_ring_time_ = meta.scalar("RST_RING_TIME", -1.0);
    }
    aux4_first_s_ = meta.scalar("AUX4_FIRST_S", aux4_first_s_);
    if (meta.scalar("AUX4_READ", 0.0) != 0.0) aux4_read_step_ = meta.step;
    aux10_first_s_ = meta.scalar("AUX10_FIRST_S", aux10_first_s_);
    if (meta.scalar("AUX10_READ", 0.0) != 0.0) aux10_read_step_ = meta.step;
    aux10_no_stop_ = meta.scalar("AUX10_NO_STOP", 0.0) != 0.0;
    aux9_first_s_ = meta.scalar("AUX9_FIRST_S", aux9_first_s_);
    if (meta.scalar("AUX9_READ", 0.0) != 0.0) aux9_read_step_ = meta.step;
    aux9_no_stop_ = meta.scalar("AUX9_NO_STOP", 0.0) != 0.0;
  }

  if (meta.nx != g.nx || meta.ny != g.ny || meta.nz != g.nz) {
    throw std::runtime_error("restart file grid dimension mismatch");
  }
  if (!m_.adapt && std::abs(meta.dt - g.dt) > 1e-6 * g.dt) {
    throw std::runtime_error("restart file dt (" + std::to_string(meta.dt) + ") does not match grid dt (" + std::to_string(g.dt) + ")");
  }

  start_step = meta.step;
  // RESTART_ALARM (an input alarm for input_wrf, share/input_wrf.F:236-279): it keeps the namelist's interval and gets
  // RingTime = the restart time + WRF_ALARM_SECS_TIL_NEXT_RING_51; its PrevRingTime is the restart time (the resumed
  // run's start, ESMF_ClockAddAlarm). ESMF_ClockAdvance rings it at the first step with RingTime <= time <
  // RingTime + dt and sets PrevRingTime to that step's time, so an interval that is not a multiple of dt goes on from
  // there, not from the multiples of the interval. CPPWRF's own restart file carries the same attribute.
  {
    // (another alarm inventory: no RingTime, the namelist's interval from the restart time)
    long rsecs = wrf_file && !wrf_alarms_match(path) ? -1 : wrf_alarm(path, 51).second;
    // input_wrf.F:259-267: the namelist's components, restart_interval and restart_interval_m both counted
    if (wrf_file && rsecs >= 0 && cfg_.get_bool("restart.override_restart_timers", false))
      rsecs = cfg_.get_int("restart.override_seconds", std::lround(rst_iv_s_));
    if (rsecs >= 0 && rsecs < 1700000000) {
      if (m_.adapt) {
        rst_ring_set_ = true;
        rst_ring_t_ = wrf_time::make(rsecs);
      } else {
        // the restart time: start_step time steps (input_wrf's curtime, the resumed clock's start; the file's XTIME is
        // REAL, rounded in a real*4 file: 610 s = 10.166667 min = 610.0000191 s, past the step's tolerance)
        rst_ring_time_ = double(start_step) * g.clock_dt() + double(rsecs);
      }
    }
    if (!wrf_file && native_rst_iv_same_) rst_ring_time_ = native_rst_ring_time_;
  }
  if (m_.nsteps < start_step) {
    throw std::runtime_error("run.run_time (" + std::to_string(m_.run_time) + "s / step " + std::to_string(m_.nsteps) +
                             ") is less than restart file step " + std::to_string(start_step));
  }
  if (wrf_file) {
    // input_wrf (restart_only) sets the alarms from the file: an input alarm (auxinput4) keeps its interval and rings
    // next after WRF_ALARM_SECS_TIL_NEXT_RING seconds (share/input_wrf.F:243-279); the history streams': init_alarms
    if (!wrf_alarms_match(path) && tile::writer())
      std::fprintf(stderr, "cppwrf: %s: MAX_WRF_ALARMS differs from WRF 4.8.0's 55: the restart file's alarms are "
                   "disregarded, as in WRF\n", path.c_str());
    if (m_.adapt) {  // the adaptive time step's restart fields (Registry.EM_COMMON:366-374, 410-412, dtbc)
      AdaptTimeStep& a = *m_.adapt;
      a.last_dt_sec = int(wrf_scalar(path, "LAST_DT_SEC"));
      a.last_dt_sec_num = int(wrf_scalar(path, "LAST_DT_SEC_NUM"));
      a.last_dt_sec_den = int(wrf_scalar(path, "LAST_DT_SEC_DEN"));
      a.last_step_updated = int(wrf_scalar(path, "LAST_STEP_UPDATED"));
      a.stepping_to_time = wrf_scalar(path, "STEPPING_TO_TIME") != 0.0;
      if (m_.suite) {
        m_.suite->radtacttime = real(wrf_scalar(path, "RADTACTTIME"));
        m_.suite->bldtacttime = real(wrf_scalar(path, "BLDTACTTIME"));
        m_.suite->cudtacttime = real(wrf_scalar(path, "CUDTACTTIME"));
      }
      if (m_.bc) m_.bc->dtbc = wrf_scalar(path, "DTBC");
      // the resumed clock starts at the restart time of the file's Times (whole seconds): XTIME of a real*4 file is
      // rounded (3601 s: 60.016666 min, 3600.99998 s), so the second of XTIME whose date is the file's Times
      long secs = long(std::floor(meta.time_sec + 1e-6));
      const std::string times = wrf_times(path);
      for (const long c : {secs, secs + 1, secs - 1})
        if (times.size() == 19 && wrf_io::add_seconds(start_date_, c) == times) {
          secs = c;
          break;
        }
      m_.sim_offset = wrf_time::make(std::int64_t(secs));
      m_.now = wrf_time::Interval{};
      // a run that ends at or before the restart time takes no step (domain_clockisstoptime)
      if (m_.run_time > 0 && m_.sim_offset >= wrf_time::make(std::llround(m_.run_time))) m_.nsteps = start_step;
    }
    if (!m_.adapt) {
      // WRF's resumed clock starts at the namelist start, the restart time of the file's Times in whole seconds
      // (set_timekeeping's integer start_second); CPPWRF's fixed-step clock counts ITIMESTEP x dt. They differ when the
      // restart time is not whole seconds (time_step_fract with a restart interval that is not a multiple of dt) or
      // ITIMESTEP was counted with another dt: not ported (no WRF reference), run only with cppwrf.allow_unverified
      const double clock = double(start_step) * g.clock_dt();
      const std::string times = wrf_times(path);
      const long near = long(std::floor(clock + 1e-6));
      long secs = -1;
      for (long c = near - 2; c <= near + 2 && secs < 0; ++c)
        if (times.size() == 19 && wrf_io::add_seconds(start_date_, c) == times) secs = c;
      if (times.size() == 19 && (secs < 0 || std::abs(clock - double(secs)) > 1e-9 * std::max(1.0, clock))) {
        const std::string what = path + ": the restart time " + times + " is not ITIMESTEP (" +
                                 std::to_string(start_step) + ") x dt (" + std::to_string(g.clock_dt()) + " s) = " +
                                 std::to_string(clock) + " s after " + start_date_ +
                                 " (WRF resumes at the file's whole-second time; CPPWRF counts time steps)";
        if (!cfg_.get_bool("cppwrf.allow_unverified", false))
          throw std::runtime_error(what + ": a resume from a restart time that is not whole seconds, or after a change of "
                                   "time step, is unverified; set cppwrf.allow_unverified = true (namelist.input: "
                                   "&cppwrf allow_unverified = .true. /) to run it");
        std::fprintf(stderr, "cppwrf: warning: %s; run because cppwrf.allow_unverified = true is set\n", what.c_str());
        const std::string entry = "restart_clock=itimestep_x_dt:unverified";
        io::append_combination_attribute(entry);
        if (wrfout_) wrfout_->add_unverified(entry);
      }
    }
    // an input alarm whose next ring in the file lies further ahead than the run's interval: the interval was
    // shortened since the file was written, where wrf.exe's alarm (the file's ring time with the new interval,
    // input_wrf.F:255-271) is not reproduced here
    auto check_aux_iv = [&](long secs, double iv_s, const char* what) {
      if (secs >= 0 && secs < 1700000000 && iv_s > 0 && double(secs) > iv_s + 1e-6)
        throw std::runtime_error(path + ": the next " + what + " input in the file is " + std::to_string(secs) +
                                 " s ahead, more than the run's interval (" + std::to_string(std::lround(iv_s)) +
                                 " s): resuming with a shorter input interval is not supported");
    };
    const bool alarms = wrf_alarms_match(path);
    const double iv4 = m_.suite && m_.suite->options().sst_update == 1 ? cfg_.get_double("phys.auxinput4_interval", 0.0) * 60.0 : 0.0;
    const double iv10 = aux10_on() ? double(m_.suite->options().fdda.interval_m) * 60.0 : 0.0;
    const double iv9 = aux9_on() ? double(m_.suite->options().fdda.sinterval_m) * 60.0 : 0.0;
    const auto [aring, asecs] = resumed_alarm(path, 30, iv4);
    if (m_.suite && m_.suite->options().sst_update == 1)
      check_aux_iv(asecs, iv4, "AUXINPUT4 (wrflowinp)");
    const auto [ring10, secs10] = resumed_alarm(path, 36, iv10);  // AUXINPUT10_ALARM (grid_fdda)
    const auto [ring9, secs9] = resumed_alarm(path, 35, iv9);     // AUXINPUT9_ALARM (grid_sfdda)
    if (aux10_on()) check_aux_iv(secs10, iv10, "AUXINPUT10 (wrffdda)");
    if (aux9_on()) check_aux_iv(secs9, iv9, "AUXINPUT9 (wrfsfdda)");
    if (asecs >= 0 && asecs < 1700000000) aux4_first_s_ = double(start_step) * g.clock_dt() + double(asecs);
    aux4_ring_at_start_ = aring == 1 ? 1 : 0;
    if (secs10 >= 0 && secs10 < 1700000000) aux10_first_s_ = double(start_step) * g.clock_dt() + double(secs10);
    aux10_ring_at_start_ = ring10 == 1 ? 1 : 0;
    if (alarms && secs10 >= 0) aux10_no_stop_ = true;  // input_wrf's WRFU_AlarmSet without StopTime
    if (secs9 >= 0 && secs9 < 1700000000) aux9_first_s_ = double(start_step) * g.clock_dt() + double(secs9);
    aux9_ring_at_start_ = ring9 == 1 ? 1 : 0;
    if (alarms && secs9 >= 0) aux9_no_stop_ = true;
    if (m_.suite) m_.suite->nsteps = int(wrf_scalar(path, "NSTEPS"));  // grid%nsteps (clwrf_output_calc)
    // grid%ltngacttime (Registry r; lightning_init leaves it on a restart)
    if (m_.suite && m_.suite->options().lightning_option != 0)
      m_.suite->ltngacttime = real(wrf_scalar(path, "LTNGACTTIME"));
    // grid%declin, grid%solcon (Registry r) of the last radiation call: slope_rad's TOPO_RAD_ADJ reads DECLIN until
    // the next one, and the next wrfrst file writes them
    if (m_.suite && m_.suite->rad_)
      m_.suite->rad_->set_solar(wrf_scalar(path, "DECLIN"), wrf_scalar(path, "SOLCON"));
    if (m_.suite && m_.suite->options().tmn_update == 1) {  // tmnupdate's NYEAR and NDAY (Registry r)
      m_.suite->nyear = int(std::lround(wrf_scalar(path, "NYEAR")));
      m_.suite->nday = real(wrf_scalar(path, "NDAY"));
    }
  }

  // a decomposed run: every worker read the file (whole fields) and keeps the points it holds
  auto put = [&](auto& f, std::vector<real>& whole) {
    const std::vector<real> h = tile::local_part(f, whole);
    copy_to_dev(f.data() - f.layout().offset, h.data(), f.layout().total * sizeof(real));
  };
  // CPPWRF's own file: the halo points as the run had them (HALO_<name>, save_restart_file). The format version
  // (check_native_restart) has them for every field the file has: each one must be there, of rank 1 with the
  // field's halo count (dimension halo_<count>), read only after those checks
  io_netcdf::ScopedNcFile hid;
  if (!wrf_file) {
    const int rc = nc_open(path.c_str(), NC_NOWRITE, hid.ptr());
    if (rc != NC_NOERR) throw std::runtime_error(path + ": cannot reopen for the halo points: " + nc_strerror(rc));
  }
  auto halo_of = [&](auto& f, const std::string& name) {
    fill_halo(f, g);
    if (wrf_file) return;
    const std::size_t n = halo_count(f.layout());
    if (n == 0) return;
    const std::vector<double> o =
        io_netcdf::read_record(hid, path, "HALO_" + name, {{"halo_" + std::to_string(n), n}});
    if (!set_halo_points(f, o)) throw std::runtime_error(path + ": HALO_" + name + " does not fit the field");
  };
  for (const auto& t : targets3) {
    put(*t.f, bufs[t.buf_idx]);
    halo_of(*t.f, t.name);
  }
  for (const auto& t : targets2) {
    put(*t.f, bufs[t.buf_idx]);
    halo_of(*t.f, t.name);
  }
  hid.close();
  for (const auto& [name, idx] : targets_dfi)
    m_.init_out[name] = std::vector<double>(bufs[idx].begin(), bufs[idx].end());
  if (wrfout_ && !targets_dfi.empty()) wrfout_->take_dfi_moist();
  std::vector<HaloField> base_halos;
  for (const auto& t : targets_b) {
    if (t.f3) put(*t.f3, bufs[t.buf_idx]);
    else put(*t.f2, bufs[t.buf_idx]);
    base_halos.push_back(t.f3 ? HaloField(*t.f3) : HaloField(*t.f2));
  }
  // start_em on a restart: set_physical_bc2d / 3d of the base state (ht, mub, phb, pb, alb, t_init, the map
  // factors, f, e, sina, cosa) from the file's values, and HALO_EM_INIT
  fill_halos(base_halos, g);
  for (const auto& t : targets_i) {
    std::vector<int> hw(bufs[t.buf_idx].size());
    for (size_t k = 0; k < hw.size(); ++k) hw[k] = int(std::lround(bufs[t.buf_idx][k]));
    t.f->upload(tile::local_part(*t.f, hw));
  }
  run_start_step_ = wrf_file ? start_step : native_run_start;
  if (m_.suite) m_.suite->restarted(start_step, wrf_file, native_run_start);
  if (rk && rk->physics()) rk->physics()->itimestep = start_step;
  // phy_init's thompson_init on a restart too (module_physics_init.F:4723: start_of_simulation .or. restart), on the
  // file's state (Model::build ran it on wrfinput's): it changes QNWFA / QNIFA and QNWFA2D only where the file's are
  // all below eps (a file without aerosols); CPPWRF's own file continues the run that wrote it
  if (wrf_file && rk && rk->physics() && rk->physics()->params().mp_physics == 28)
    rk->physics()->init_aerosols(st, *m_.base);
}
#endif

// The simulation start (SIMULATION_START_DATE, the files' dates count from it): run.start_date, else the input's
// start. A run resumed from a WRF restart file takes the file's (input_wrf: simulation_start_* of the restart file;
// the namelist's start_* of a resumed run are the restart time); so does a run resumed from CPPWRF's own file, which
// carries the simulation start of the run that wrote it (that run resumed from a wrfrst file: its file's)
std::string DomainRunner::simulation_start() const {
  std::string sd = cfg_.get_string("run.start_date", !m_.start_date.empty() ? m_.start_date : "2000-01-01_00:00:00");
#ifdef CPPWRF_HAVE_NETCDF
  const std::string rf = cfg_.get_string("run.restart_file", "");
  if (!rf.empty()) {
    const std::string f = global_text(rf, "SIMULATION_START_DATE");
    if (f.size() >= 19) sd = f.substr(0, 19);
  }
#endif
  return sd;
}

// Output field lists and the wrfout writer (also called by the nest driver before start(), so that
// the nest initialisation feedback reaches the parent's first history frame)
void DomainRunner::prepare_output() {
  if (output_prepared_) return;
  output_prepared_ = true;
  if (start_date_.empty()) start_date_ = simulation_start();
  // grid_sfdda on any domain (a nest's [d0N] fdda_grid_sfdda too): one patch only, as model.cpp refuses for domain 1
  if (aux9_on() && (tile::tiled() || tile::count() > 1))
    throw std::runtime_error("fdda.grid_sfdda = 1 with run.tiles or run.ranks is not supported (surface analysis "
                             "nudging is proven in one patch only)");
  if (m_.rk && m_.rk->physics()) {
    extra_2d_ = {&m_.rk->physics()->rainnc, &m_.rk->physics()->rainncv};
    if (m_.rk->physics()->ice_precip()) {
      extra_2d_.push_back(&m_.rk->physics()->snownc);
      extra_2d_.push_back(&m_.rk->physics()->snowncv);
      extra_2d_.push_back(&m_.rk->physics()->graupelnc);
      extra_2d_.push_back(&m_.rk->physics()->graupelncv);
      extra_2d_.push_back(&m_.rk->physics()->sr);
    }
    if (m_.rk->physics()->hail())
      for (const Field2* f : {&m_.rk->physics()->hailnc, &m_.rk->physics()->hailncv}) extra_2d_.push_back(f);
    if (m_.rk->physics()->params().mp_physics == 28)
      for (const Field2* f : {&m_.rk->physics()->qnwfa2d, &m_.rk->physics()->qnifa2d}) extra_2d_.push_back(f);
    if (m_.rk->physics()->refl_10cm.layout().total > 0) extra_3d_.push_back(&m_.rk->physics()->refl_10cm);
    if (const dyn::PhysicsCoupling* pc = m_.rk->physics(); pc->god()) {  // Goddard: RE_*_GSFC, ACPHYS*, PHYS_TOT
      extra_3d_.insert(extra_3d_.end(), {&pc->re_cloud_gsfc, &pc->re_rain_gsfc, &pc->re_ice_gsfc, &pc->re_snow_gsfc,
                                         &pc->re_graupel_gsfc, &pc->re_hail_gsfc, &pc->acphysc, &pc->acphyse,
                                         &pc->acphysd, &pc->acphyss, &pc->acphysm, &pc->acphysf, &pc->acphys_tot,
                                         &pc->phys_tot});
      if (!pc->params().microp_re) extra_3d_.insert(extra_3d_.end(), {&pc->re_cloud, &pc->re_ice, &pc->re_snow});
    }
    if (const dyn::PhysicsCoupling* pc = m_.rk->physics(); pc->fer())  // Ferrier-Aligo's fractions
      extra_3d_.insert(extra_3d_.end(), {&pc->f_ice_phy, &pc->f_rain_phy, &pc->f_rimef_phy});
    if (const dyn::PhysicsCoupling* pc = m_.rk->physics(); pc->p3())  // P3's restart and history fields
      extra_3d_.insert(extra_3d_.end(),
                       {&pc->th_old, &pc->qv_old, &pc->vmi3d, &pc->di3d, &pc->rhopo3d, &pc->re_cloud, &pc->re_ice});
  }
  if (m_.suite) {  // column physics surface and cumulus fields (WRF names in lower case)
    const phys::driver::PhysicsSuite& su = *m_.suite;
    for (const Field2* f : {&su.hfx, &su.qfx, &su.lh, &su.ust, &su.znt, &su.pblh, &su.tsk, &su.grdflx, &su.qsfc,
                            &su.flhc, &su.flqc, &su.t2, &su.th2, &su.q2, &su.u10, &su.v10, &su.psfc, &su.albedo,
                            &su.albbck, &su.emiss, &su.canwat, &su.snow, &su.snowh, &su.snowc, &su.noahres,
                            &su.acgrdflx, &su.achfx, &su.aclhf, &su.sfcevp, &su.potevp, &su.mol, &su.rmol, &su.br,
                            &su.wspd, &su.fm, &su.fh, &su.zol, &su.regime, &su.sfcexc, &su.lai, &su.xland,
                            &su.rainc, &su.raincv, &su.nca, &su.pratec, &su.cutop, &su.cubot, &su.htop, &su.hbot})
      extra_2d_.push_back(f);
    extra_3d_.insert(extra_3d_.end(), {&su.tslb, &su.smois, &su.sh2o, &su.pt.rublten, &su.pt.rvblten, &su.pt.rthblten,
                                       &su.pt.rqvblten, &su.exch_h});
    if (phys::driver::myj_family(su.options())) {
      for (const Field2* f : {&su.thz0, &su.uz0, &su.vz0, &su.akhs, &su.akms, &su.ct, &su.tshltr, &su.th10, &su.qshltr,
                              &su.q10, &su.pshltr, &su.u10e, &su.v10e, &su.mixht})
        extra_2d_.push_back(f);
      extra_3d_.insert(extra_3d_.end(), {&su.tke_pbl, &su.el_pbl});
    }
    if (su.options().sf_surface_physics == 4) {
      for (const Field2* f : {&su.tvxy, &su.tgxy, &su.canicexy, &su.canliqxy, &su.eahxy, &su.tahxy, &su.cmxy,
                              &su.chxy, &su.fwetxy, &su.sneqvoxy, &su.alboldxy, &su.qsnowxy, &su.qrainxy, &su.wslakexy,
                              &su.zwtxy, &su.waxy, &su.wtxy, &su.lfmassxy, &su.rtmassxy, &su.stmassxy, &su.woodxy,
                              &su.stblcpxy, &su.fastcpxy, &su.xsaixy, &su.taussxy, &su.smcwtdxy, &su.deeprechxy,
                              &su.rechxy, &su.t2mvxy, &su.t2mbxy, &su.q2mvxy, &su.q2mbxy, &su.tradxy, &su.neexy,
                              &su.gppxy, &su.nppxy, &su.fvegxy, &su.runsfxy, &su.runsbxy, &su.ecanxy, &su.edirxy,
                              &su.etranxy, &su.fsaxy, &su.firaxy, &su.aparxy, &su.psnxy, &su.savxy, &su.sagxy,
                              &su.rssunxy, &su.rsshaxy, &su.bgapxy, &su.wgapxy, &su.tgvxy, &su.tgbxy, &su.chvxy,
                              &su.chbxy, &su.shgxy, &su.shcxy, &su.shbxy, &su.evgxy, &su.evbxy, &su.ghvxy, &su.ghbxy,
                              &su.irgxy, &su.ircxy, &su.irbxy, &su.trxy, &su.evcxy, &su.chleafxy, &su.chucxy,
                              &su.chv2xy, &su.chb2xy, &su.fsatxy, &su.wsurfxy, &su.rs, &su.sfcrunoff, &su.udrunoff, &su.acsnow, &su.acsnom})
        extra_2d_.push_back(f);
    }
    if (su.radiation_on()) {
      for (const Field2* f : {&su.glw, &su.gsw, &su.swdown, &su.coszen}) extra_2d_.push_back(f);
      extra_3d_.push_back(&su.pt.rthraten);
      extra_3d_.push_back(&su.cldfra);
      if (auto* pc = m_.rk->physics(); pc && pc->params().microp_re && !pc->p3())
        extra_3d_.insert(extra_3d_.end(), {&pc->re_cloud, &pc->re_ice, &pc->re_snow});
    }
    if (su.options().cu_physics != 0)
    {
      extra_3d_.insert(extra_3d_.end(), {&su.w0avg, &su.pt.rthcuten, &su.pt.rqvcuten, &su.pt.rqccuten});
      if (m_.st->P_QR >= 0) extra_3d_.push_back(&su.pt.rqrcuten);
      if (m_.st->P_QI >= 0) extra_3d_.push_back(&su.pt.rqicuten);
      if (m_.st->P_QS >= 0) extra_3d_.push_back(&su.pt.rqscuten);
      if (su.options().cu_physics == 16 || su.options().cu_physics == 3 || su.options().cu_physics == 5)
        extra_3d_.insert(extra_3d_.end(), {&su.pt.rucuten, &su.pt.rvcuten, &su.pt.rthften, &su.pt.rqvften});
      if (su.options().cu_physics == 6 || su.options().cu_physics == 11)
        extra_3d_.insert(extra_3d_.end(), {&su.pt.rucuten, &su.pt.rvcuten, &su.pt.rqvften});
    }
    if (m_.st->P_QC >= 0) extra_3d_.push_back(&su.pt.rqcblten);
    if (m_.st->P_QI >= 0) extra_3d_.push_back(&su.pt.rqiblten);
  }

#ifdef CPPWRF_HAVE_NETCDF
  if ((write_wrfout_ || need_history_) && !wrfout_)
  {
    std::vector<const Field2*> f2 = extra_2d_;
    std::vector<const Field3*> f3;  // first match wins: the microphysics' grid%rho is the last writer
    if (m_.rk && m_.rk->physics())
      for (const Field3* f : m_.rk->physics()->fields()) f3.push_back(f);
    f3.insert(f3.end(), extra_3d_.begin(), extra_3d_.end());
    if (m_.suite) {
      for (const Field2* f : m_.suite->fields2()) f2.push_back(f);
      for (const Field3* f : m_.suite->fields3()) f3.push_back(f);
    }
    if (m_.diff) {
      for (const Field3* f : m_.diff->fields()) f3.push_back(f);
      for (const Field2* f : m_.diff->fields2()) f2.push_back(f);
    }
    // output.wrf_dir: the directory of the WRF files (wrfout, wrfrst, auxhist; default: the domain's output directory)
    wrfout_ = std::make_unique<WrfHistory>(cfg_, m_, cfg_.get_string("output.wrf_dir", out_dir_), domain_tag_,
                                           start_date_, f2, f3);
    if (!plz_start_state_.empty()) wrfout_->plz_start_state(std::move(plz_start_state_));
    if (m_.rk) m_.rk->on_first_rk_prep = [this] { wrfout_->first_rk_prep(); };
  }
#endif
}

bool DomainRunner::start() {
  const Grid& g = m_.g;
  dyn::State& st = *m_.st;
  dyn::BaseState& base = *m_.base;
  const dyn::LargeStepParams& lp = m_.lp;
  const dyn::AcousticParams& ap = m_.ap;
  const cases::CaseDef& cd = m_.cd;

  diag_iv_ = cfg_.get_int("output.diag_interval", 10);
  out_iv_ = cfg_.get_int("output.out_interval", std::max(1L, m_.nsteps));
  if (diag_iv_ < 1) throw std::runtime_error("output.diag_interval must be >= 1 (got " + std::to_string(diag_iv_) + ")");
  if (out_iv_ < 1) throw std::runtime_error("output.out_interval must be >= 1 (got " + std::to_string(out_iv_) + ")");
  init_streams();
  if ((cfg_.get_int("diags.p_lev_diags", 0) == 1) != std::any_of(streams_.begin(), streams_.end(), [](const HistStream& h) { return h.level_diag && h.stream == 23; }))
    throw std::runtime_error("diags.p_lev_diags = 1 goes with output.auxhist23 (WRF: auxhist23_interval and io_form_auxhist23)");
  if ((cfg_.get_int("diags.z_lev_diags", 0) == 1) != std::any_of(streams_.begin(), streams_.end(), [](const HistStream& h) { return h.level_diag && h.stream == 22; }))
    throw std::runtime_error("diags.z_lev_diags = 1 goes with output.auxhist22 (WRF: auxhist22_interval and io_form_auxhist22)");

  // SMS-3DTKE (dyn.km_opt = 5): proven against WRF (-r8, -r8d8, real*4) on single real-data domains, one patch, with
  // the revised MM5 (sf_sfclay_physics 1) and the MYNN (5) surface layers; check_a_mundo's pairings (diff_opt 2,
  // bl_pbl_physics 0: DiffusionDriver; not cu_physics 11) are refused as in WRF
  if (m_.km_opt == 5 && m_.diff_opt != 0) {
    const std::string sms = "SMS-3DTKE (dyn.km_opt = 5)";
    if (cfg_.get_int("phys.cu_physics", 0) == 11)
      throw std::runtime_error("cu_physics = 11 cannot work with the 3DTKE scheme (dyn.km_opt = 5; WRF check_a_mundo)");
    const long sfc = cfg_.get_int("phys.sf_sfclay_physics", 0);
    if (sfc != 1 && sfc != 5)
      throw std::runtime_error(sms + " is supported with phys.sf_sfclay_physics = 1 or 5 (WRF also allows 0 and 91: "
                               "not verified)");
    if (cfg_.get_string("run.case", "") != "real") throw std::runtime_error(sms + " is supported for case = real only");
    if (domain_tag_ != "d01" || cfg_.get_int("domains.max_dom", 1) > 1)
      throw std::runtime_error(sms + " in a nested run is not supported");
    if (tile::tiled() || tile::count() > 1) throw std::runtime_error(sms + " with run.tiles or run.ranks is not supported");
    if (m_.adapt) throw std::runtime_error(sms + " with time.adaptive is not supported");
    if (cfg_.get_int("dyn.zadvect_implicit", 0) != 0)
      throw std::runtime_error(sms + " with dyn.zadvect_implicit = 1 (IEVA) is not supported");
    if (g.two_d()) throw std::runtime_error(sms + " on a 2-D domain is not supported");
  }
  if (g.clock_dt() <= 0.0) throw std::runtime_error("time.dt must be > 0 (got " + std::to_string(g.clock_dt()) + ")");
  if (g.nx <= 0) throw std::runtime_error("grid.nx must be > 0 (got " + std::to_string(g.nx) + ")");
  if (g.ny <= 0) throw std::runtime_error("grid.ny must be > 0 (got " + std::to_string(g.ny) + ")");
  if (g.nz <= 0) throw std::runtime_error("grid.nz must be > 0 (got " + std::to_string(g.nz) + ")");
  if (m_.run_time < 0.0) throw std::runtime_error("run.run_time must be >= 0 (got " + std::to_string(m_.run_time) + ")");
  if (m_.run_time > 0.0 && !m_.adapt) {
    double steps_exact = m_.run_time / g.clock_dt();
    if (std::abs(steps_exact - std::round(steps_exact)) > 1e-4) {
      throw std::runtime_error("run.run_time (" + std::to_string(m_.run_time) + ") must be an integer multiple of time.dt (" + std::to_string(g.clock_dt()) + ")");
    }
  }

  std::string restart_file = cfg_.get_string("run.restart_file", "");
  double restart_interval = cfg_.get_double("restart.interval", cfg_.get_double("output.restart_interval", 0.0));
  if (restart_interval < 0.0) throw std::runtime_error("restart.interval must be >= 0 (got " + std::to_string(restart_interval) + ")");
  const auto& history = streams_[0];
  if (write_wrfout_ && history.general && !m_.adapt && history.iv_s > 0 &&
      (!restart_file.empty() || (restart_interval > 0 && restart_interval <= m_.run_time))) {
    const double steps = double(history.iv_s) / g.clock_dt();
    if (steps < 1 || ((domain_tag_ != "d01" || cfg_.get_int("domains.max_dom", 1) > 1) &&
                      std::abs(steps - std::round(steps)) > 1e-9 * steps))
      throw std::runtime_error("WRF history with restart files: an interval shorter than a step or between steps "
                               "in a nested run is not supported");
  }
  rst_iv_s_ = restart_interval;
  rst_end_ = m_.adapt ? 0 : std::lround(cfg_.get_double("restart.end", 0.0) / g.clock_dt());
  if (m_.adapt && cfg_.get_double("restart.end", 0.0) > 0)
    throw std::runtime_error("restart.end is not supported with time.adaptive");
  stop_on_nonfinite_ = cfg_.get_bool("run.stop_on_nonfinite", true);
  write_native_restart_ = cfg_.get_bool("restart.native", true);
  wrf_timing_ = cfg_.get_bool("output.wrf_timing", false);
#ifdef CPPWRF_HAVE_NETCDF
  {  // output.write_queue_mb: the WRF-format files written by a writer thread while the model steps on (0: here)
    const long mb = cfg_.get_int("output.write_queue_mb", 1024);
    if (mb < 0) throw std::runtime_error("output.write_queue_mb must be >= 0 (got " + std::to_string(mb) + ")");
    if (std::size_t(mb) > (std::size_t(-1) >> 21))
      throw std::runtime_error("output.write_queue_mb: " + std::to_string(mb) + " is too large");
    // a decomposed run (tiles, MPI ranks, the tile check's reference run) writes in the model's thread: its host
    // work holds tile::Serial, not the NetCDF lock (wrf_io/output_queue.hpp). The first domain configures the
    // queue for the run; another domain or member with another value is refused (output_queue::configure)
    if (!tile::tiled() && tile::id() >= 0) {
      try {
        wrf_io::output_queue::configure(std::size_t(mb) << 20);
      } catch (const std::exception& e) {
        throw std::runtime_error(domain_tag_ + ": " + e.what());
      }
    }
  }
#endif
  // the non-finite check of every step (else on the diagnostic steps only, output.diag_interval)
  nonfinite_every_step_ = cfg_.get_bool("run.check_nonfinite_every_step", false);
  start_date_ = simulation_start();
  init_time_series();

#ifndef CPPWRF_HAVE_NETCDF
  if (write_wrfout_) {
    throw std::runtime_error("output.format=" + out_fmt_ + " requires NetCDF support (CPPWRF_HAVE_NETCDF)");
  }
  if (rst_iv_s_ > 0 || !restart_file.empty()) {
    throw std::runtime_error("restarts require NetCDF support (CPPWRF_HAVE_NETCDF)");
  }
#endif

  // auxinput4_interval / gfdda_interval_m must be multiples of dt: WRF's AUXINPUT4 / AUXINPUT10 alarm rings at the
  // first step at or past each interval (ESMF_ClockAdvance), input_wrf finds no wrflowinp / wrffdda record of that
  // time and stops ("Could not find matching time in input file", share/input_wrf.F:1105-1160, 1285)
  if (!m_.adapt) {
    auto check_iv = [&](double iv, const char* key, const char* file) {
      const double st = iv / g.clock_dt();
      if (iv > 0 && std::abs(st - std::round(st)) > 1e-9 * st) {
        char b[400];
        std::snprintf(b, sizeof b, "%s (%g s) is not a multiple of time.dt (%g s): WRF's alarm rings at the first step "
                      "past the interval, finds no %s record of that time and stops (\"Could not find matching time "
                      "in input file\")", key, iv, double(g.clock_dt()), file);
        throw std::runtime_error(b);
      }
    };
    if (m_.suite && m_.suite->options().sst_update == 1)
      check_iv(cfg_.get_double("phys.auxinput4_interval", 0.0) * 60.0, "phys.auxinput4_interval", "wrflowinp");
    if (aux10_on())
      check_iv(double(m_.suite->options().fdda.interval_m) * 60.0, "fdda.gfdda_interval_m", "wrffdda");
    if (aux9_on())
      check_iv(double(m_.suite->options().fdda.sinterval_m) * 60.0, "fdda.sgfdda_interval_m", "wrfsfdda");
  }
  prepare_output();  // reads the output.* keys
#ifdef CPPWRF_HAVE_NETCDF
  if (wrfout_) {  // grid%io_intervals (domain_alarm_create): the configuration's intervals, before a restart file's
    for (const HistStream& h : streams_) wrfout_->set_io_interval(h.stream, h.iv_s);
    std::vector<int> written;
    for (const HistStream& h : streams_)
      if (h.write) written.push_back(h.stream);
    wrfout_->set_streams(written, restart_interval > 0 || !restart_file.empty());
  }
#endif
  check_config_keys(cfg_);  // a key no code reads (misspelled, wrong section, not ported) is an error

  start_step = 0;
  run_start_step_ = 0;
  native_rst_prev_ = -1.0;
  native_rst_iv_same_ = true;
#ifdef CPPWRF_HAVE_NETCDF
  if (!restart_file.empty() && level_diags() && (domain_tag_ != "d01" || cfg_.get_int("domains.max_dom", 1) > 1))
    throw std::runtime_error("output.auxhist22 / auxhist23 (z_lev_diags, p_lev_diags) in a resumed nested run are not "
                             "supported");
  if (!restart_file.empty()) load_restart_file(restart_file);
#endif
  init_alarms(restart_file);
#ifdef CPPWRF_HAVE_NETCDF
  if (!restart_file.empty() && wrfout_) {
    // the start of this run (a wrfrst resume), or of the run that wrote CPPWRF's own file (START_DATE, alarm 55,
    // adjust_output_times): before the frames written at the restart time
    wrfout_->set_restart_time(m_.adapt ? wrf_time::real_time<double>(m_.sim_offset) : double(run_start_step_) * g.clock_dt());
    if (level_diags()) wrfout_->plz_start(true);  // start_em's pld / zld of the restart's fields
    if (is_wrfrst(restart_file)) {
      wrfout_->phy_init_from_restart(restart_file, start_step);
      // a nest's: after the parent's first med_nest_force (write_resumed_start)
      resumed_start_ = true;
      if (domain_tag_ == "d01") write_resumed_start();
    }
  }
#endif
  // the alarm's PrevRingTime starts at the run's start (ESMF_Clock.F90:773); CPPWRF's own file: as it was there
  rst_prev_ = native_rst_prev_ >= 0.0 ? native_rst_prev_ : double(start_step) * g.clock_dt();
  if (m_.adapt) {
    rst_iv_t_ = wrf_time::make(std::llround(rst_iv_s_));
    if (rst_iv_s_ != std::floor(rst_iv_s_)) throw std::runtime_error("restart.interval must be whole seconds");
    if (m_.suite && m_.suite->options().sst_update == 1)
      throw std::runtime_error("sst_update with time.adaptive is not supported (the auxinput4 alarm by time is not ported)");
  }
  if (aux10_on()) {  // set_timekeeping: StopTime = the run's start + auxinput10_end_h (none without an end)
    const int end_h = m_.suite->options().fdda.end_h;
    // the run's start: this one's, or (resumed from CPPWRF's own file) that of the run that wrote the file
    aux10_stop_s_ = end_h > 0 && !aux10_no_stop_ ? double(m_.suite->run_start_step) * g.clock_dt() + double(end_h) * 3600.0
                                                  : -1.0;
    if (wrfout_)
      wrfout_->set_auxinput10_alarm(double(m_.suite->options().fdda.interval_m) * 60.0, aux10_first_s_, aux10_stop_s_);
  }
  if (aux9_on()) {  // set_timekeeping: AUXINPUT9_ALARM's StopTime = the run's start + auxinput9_end_h
    const int end_h = m_.suite->options().fdda.send_h;
    aux9_stop_s_ = end_h > 0 && !aux9_no_stop_ ? double(m_.suite->run_start_step) * g.clock_dt() + double(end_h) * 3600.0
                                                : -1.0;
    if (wrfout_)
      wrfout_->set_auxinput9_alarm(double(m_.suite->options().fdda.sinterval_m) * 60.0, aux9_first_s_, aux9_stop_s_);
  }

  // a decomposed run: the writer (core/tiles.hpp) makes the files; every worker takes part in the gathers
  const bool wr = tile::writer();
  if (wr) std::filesystem::create_directories(out_dir_);

  // run.json
  {
    io::JsonWriter j;
    j.start_object();
    j.key("grid"); j.start_object();
    j.key_value("nx", (long long)g.nx); j.key_value("ny", (long long)g.ny); j.key_value("nz", (long long)g.nz);
    j.key_value("dx", g.dx); j.key_value("dy", g.dy); j.key_value("dt", g.dt);
    j.key_value("ztop", g.ztop); j.key_value("p_top", g.p_top);
    j.key_value("bc_x", std::string_view(bc_name(g.bc_x))); j.key_value("bc_y", std::string_view(bc_name(g.bc_y)));
    j.key("eta_levels"); j.start_array(); for (double e : m_.eta) j.write_double(e); j.end_array();
    j.end_object();
    j.key_value("case", std::string_view(cname_));
    j.key("case_params"); j.start_object();
    for (auto& [k, v] : cd.params) j.key_value(k, v);
    j.end_object();
    j.key("params"); j.start_object();
    j.key_value("epssm", double(ap.epssm)); j.key_value("smdiv", double(ap.smdiv)); j.key_value("emdiv", double(ap.emdiv));
    j.key_value("khdif", double(lp.khdif)); j.key_value("kvdif", double(lp.kvdif));
    j.key_value("top_lid", lp.top_lid); j.key_value("time_step_sound", (long long)m_.n_sound);
    j.key_value("run_time", m_.run_time); j.key_value("nsteps", (long long)m_.nsteps);
    j.key_value("h_adv_order", (long long)lp.h_adv_order); j.key_value("v_adv_order", (long long)lp.v_adv_order);
    j.key_value("hybrid_opt", (long long)m_.hybrid_opt);
    j.key_value("diff_opt", (long long)m_.diff_opt);
    j.key_value("km_opt", (long long)m_.km_opt);
    j.key_value("pr_inv", double(lp.pr_inv));
    j.key_value("moist_adv_opt", (long long)m_.sp.moist_adv_opt); j.key_value("scalar_adv_opt", (long long)m_.sp.scalar_adv_opt);
    j.key("scalars"); j.start_array(); for (auto& n : st.q_names) j.write_string(n); j.end_array();
    j.key_value("n_moist", (long long)st.n_moist);
    j.key_value("mp_physics", (long long)(m_.rk && m_.rk->physics() ? m_.rk->physics()->params().mp_physics : 0));
    j.end_object();
    j.key_value("precision", std::string_view(precision_name));
    j.key_value("backend", std::string_view(backend_name()));
    j.key_value("small_step", dyn::RK3::small_step_available());
    j.key_value("config_raw", std::string_view("__CPPWRF_CONFIG_JSON_RAW__"));
    j.end_object();
    std::string js = j.str();
    std::string cj = cfg_.to_json();
    std::string token = "\"config_raw\":\"__CPPWRF_CONFIG_JSON_RAW__\"";
    auto pos = js.find(token);
    if (pos != std::string::npos) {
      js.replace(pos, token.size(), "\"config\":" + cj);
    }
    if (wr) io::write_text_file_atomic(out_dir_ + "/run.json", js + "\n");
  }

  // Preserve pre-restart rows in diag.csv verbatim (M7)
  std::vector<std::string> pre_diag_lines;
  if (start_step > 0 && std::filesystem::exists(out_dir_ + "/diag.csv")) {
    std::ifstream f(out_dir_ + "/diag.csv");
    std::string line;
    if (std::getline(f, line)) {
      while (std::getline(f, line)) {
        if (line.empty()) continue;
        auto comma = line.find(',');
        if (comma != std::string::npos) {
          try {
            long step_val = std::stol(line.substr(0, comma));
            if (step_val < start_step) {
              pre_diag_lines.push_back(line);
            }
          } catch (...) {}
        }
      }
    }
  }

  if (wr)
    diag_ = std::make_unique<io::DiagWriter>(out_dir_ + "/diag.csv",
                                           std::vector<std::string>{"step", "time", "max_abs_u", "max_abs_v", "max_abs_w", "min_th_pert", "max_th_pert",
                                                                    "dry_mass", "theta_mass", "total_energy", "wall_s"});
  for (const auto& line : pre_diag_lines) {
    if (diag_) diag_->raw_line(line);
  }

  if (wr) snap_ = std::make_unique<io::SnapshotWriter>(out_dir_);
  dg_ = std::make_unique<dyn::Diagnostics>(g, cfg_.get_int("dyn.use_theta_m", 1) == 1);

  prepare_output();

  t0_ = std::chrono::steady_clock::now();
  step_time = 0.0;

  if (wr)
    std::printf("cppwrf: case=%s grid=%dx%dx%d dx=%g dt=%g n_sound=%d steps=%ld backend=%s precision=%s\n",
              cname_.c_str(), g.nx, g.ny, g.nz, g.dx, g.dt, m_.n_sound, m_.nsteps, backend_name(), precision_name);

  if (!do_diag(start_step)) return false;
  if (start_step == 0) do_snap(start_step);
  device_memory_report("after the setup");
  wrf_tick_ = std::chrono::steady_clock::now();
  return true;
}

// WRF's end_timing: "Timing for <what>: <F10.5> elapsed seconds"
void DomainRunner::wrf_timing_line(const std::string& what, std::chrono::steady_clock::time_point since) const {
  if (!tile::writer()) return;
  const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
  std::printf("Timing for %s: %10.5f elapsed seconds\n", what.c_str(), s);
  std::fflush(stdout);
}

// output.tslist (WRF's tslist file; wrf2cppwrf: the namelist directory's tslist): calc_ts_locations at the start
void DomainRunner::init_time_series() {
  TsOptions o;
  o.tslist = cfg_.get_string("output.tslist", "");
  if (o.tslist.empty()) return;
  o.max_ts_locs = int(cfg_.get_int("output.max_ts_locs", 5));
  o.ts_buf_size = int(cfg_.get_int("output.ts_buf_size", 200));
  o.max_ts_level = int(cfg_.get_int("output.max_ts_level", 15));
  o.unstagger = cfg_.get_bool("output.tslist_unstagger_winds", false);
  if (o.ts_buf_size < 1) throw std::runtime_error("output.ts_buf_size must be >= 1");
  // proven against WRF -r8 only (suite cases TS1, TS2); no real*4 reference
  if (std::is_same_v<real, float>)
    throw std::runtime_error("output.tslist (time series) is supported in FP64 only (no real*4 reference)");
  if (tile::tiled() || tile::count() > 1)
    throw std::runtime_error("output.tslist with run.tiles or run.ranks is not supported");
  if (m_.xlat.empty() || !m_.suite)
    throw std::runtime_error("output.tslist: the time series need a real-data run with the column physics");
  TimeSeries::Domain d;
  d.id = domain_tag_.size() == 3 && domain_tag_[0] == 'd' ? std::stoi(domain_tag_.substr(1)) : 1;
  d.nx = m_.g.nx; d.ny = m_.g.ny; d.nz = m_.g.nz;
  d.map_proj = m_.map_proj; d.truelat1 = m_.truelat1; d.truelat2 = m_.truelat2; d.stand_lon = m_.stand_lon;
  d.dx = m_.g.dx;
  d.xlat = m_.xlat; d.xlong = m_.xlong;
  {
    std::vector<real> h;
    m_.base->ht.download(h);
    const Layout& L = m_.base->ht.layout();
    d.hgt.resize(std::size_t(d.nx) * std::size_t(d.ny));
    for (int j = 0; j < d.ny; ++j)
      for (int i = 0; i < d.nx; ++i) d.hgt[std::size_t(i) + std::size_t(j) * std::size_t(d.nx)] = double(h[L.index(i, j, 0)]);
  }
  d.start_date = start_date_;
  d.out_dir = cfg_.get_string("output.wrf_dir", out_dir_);  // with the wrfout files (WRF: the run directory)
  ts_ = std::make_unique<TimeSeries>(o, d);
}

// med_after_solve_io: calc_ts at the step's end, before the nests' steps and their feedback (a nest run: after_solve;
// one domain: after_step, nothing between)
void DomainRunner::sample_time_series(long n) {
  if (!ts_ || ts_step_ == n) return;
  ts_step_ = n;
  ts_->sample(*m_.st, *m_.base, m_.suite.get(), m_.rk && m_.rk->physics() ? &m_.rk->physics()->rainnc : nullptr,
              double(wrf_time::minutes<real>(elapsed(n))));
}

void DomainRunner::keep_plz_start_state() {
  if (cfg_.get_int("diags.p_lev_diags", 0) != 1 && cfg_.get_int("diags.z_lev_diags", 0) != 1) return;
  const dyn::State& s = *m_.st;
  const int nx = m_.g.nx, ny = m_.g.ny, nz = m_.g.nz;
  auto keep = [&](const char* name, const Field3& f, int ni, int nj, int nk) {
    std::vector<real> h;
    f.download(h);
    const Layout& L = f.layout();
    std::vector<double>& o = plz_start_state_[name];
    o.resize(std::size_t(ni) * std::size_t(nj) * std::size_t(nk));
    for (int k = 0; k < nk; ++k)
      for (int j = 0; j < nj; ++j)
        for (int i = 0; i < ni; ++i)
          o[(std::size_t(k) * std::size_t(nj) + std::size_t(j)) * std::size_t(ni) + std::size_t(i)] = double(h[L.index(i, j, k)]);
  };
  keep("U", s.u_2, nx + 1, ny, nz);
  keep("V", s.v_2, nx, ny + 1, nz);
  keep("THM", s.t_2, nx, ny, nz);
  keep("QVAPOR", s.q_2[std::size_t(s.P_QV)], nx, ny, nz);
  keep("PH", s.ph_2, nx, ny, nz + 1);
#ifdef CPPWRF_HAVE_NETCDF
  // a nest's history writer may exist already (the initial feedback builds it before start()): hand them over now
  if (wrfout_) {
    wrfout_->plz_start_state(std::move(plz_start_state_));
    plz_start_state_.clear();
  }
#endif
}

void DomainRunner::after_solve(long n) {
  sample_time_series(n);
#ifdef CPPWRF_HAVE_NETCDF
  if (write_wrfout_ && wrfout_ && level_diags()) wrfout_->plz_after_solve(n, start_step);  // diagnostics_driver
#endif
#ifdef CPPWRF_HAVE_NETCDF
  if (write_wrfout_ && wrfout_ && (hist_due(n) || n == m_.nsteps || rst_due(n) || restart_files_due(n) || aux_due(n)))
    wrfout_->after_solve(n);
  else if (wrfout_ && wrfout_->move_build()) wrfout_->move_track(n);  // moving nests: every step's th_phy_m_t0
#else
  (void)n;
#endif
}

// use_adaptive_time_step, at the start of step n: med_latbound_in, adapt_timestep (Model::adapt_step), then what
// ESMF_ClockAdvance will do after the step: the end time, the history and restart alarms, the stop time
void DomainRunner::adapt_before_step(long n) {
  m_.adapt_step(n);
  const wrf_time::Interval t = m_.step_end;
  t_end_.resize(std::size_t(n - start_step) + 1);
  rst_ring_.resize(t_end_.size(), 0);
  const std::size_t i = std::size_t(n - start_step);
  t_end_[i] = t;
  // ESMF_ClockAdvance: a one-shot RingTime (a resumed run) rings when RingTime <= t < RingTime + this step and sets
  // PrevRingTime = t; else the interval, PrevRingTime + interval <= t, adds the interval to PrevRingTime
  const wrf_time::Interval step = t - (i > 0 ? t_end_[i - 1] : wrf_time::Interval{});
  advance_alarms(n);
  rst_ring_[i] = 0;
  if (rst_ring_set_ && rst_ring_t_ <= t && t < rst_ring_t_ + step) {  // also with restart.interval = 0 (below)
    rst_ring_[i] = 1;
    rst_prev_t_ = t;
    rst_ring_set_ = false;
  } else if (rst_iv_s_ > 0 && rst_prev_t_ + rst_iv_t_ <= t) {
    rst_ring_[i] = 1;
    rst_prev_t_ = rst_prev_t_ + rst_iv_t_;
  }
  // the time loop ends when the clock reaches the stop time (ESMF_ClockIsStopTime: current >= stop)
  if (m_.sim_offset + t >= wrf_time::make(std::llround(m_.run_time))) m_.nsteps = n;
}

void DomainRunner::before_step(long n) {
#ifdef CPPWRF_HAVE_NETCDF
  wrf_io::output_queue::check();  // an error of the output writer stops the run at the next step, with its message
#endif
  const double dt_before = m_.g.dt;
#ifdef CPPWRF_HAVE_NETCDF
  if (m_.adapt && pending_ >= 0 && wrfout_) wrfout_->keep_adapt_state();  // for the deferred frame below
#endif
  if (m_.adapt) adapt_before_step(n);
  else advance_alarms(n);
#ifdef CPPWRF_HAVE_NETCDF
  if (write_wrfout_ && wrfout_ && (hist_due(n) || n == m_.nsteps || rst_due(n) || restart_files_due(n) || aux_due(n)))
    wrfout_->before_step(n);
#endif
  if (pending_ >= 0) {  // deferred frame of the previous step (set_defer_output)
    const long p = pending_;
    pending_ = -1;
    if (p % diag_iv_ == 0) do_diag(p);
    if (p % out_iv_ == 0 || hist_due(p) || aux_due(p)) {
      // med_before_solve_io comes before solve_em's adapt_timestep: a file opened now has the step before's DT
#ifdef CPPWRF_HAVE_NETCDF
      if (wrfout_) wrfout_->set_file_dt(dt_before);
#endif
      do_snap(p);
#ifdef CPPWRF_HAVE_NETCDF
      if (wrfout_) wrfout_->set_file_dt(0);
#endif
    }
#ifdef CPPWRF_HAVE_NETCDF
    if (wrfout_) wrfout_->release_adapt_state();
#endif
  }
  step_start_ = std::chrono::steady_clock::now();
  // solve_em: restart_flag = Is_alarm_tstep(restart alarm) (PrevRingTime + interval <= CurrTime + dt), i.e. the
  // alarm rings at the end of step n
  if (m_.suite) m_.suite->restart_flag = rst_due(n);
  // solve_em: diag_flag = Is_alarm_tstep(history alarm): the microphysics computes REFL_10CM in this step
  // (nwp_diagnostics = 1: diag_flag every step, ke_diag the whole column only at history steps)
  if (m_.rk && m_.rk->physics()) {
    m_.rk->physics()->diagflag = hist_due(n) || (m_.suite && m_.suite->options().nwp_diagnostics == 1);
    m_.rk->physics()->diag_full = hist_due(n);
  }
  if (m_.before_step) m_.before_step(n);
#ifdef CPPWRF_HAVE_NETCDF
  // sst_update: med_before_solve_io reads auxinput4 after the history output when its alarm rings
  if (m_.suite && m_.suite->options().sst_update == 1 && aux4_read_step_ != n - 1 && aux4_due(n - 1))
    read_aux4(n - 1);
  // grid_sfdda: med_before_solve_io reads auxinput9 (wrfsfdda_d0N) when its alarm rings (the streams in order)
  if (aux9_on() && aux9_read_step_ != n - 1 && aux9_due(n - 1)) read_aux9(n - 1);
  // grid_fdda: med_before_solve_io reads auxinput10 (wrffdda_d0N) when its alarm rings
  if (aux10_on() && aux10_read_step_ != n - 1 && aux10_due(n - 1)) read_aux10(n - 1);
#endif
  // obs_nudge_opt = 1: fddaobs_init at the run's first step (ktaur: a resumed run's itimestep, the run's start date of
  // namelist start_*), then med_before_solve_io's wrf_fddaobs_in every step
  if (m_.suite && m_.suite->obs_) {
    phys::driver::ObsNudging& ob = *m_.suite->obs_;
    if (!ob.initialised) {
      if (tile::count() > 1)
        throw std::runtime_error("obs nudging: decomposed runs (tiles, MPI) are not supported (one patch only)");
      const long it = m_.suite->itimestep;
      ob.start(it > 0, it, wrf_io::add_seconds(start_date_, std::lround(double(it) * m_.g.clock_dt())));
    }
    m_.suite->obs_before_step();
  }
}

#ifdef CPPWRF_HAVE_NETCDF
// AUXINPUT4_ALARM: created at the start with auxinput4_interval (minutes), ringing at the start; a run resumed from
// a WRF restart file rings first as the file says (load_restart_file)
bool DomainRunner::aux4_due(long s) const {
  if (s == start_step && start_step > 0 && aux4_ring_at_start_ >= 0) return aux4_ring_at_start_ == 1;
  const double t = double(s) * m_.g.clock_dt(), iv = cfg_.get_double("phys.auxinput4_interval", 0.0) * 60.0;
  return iv > 0 && t >= aux4_first_s_ - 1e-6 &&
         std::fabs((t - aux4_first_s_) - iv * std::round((t - aux4_first_s_) / iv)) < 1e-6;
}

bool DomainRunner::aux10_on() const { return m_.suite && m_.suite->options().fdda.grid_fdda >= 1; }

bool DomainRunner::aux10_due(long s) const {
  if (s == start_step && start_step > 0 && aux10_ring_at_start_ >= 0) return aux10_ring_at_start_ == 1;
  const double t = double(s) * m_.g.clock_dt(), iv = double(m_.suite->options().fdda.interval_m) * 60.0;
  if (aux10_stop_s_ >= 0 && t > aux10_stop_s_ + 1e-6) return false;  // ESMF_ClockAdvance: CurrTime > StopTime
  return iv > 0 && t >= aux10_first_s_ - 1e-6 &&
         std::fabs((t - aux10_first_s_) - iv * std::round((t - aux10_first_s_) / iv)) < 1e-6;
}

void DomainRunner::read_aux10(long s) {
  read_wrffdda(cfg_.get_string("real.dir") + "/" + cfg_.get_string("real.wrffdda", "wrffdda_" + domain_tag_),
               wrf_io::add_seconds(start_date_, std::lround(double(s) * m_.g.clock_dt())), *m_.suite);
  aux10_read_step_ = s;
}

bool DomainRunner::aux9_on() const { return m_.suite && m_.suite->options().fdda.grid_sfdda >= 1; }

bool DomainRunner::aux9_due(long s) const {
  if (s == start_step && start_step > 0 && aux9_ring_at_start_ >= 0) return aux9_ring_at_start_ == 1;
  const double t = double(s) * m_.g.clock_dt(), iv = double(m_.suite->options().fdda.sinterval_m) * 60.0;
  if (aux9_stop_s_ >= 0 && t > aux9_stop_s_ + 1e-6) return false;  // ESMF_ClockAdvance: CurrTime > StopTime
  return iv > 0 && t >= aux9_first_s_ - 1e-6 &&
         std::fabs((t - aux9_first_s_) - iv * std::round((t - aux9_first_s_) / iv)) < 1e-6;
}

void DomainRunner::read_aux9(long s) {
  read_wrfsfdda(cfg_.get_string("real.dir") + "/" + cfg_.get_string("real.wrfsfdda", "wrfsfdda_" + domain_tag_),
                wrf_io::add_seconds(start_date_, std::lround(double(s) * m_.g.clock_dt())), *m_.suite);
  aux9_read_step_ = s;
}

void DomainRunner::read_aux4(long s) {
  std::string lw = cfg_.get_string("real.wrfinput", "wrfinput_d01");
  if (lw.rfind("wrfinput", 0) == 0) lw.replace(0, 8, "wrflowinp");
  read_wrflowinp(cfg_.get_string("real.dir") + "/" + cfg_.get_string("real.wrflowinp", lw),
                 wrf_io::add_seconds(start_date_, std::lround(double(s) * m_.g.clock_dt())), *m_.suite);
  aux4_read_step_ = s;
}
#endif

bool DomainRunner::reads_state(long n) const {
  if (m_.adapt || n == m_.nsteps || (nonfinite_every_step_ && !nonfinite_seen_)) return true;
  if (n % diag_iv_ == 0 || n % out_iv_ == 0 || hist_due(n) || aux_due(n)) return true;
#ifdef CPPWRF_HAVE_NETCDF
  if (rst_due(n) || restart_files_due(n)) return true;
#endif
  return false;
}

bool DomainRunner::restart_files_due(long n) const { return rst_parent_due_ ? rst_parent_due_(n) : rst_due(n); }

void DomainRunner::write_restart_by_parent(bool wrfrst) {
#ifdef CPPWRF_HAVE_NETCDF
  const long n = last_step_;
  if (n < 0 || (rst_end_ > 0 && n > rst_end_)) return;
  // domain 1's last step without a ring: CPPWRF's own restart file only (restart.interval > 0), as after_step writes
  if (!wrfrst && !(rst_iv_s_ > 0 && n == m_.nsteps)) return;
  do_restart(n, rst_last_ring_, wrfrst);
#else
  (void)wrfrst;
#endif
}

bool DomainRunner::after_step(long n) {
  step_time += std::chrono::duration<double>(std::chrono::steady_clock::now() - step_start_).count();
  if (m_.adapt) m_.advance_clock();
  sample_time_series(n);
#ifdef CPPWRF_HAVE_NETCDF
  if (write_wrfout_ && wrfout_ && domain_tag_ == "d01")
    wrfout_->boundary_after_step(n - run_start_step_, m_.adapt ? m_.sim_offset : elapsed(run_start_step_),
                                elapsed(n - 1), elapsed(n));
  // diagnostics_driver's pld / zld at the end of the solve (a nest run: after_solve, before the nests' feedback)
  if (write_wrfout_ && wrfout_ && level_diags()) wrfout_->plz_after_solve(n, start_step);
#endif
  if (wrf_timing_) {  // integrate: "main: time <current time> on domain <I3>" after the solve
    char what[96];
    std::snprintf(what, sizeof what, "main: time %s on domain %3d",
                  wrf_io::add_seconds(start_date_, std::lround(time_s(n))).c_str(), std::stoi(domain_tag_.substr(1)));
    wrf_timing_line(what, wrf_tick_);
    wrf_tick_ = std::chrono::steady_clock::now();
  }
  bool last = (n == m_.nsteps);
  if (nonfinite_every_step_ && !nonfinite_seen_) {  // run.check_nonfinite_every_step: the diagnostics' reductions
    const dyn::DiagRow r = dg_->compute(*m_.st, *m_.base);
    if (!r.finite()) {
      nonfinite_seen_ = true;  // reported once when the run goes on (run.stop_on_nonfinite = false)
      if (nonfinite(n, r)) return false;
    }
  }
  if (defer_output_ && !last && (n % diag_iv_ == 0 || n % out_iv_ == 0 || hist_due(n) || aux_due(n))) {
    pending_ = n;
  } else if (n % diag_iv_ == 0 || last) {
    if (!do_diag(n)) return false;
  }
  if ((n % out_iv_ == 0 || hist_due(n) || aux_due(n) || last) && pending_ != n) {
    do_snap(n);
  }
#ifdef CPPWRF_HAVE_NETCDF
  const bool ring = rst_due(n);
  if (ring && !m_.adapt) {  // ESMF_ClockAdvance: the one-shot RingTime sets PrevRingTime to this time, else += interval
    if (rst_one_shot(n)) {
      rst_prev_ = double(n) * m_.g.clock_dt();
      rst_ring_time_ = -1.0;
    } else {
      rst_prev_ += rst_iv_s_;
    }
  }
  // d01: med_before_solve_io of the next step reads auxinput4 before med_restart_out writes the restart files of
  // this time (a nest reads in its own med_before_solve_io, after the parent's med_restart_out)
  if (ring && !last && domain_tag_ == "d01" && m_.suite && m_.suite->options().sst_update == 1 && aux4_due(n))
    read_aux4(n);
  if (ring && !last && domain_tag_ == "d01" && aux9_on() && aux9_due(n)) read_aux9(n);
  if (ring && !last && domain_tag_ == "d01" && aux10_on() && aux10_due(n)) read_aux10(n);
  last_step_ = n;
  rst_last_ring_ = ring;
  // a nest's files: write_restart_by_parent, when domain 1 writes its own
  if (!rst_parent_due_ && (ring || (rst_iv_s_ > 0 && last)) && (rst_end_ <= 0 || n <= rst_end_)) {
    do_restart(n, ring, ring);
    rst_written_step_ = n;
    rst_written_ring_ = ring;
  }
#endif
  return true;
}

void DomainRunner::finish() {
  if (ts_) ts_->flush();  // write_ts at the end
#ifdef CPPWRF_HAVE_NETCDF
  wrf_io::output_queue::drain();  // the queued records written (an error of the writer: its message)
#endif
  if (!tile::writer()) return;
  if (m_.nsteps > start_step) {
    double cells = double(m_.g.nx) * m_.g.ny * m_.g.nz;
    long taken = m_.nsteps - start_step;
    std::printf("cppwrf: done, %ld steps, stepping %.3f s, %.2f ns/cell/step\n", taken, step_time,
                step_time / (cells * taken) * 1e9);
    device_memory_report("at the end");
  } else {
    std::printf("cppwrf: initialised, no time stepping (run.run_time = 0)\n");
  }
}

// The first non-finite value of the prognostic state (fields in this order, then k, j, i), for the error message
std::string DomainRunner::first_nonfinite() const {
  const dyn::State& st = *m_.st;
  std::vector<real> h;
  auto scan = [&](const std::string& name, const auto& f) -> std::string {
    Layout L;
    tile::download(f, h, L);  // a decomposed run: the whole field on the writer
    if (!tile::writer()) return "";
    for (int k = 0; k < std::max(L.nz, 1); ++k)
      for (int j = 0; j < L.ny; ++j)
        for (int i = 0; i < L.nx; ++i)
          if (!std::isfinite(double(h[L.index(i, j, k)]))) {
            char b[160];
            std::snprintf(b, sizeof b, "%s at (i, j, k) = (%d, %d, %d) from 1: %g", name.c_str(), i + 1, j + 1, k + 1,
                          double(h[L.index(i, j, k)]));
            return b;
          }
    return "";
  };
  // every field is gathered (a collective of a decomposed run); the first message is kept
  std::string w;
  auto keep = [&](std::string m) {
    if (w.empty()) w = std::move(m);
  };
  const std::pair<const char*, const Field3*> f3[] = {
      {"u", &st.u_2}, {"v", &st.v_2}, {"w", &st.w_2}, {"t (theta perturbation)", &st.t_2},
      {"ph (geopotential perturbation)", &st.ph_2}, {"p (pressure perturbation)", &st.p}, {"al", &st.al}};
  for (const auto& [name, f] : f3) keep(scan(name, *f));
  keep(scan("mu (dry air mass perturbation)", st.mu_2));
  for (int n = 0; n < st.n_scalars(); ++n) keep(scan(st.q_names[n], st.q_2[n]));
  if (!w.empty()) return w;
  return "none in the prognostic fields";
}

bool DomainRunner::nonfinite(long n, const dyn::DiagRow& r) {
  const std::string first = first_nonfinite();
  if (tile::writer())
    std::fprintf(stderr, "ERROR: non-finite values at step %ld (t=%g s): max|u|=%g max|w|=%g th'=[%g,%g]; first: %s\n", n,
                 time_s(n), r.max_abs_u, r.max_abs_w, r.min_th_pert, r.max_th_pert, first.c_str());
  // run.stop_on_nonfinite = false: go on as WRF does (its output then has the same NaN / Inf to compare)
  return stop_on_nonfinite_;
}

bool DomainRunner::do_diag(long n) {
  dyn::DiagRow r = dg_->compute(*m_.st, *m_.base);
  double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count();
  if (!r.finite() && nonfinite(n, r)) return false;
  if (diag_)
    diag_->row({double(n), time_s(n), r.max_abs_u, r.max_abs_v, r.max_abs_w, r.min_th_pert, r.max_th_pert,
              r.dry_mass, r.theta_mass, r.total_energy, wall});
  return true;
}

void DomainRunner::last_solve_io(long n) {
#ifdef CPPWRF_HAVE_NETCDF
  if (!defer_output_ || n == m_.nsteps || !wrfout_) return;
  wrfout_->set_exact_time(elapsed(n));  // the frame before was the last to set it: Times would repeat, and lose a record
  write_due_streams(n);
#else
  (void)n;
#endif
}

void DomainRunner::init_streams() {
  const Grid& g = m_.g;
  streams_.clear();
  // whole seconds from a namelist; a CPPWRF configuration's out_interval counts time steps, of any length
  HistStream h0;
  h0.write = write_wrfout_;
  if (m_.adapt) {
    h0.iv_s = cfg_.get_int("time.history_interval_s", 0);
  } else {
    // an interval past WRF's forever one (1.7e9 s) is one like any other: its first ringer is on; past an integer's
    // seconds: never
    const wrf_time::Interval never = wrf_time::make(wrf_time::kForever);
    h0.step_iv = double(out_iv_) * g.clock_dt() < 2147483648.0 ? m_.dt_clock * int(out_iv_) : never;
    h0.iv_s = std::max<std::int64_t>(1, std::llround(wrf_time::real_time<double>(h0.step_iv)));
  }
  streams_.push_back(h0);
  {  // AUXHIST3_ALARM: phys.auxhist3_interval (minutes); output.auxhist3: io_form_auxhist3 = 2
    const long a3 = cfg_.get_int("phys.auxhist3_interval", 0);
    const double st = double(a3) * 60.0 / g.clock_dt();
    if (a3 < 0 || (a3 > 0 && st != std::floor(st)))
      throw std::runtime_error("phys.auxhist3_interval must be >= 0 and a multiple of time.dt (minutes)");
    HistStream h;
    h.stream = 3;
    h.write = cfg_.get_bool("output.auxhist3", false);
    h.iv_s = std::int64_t(a3) * 60;
    if (h.write && (!write_wrfout_ || a3 <= 0))
      throw std::runtime_error("output.auxhist3 (io_form_auxhist3 = 2) needs output.format = wrfout or both and "
                               "phys.auxhist3_interval > 0");
    if (a3 > 0 && m_.adapt)
      throw std::runtime_error("phys.auxhist3_interval with time.adaptive is not supported (the CLWRF statistics of an "
                               "adaptive clock are not ported)");
    if (a3 > 0) streams_.push_back(h);
  }
  const bool nested = domain_tag_ != "d01" || cfg_.get_int("domains.max_dom", 1) > 1;
  const bool moving = nested && (cfg_.get_int("domains.num_moves", 0) != 0 || cfg_.get_bool("domains.vortex_following", false));
  // output.auxhistN (io_form_auxhistN = 2) every output.auxhistN_interval minutes from the start: the streams of
  // z_lev_diags (22) and p_lev_diags (23)
  struct AuxKey {
    int stream;
    const char *on, *interval;
  };
  for (const AuxKey& ak : {AuxKey{22, "output.auxhist22", "output.auxhist22_interval"},
                           AuxKey{23, "output.auxhist23", "output.auxhist23_interval"}}) {
    const std::string k = ak.on;
    if (!cfg_.get_bool(ak.on, false)) continue;
    const long mins = cfg_.get_int(ak.interval, 0);
    const double st = double(mins) * 60.0 / g.clock_dt();
    if (mins <= 0 || st != std::floor(st))
      throw std::runtime_error(k + "_interval must be > 0 and a multiple of time.dt (minutes)");
    if (!write_wrfout_) throw std::runtime_error(k + " needs output.format = wrfout or both");
    if (m_.adapt) throw std::runtime_error(k + " with time.adaptive is not supported");
    if (moving) throw std::runtime_error(k + " with moving nests is not supported");
    // a parent's start_domain after the nest's initial feedback runs start_em's pld / zld again (t_2 of the fed-back
    // state): its values reach a frame only when the stream writes the first step (an interval of one time step)
    if (nested && std::lround(st) == 1)
      throw std::runtime_error(k + "_interval of one time step in a nested run is not supported");
    // a decomposed run: the workers' collective calls diverge in the stream's computation (not ported)
    if (tile::tiled() || tile::count() > 1) throw std::runtime_error(k + " with run.tiles or run.ranks is not supported");
    if (!m_.suite) throw std::runtime_error(k + " needs the column physics (phy_prep's p_hyd, p_hyd_w)");
    HistStream h;
    h.stream = ak.stream;
    h.write = h.level_diag = true;
    h.iv_s = std::int64_t(mins) * 60;
    streams_.push_back(h);
  }
  // output.stream_alarms: "N:interval:begin:end:write,...": the history (0) or auxhistN as WRF's alarms have them, in
  // whole seconds (interval 0: none, end -1: none; write 1: io_form 2, 0: the alarm only)
  const std::string spec = cfg_.get_string("output.stream_alarms", "none");
  // output.alarm_only_streams: the same list for streams 1-24 without files (write 0), which leave only their alarm's
  // attributes in the restart files, for auxiliary input N as 25 + N (io_form_auxinputN 0: a ring reads nothing) and for
  // inputout_interval as 52 (write_input off: a ring writes nothing)
  const std::string only = cfg_.get_string("output.alarm_only_streams", "none");
  // native output of a namelist without a history interval: the snapshots have a schedule of their own, WRF's history
  // alarm (the microphysics' diag_flag) never rings
  if (cfg_.get_bool("output.no_history_alarm", false)) {
    if (write_wrfout_ || m_.adapt) throw std::runtime_error("output.no_history_alarm is native output's, without time.adaptive");
    streams_[0].step_iv = wrf_time::Interval{};
    streams_[0].iv_s = 0;
  }
  // the history interval in seconds where it is not a multiple of the time step (or shorter): WRF's alarm rings at the
  // first step at or past each multiple of it. The native snapshots have its times too
  if (const long long iv = cfg_.get_int("output.history_alarm_s", 0); iv != 0) {
    if (iv < 0 || iv > 2147483647LL || m_.adapt || spec.compare(0, 2, "0:") == 0 || (moving && write_wrfout_))
      throw std::runtime_error("output.history_alarm_s: seconds in a 4-byte integer, without time.adaptive, the history (0) in "
                               "output.stream_alarms, or moving nests with WRF-format output");
    streams_[0].step_iv = wrf_time::Interval{};
    streams_[0].iv_s = iv;
    streams_[0].general = true;
  }
  if (spec == "none" && only == "none") return;
  if (!write_wrfout_)
    throw std::runtime_error("output.stream_alarms / alarm_only_streams need output.format = wrfout or both");
  if (moving && spec != "none") throw std::runtime_error("output.stream_alarms with moving nests is not supported");
  if (only != "none") {
    std::istringstream items(only);
    for (std::string item; std::getline(items, item, ',');)
      if (item.size() < 2 || item.compare(item.size() - 2, 2, ":0") != 0 || item.compare(0, 2, "0:") == 0)
        throw std::runtime_error("output.alarm_only_streams: '" + item + "' is not a stream 1-24, 26-49 or 52 without files");
  }
  std::istringstream in(spec == "none" ? only : only == "none" ? spec : spec + "," + only);
  std::vector<int> given;
  for (std::string item; std::getline(in, item, ',');) {
    HistStream h;
    long long iv = 0, b = 0, e = 0;
    int wr = 0;
    char tail = 0;
    if (std::sscanf(item.c_str(), " %d:%lld:%lld:%lld:%d %c", &h.stream, &iv, &b, &e, &wr, &tail) != 5 || h.stream < 0 ||
        (h.stream > 24 && h.stream != kInputout && (h.stream < 26 || h.stream > 49 || input_stream_on(h.stream - 25))) ||
        (h.stream > 24 && wr != 0) || iv < 0 || iv > 2147483647LL || b > 2147483647LL || e > 2147483647LL || b < 0 || e < -1 || (wr != 0 && wr != 1) ||
        std::find(given.begin(), given.end(), h.stream) != given.end())
      throw std::runtime_error("output.stream_alarms: '" + item + "' is not <stream 0-24 (26-49: auxiliary input 1-24, 52: "
                               "inputout_interval)>:<interval>:<begin>:<end or -1>:<0 or 1> (whole seconds, each stream once)");
    given.push_back(h.stream);
    h.iv_s = iv;
    h.begin_s = b;
    h.end_s = e;
    h.write = wr == 1;
    h.general = true;
    const std::string stream = h.stream == 0 ? "history" : "auxhist" + std::to_string(h.stream);
    // no WRF run of these has such a stream: the first frame after the filter, the collective reads of a decomposition
    if (h.write && cfg_.get_int("dfi.opt", 0) != 0 && cfg_.get_string("run.restart_file", "").empty())
      throw std::runtime_error("output.stream_alarms: " + stream + " with files in a run started "
                               "by the digital filter is not supported (needs a WRF run with dfi_opt and this stream)");
    if (h.write && (tile::tiled() || tile::count() > 1))
      throw std::runtime_error("output.stream_alarms: " + stream + " with files with run.tiles or "
                               "run.ranks is not supported (needs a decomposed run compared with WRF's stream files)");
    if (h.stream == 0) {
      if (!h.write) throw std::runtime_error("output.stream_alarms: the history (0) without files is not supported");
      if (m_.adapt && iv != cfg_.get_int("time.history_interval_s", 0))
        throw std::runtime_error("output.stream_alarms: the history's interval differs from time.history_interval_s");
      streams_[0] = h;
      continue;
    }
    for (const HistStream& o : streams_)
      if (o.stream == h.stream)
        throw std::runtime_error("output.stream_alarms: auxhist" + std::to_string(h.stream) + " is the stream of "
                                 "output_diagnostics, z_lev_diags or p_lev_diags in this run");
    streams_.push_back(h);
  }
  std::sort(streams_.begin(), streams_.end(), [](const HistStream& a, const HistStream& b) { return a.stream < b.stream; });
}

void DomainRunner::init_alarms(const std::string& restart_file) {
  using wrf_time::Alarm;
  bool wrf_file = false, match = false;
#ifdef CPPWRF_HAVE_NETCDF
  wrf_file = !restart_file.empty() && is_wrfrst(restart_file);
  match = wrf_file && wrf_alarms_match(restart_file);
#endif
  const bool native = !restart_file.empty() && !wrf_file;
  const bool override_timers = wrf_file && cfg_.get_bool("restart.override_restart_timers", false);
  const wrf_time::Interval now = elapsed(start_step);
  // the auxiliary streams' alarms this run's namelist does not set: WRF has one for every stream and gives it the restart
  // file's time left all the same (share/input_wrf.F:287-337), so the next restart file has it again
  // (26-49: auxiliary input n - 25, 52: inputout_interval's, restored whatever override_restart_timers says)
  for (int n = 1; n <= kInputout; ++n) {
    if (n == 25 || (n > 49 && n != kInputout) || (n > 25 && n < 50 && input_stream_on(n - 25))) continue;
    if (std::any_of(streams_.begin(), streams_.end(), [&](const HistStream& h) { return h.stream == n; })) continue;
    bool saved = false;
#ifdef CPPWRF_HAVE_NETCDF
    if (match && (n > 25 || !override_timers)) {
      const auto [ring, secs] = wrf_alarm(restart_file, n + 1);
      // Only the untouched, non-ringing padding alarm is equivalent to leaving the stream out.
      saved = ring == 1 || (secs >= 0 && secs != wrf_time::kForever);
      if (saved && n < 25 && wrfout_ && wrfout_->aux_io_form(n) != 0)
        throw std::runtime_error(restart_file + ": holds an alarm of auxhist" + std::to_string(n) + ", which has an "
                                 "io_form and no interval in this run: WRF writes its files, unverified (namelist.input: "
                                 "&cppwrf allow_unverified = .true. /, or io_form_auxhist" + std::to_string(n) + " = 0)");
    }
#endif
    if (native) {  // CPPWRF's own file of a run that had such an alarm
      const std::string k = "HA" + std::to_string(n) + "_CFG_";
      const auto is = [&](const char* name, double v) {
        const auto it = native_alarms_.find(k + name);
        return it != native_alarms_.end() && it->second == v;
      };
      saved = is("IV", 0.0) && is("BEGIN", 0.0) && is("END", -1.0);
    }
    if (!saved) continue;
    HistStream h;
    h.stream = n;
    h.iv_s = 0;
    h.begin_s = 0;
    h.end_s = -1;
    h.write = false;
    h.general = true;
    streams_.push_back(h);
  }
  std::sort(streams_.begin(), streams_.end(), [](const HistStream& a, const HistStream& b) { return a.stream < b.stream; });
  for (HistStream& h : streams_) {
    auto create = [&](const wrf_time::Interval& start) {  // set_timekeeping
      Alarm x = Alarm::create(start, h.iv_s, h.begin_s, h.end_s);
      if (h.step_iv.S != 0 || h.step_iv.Sn != 0) x.interval = h.step_iv;
      if (h.stream == kInputout) x.ringing = false;  // set_timekeeping turns no ringer on for INPUTOUT_ALARM
      return x;
    };
    Alarm a = create(now);
    if (h.level_diag && start_step % std::max(1L, std::lround(double(h.iv_s) / m_.g.clock_dt())) != 0)
      // resumed at a time of the stream's frames and of the diagnostics' computations (curr_secs2 counts from the
      // restart time)
      throw std::runtime_error("output.auxhist" + std::to_string(h.stream) + " (z_lev_diags, p_lev_diags) resumed at "
                               "step " + std::to_string(start_step) + ", not a multiple of its interval, is not supported");
#ifdef CPPWRF_HAVE_NETCDF
    const std::string nn = std::to_string(h.stream + 1), id = nn.size() < 2 ? "0" + nn : nn;
    if (match && h.stream > 25) {
      const auto [ring, secs] = wrf_alarm(restart_file, h.stream + 1);
      a.restore_input(now, secs, ring == 1);
    } else if (match && !override_timers) {
      const auto [ring, secs] = wrf_alarm(restart_file, h.stream + 1);
      const double iv = double(h.iv_s);
      if (h.level_diag && secs >= 0 && std::abs(double(secs) - iv) > 1e-6)
        throw std::runtime_error(restart_file + ": WRF_ALARM_SECS_TIL_NEXT_RING_" + id + " = " + std::to_string(secs) +
                                 " s differs from output.auxhist" + std::to_string(h.stream) + "_interval: not supported");
      // stream 3's first ring and later interval (the CLWRF statistics count time steps): multiples of the time step.
      // The history's are any seconds: 0 (written past a window's end, or by a longer interval) rings at every step
      const double st = double(secs) / m_.g.clock_dt();
      if (!h.general && h.stream != 0 && secs >= 0 && secs < wrf_time::kForever &&
          (secs == 0 || (!m_.adapt && std::abs(st - std::round(st)) > 1e-9 * st)))
        throw std::runtime_error(restart_file + ": WRF_ALARM_SECS_TIL_NEXT_RING_" + id + " = " + std::to_string(secs) +
                                 " s (the stream's interval after the restart) is not a multiple of the time step");
      a.restore_output(now, secs, ring == 1);
    }
#endif
    bool past = false;  // CPPWRF's own file: the alarm goes on from the start of the run that wrote it
    if (native) {
      const std::string k = "HA" + std::to_string(h.stream) + "_";
      auto num = [&](const std::string& name) {
        const auto it = native_alarms_.find(k + name);
        return it == native_alarms_.end() ? -99.0 : it->second;
      };
      auto get = [&](const std::string& name) {
        wrf_time::Interval t;
        t.S = std::llround(num(name + "_S"));
        t.Sn = std::llround(num(name + "_SN"));
        t.Sd = std::llround(num(name + "_SD"));
        return t;
      };
      if (num("CFG_IV") == cfg_iv(h) && num("CFG_BEGIN") == double(h.begin_s) && num("CFG_END") == double(h.end_s)) {
        a.interval = get("IV");
        a.prev = get("PREV");
        a.ring_time_set = num("RING_SET") == 1.0;
        a.ring_time = get("RING");
        a.stop_set = num("STOP_SET") == 1.0;
        a.stop = get("STOP");
      } else if (h.stream == 3 && m_.suite && m_.suite->options().output_diagnostics == 1) {
        // CLWRF's sums (or the means and deviations of an interval just finished) belong to the file's interval: a run
        // with another one would add to them (clwrf_output_calc's reinit / finish steps follow the new interval)
        throw std::runtime_error(restart_file + ": phys.auxhist3_interval differs from that of the run that wrote the "
                                 "file, with output_diagnostics = 1 (the CLWRF statistics of its interval): keep the "
                                 "interval or resume from the run's wrfrst file");
      } else {
        past = true;
      }
    }
    if (past) {
      a = create(elapsed(run_start_step_));
      for (long n = run_start_step_ + 1; n <= start_step; ++n) a.advance(elapsed(n), m_.dt_clock);
    }
    // the run that wrote the file wrote the frames of that time; input 11's ringer stays as it was
    if (native) a.ringing = h.stream == kAuxinput11 && native_alarms_.count("HA36_RINGER") && native_alarms_.at("HA36_RINGER") == 1.0;
    h.alarm = wrf_time::AlarmSchedule(a);
  }
}

void DomainRunner::advance_alarms(long n) {
  const wrf_time::Interval now = elapsed(n), dt = m_.adapt ? now - elapsed(n - 1) : m_.dt_clock;
  for (HistStream& h : streams_) h.alarm.advance(n, now, dt);
}

// an auxiliary input stream this run reads by its own reader (its alarm: WrfHistory's restart attributes)
bool DomainRunner::input_stream_on(int n) const {
  if (!m_.suite) return false;
  return (n == 4 && m_.suite->options().sst_update == 1) || (n == 9 && aux9_on()) || (n == 10 && aux10_on());
}

void DomainRunner::write_stream(const HistStream& h, long n) {
#ifdef CPPWRF_HAVE_NETCDF
  if (!wrfout_ || !h.write) return;
  const auto t = std::chrono::steady_clock::now();
  if (h.stream == 0) wrfout_->write(n, time_s(n));
  else wrfout_->write_auxhist(h.stream, n, time_s(n), h.general);
  if (wrf_timing_) wrf_timing_line(writing(wrfout_->last_path(), domain_tag_), t);
#else
  (void)h;
  (void)n;
#endif
}

void DomainRunner::write_due_streams(long n) {
  for (const HistStream& h : streams_)
    if (due(h, n)) write_stream(h, n);
}

// med_before_solve_io at the run's first step (share/mediation_integrate.F:91-170). A cold start writes the streams
// whose ringer is on. A run resumed from a WRF restart file writes the history only with write_hist_at_0h_rst, which,
// when the history alarm is not ringing, also writes every auxiliary stream; then the streams the file left ringing
// (once more after such a write), but not auxhist5 and auxhist6
void DomainRunner::write_start_streams(bool restarted, bool at_0h_rst) {
#ifdef CPPWRF_HAVE_NETCDF
  if (wrfout_) wrfout_->set_exact_time(elapsed(start_step));
#endif
  if (restarted && at_0h_rst) {
    write_stream(streams_[0], start_step);
    if (!streams_[0].alarm.ringing_at_start())
      for (const HistStream& h : streams_)
        if (h.stream != 0) write_stream(h, start_step);
  }
  for (const HistStream& h : streams_) {
    if (!h.alarm.ringing_at_start()) continue;
    if (restarted && (h.stream == 0 || h.stream == 5 || h.stream == 6)) continue;
    write_stream(h, start_step);
  }
}

void DomainRunner::write_resumed_start() {
  if (!resumed_start_) return;
  resumed_start_ = false;
  write_start_streams(true, cfg_.get_bool("restart.write_hist_at_0h_rst", false));
}

void DomainRunner::do_snap(long n) {
  const Grid& g = m_.g;
  dyn::State& st = *m_.st;
  dyn::BaseState& base = *m_.base;

  // a history on WRF's alarm (output.history_alarm_s, stream_alarms) gives the native snapshots its times too; the last step besides
  const bool snap_due = streams_[0].general ? n == 0 || (n > start_step && hist_due(n)) : n % out_iv_ == 0;
  if (write_native_ && (snap_due || n == m_.nsteps)) {
    auto vars = dyn::snapshot_vars(st, base, g, store_, extra_2d_, extra_3d_);
    if (snap_) snap_->write(n, time_s(n), vars);
  }

#ifdef CPPWRF_HAVE_NETCDF
  // WRF writes history only when the history alarm rings (med_last_solve_io): no extra frame at the last
  // step of a run that is not a multiple of history_interval (the native snapshot above keeps it)
  if (wrfout_) wrfout_->set_exact_time(elapsed(n));  // XTIME and Times of the clock
  if (n == start_step) write_start_streams(false, false);
  else write_due_streams(n);
#endif
}

#ifdef CPPWRF_HAVE_NETCDF
// RESTART_ALARM (set_timekeeping.F:412, an interval only): ESMF_ClockAdvance rings when PrevRingTime + interval
// <= the current time and then adds the interval to PrevRingTime once (ESMF_Clock.F90:1020-1029), so an
// interval that is not a multiple of dt rings at the first step past each multiple of it
bool DomainRunner::rst_due(long n) const {
  if (m_.adapt) return n > start_step && n - start_step < long(rst_ring_.size()) && rst_ring_[std::size_t(n - start_step)];
  // restart.interval = 0: WRF's alarm has the forever interval, and a resumed run still rings once at the RingTime of
  // the restart file (input_wrf sets it whatever the interval) and writes its wrfrst files there
  return rst_one_shot(n) || (rst_iv_s_ > 0 && rst_prev_ + rst_iv_s_ <= double(n) * m_.g.clock_dt() + 1e-6 * m_.g.clock_dt());
}

// the whole seconds of a non-negative time difference x of the fixed time step clock (WRFU_TimeIntervalGet's S of
// the exact interval): n * dt in floating point can lie just below a whole second (a time step of 60 / 11 s:
// 11 * dt = 59.99999999999999), where the exact clock is on it
static long whole_seconds(double x) {
  const double r = std::round(x);
  return long(std::abs(x - r) <= 1e-6 ? r : std::trunc(x));
}

// the restart alarm's seconds to its next ring after step n: output_wrf's interval - (time - PrevRingTime) in whole
// seconds (share/output_wrf.F:413-435), also at a ring by the interval before a resumed run's pending RingTime (a
// restart.interval shorter than the file's seconds to the next ring: output_wrf does not read RingTime); a native
// restart file at a last step that does not ring (no wrfrst file there) takes the seconds to the alarm's next ring,
// the earlier of the pending RingTime and PrevRingTime + interval (ESMF_ClockAdvance rings at either), so a run
// resumed from it rings there too
long DomainRunner::rst_secs_to_ring(long n, bool ring) const {
  const double t = double(n) * m_.g.clock_dt();
  const long by_iv = long(std::trunc(rst_iv_s_)) - whole_seconds(t - rst_prev_);
  if (!ring && rst_ring_time_ >= 0.0 && t < rst_ring_time_) {
    const long to_rt = whole_seconds(rst_ring_time_ - t);
    return rst_iv_s_ > 0 ? std::min(to_rt, by_iv) : to_rt;
  }
  if (rst_iv_s_ <= 0) return 1700000000L;  // the forever interval (set_timekeeping), written unchanged
  return by_iv;
}

// the same with the adaptive time step (the alarm by the clock, adapt_before_step): CPPWRF's own restart file of
// step n (do_restart writes the wrfrst files' from the same state)
long DomainRunner::rst_secs_to_ring_adapt(long n, bool ring) const {
  const wrf_time::Interval t = t_end_[std::size_t(n - start_step)];
  const long by_iv = rst_iv_s_ > 0 ? long(rst_iv_t_.S - (t - rst_prev_t_).S) : 1700000000L;
  if (!ring && rst_ring_set_ && t < rst_ring_t_) {
    const long to_rt = long((rst_ring_t_ - t).S);
    return rst_iv_s_ > 0 ? std::min(to_rt, by_iv) : to_rt;
  }
  return by_iv;
}

// a resumed run's first ring: RingTime <= time < RingTime + dt (ESMF_ClockAdvance's PRED2, Is_alarm_tstep's)
bool DomainRunner::rst_one_shot(long n) const {
  if (rst_ring_time_ < 0.0) return false;
  const double d = double(n) * m_.g.clock_dt() - rst_ring_time_, eps = 1e-6 * m_.g.clock_dt();
  return d >= -eps && d < m_.g.clock_dt() - eps;
}

void DomainRunner::do_restart(long n, bool ring, bool wrfrst) {
#ifdef CPPWRF_HAVE_NETCDF
  wrf_io::output_queue::check();  // no restart file after a writer error already known
#endif
  char rst_name[64];
  std::snprintf(rst_name, sizeof(rst_name), "restart_%06ld.nc", n);
  std::string rst_path = out_dir_ + "/" + rst_name;
  const auto t_rst = std::chrono::steady_clock::now();
  if (write_native_restart_) save_restart_file(rst_path, n, time_s(n), ring);
  // wrfrst only when WRF's restart alarm rings, not at an off-interval last step; output_wrf writes the seconds
  // to the next ring as interval - (time - PrevRingTime) in whole seconds (share/output_wrf.F:413-435). Only with
  // WRF output: a nest's feedback also builds the history writer with output.format = native, but then its
  // before_step / after_solve snapshots (T before the feedback, P_HYD, ...) are not taken
  if (!write_wrfout_) wrfrst = false;
  // WRF_ALARM_ISRINGING_51: this domain's own alarm (a nest's files are written at domain 1's ring)
  if (wrfout_) wrfout_->set_restart_ringing(ring ? 1 : 0);
  if (wrfout_ && wrfrst)
    // the history streams' alarms: domain 1's med_before_solve_io (med_hist_out) turned a ringer off before
    // med_restart_out. med_last_solve_io writes history first too but leaves it ringing. A nest's files are written by its
    // parent's med_restart_out, before the nest's own med_before_solve_io
    for (const HistStream& h : streams_)
      // med_before_solve_io never turns off auxiliary input 11's ringer (wrf_fddaobs_in reads by obs_ionf)
      wrfout_->set_alarm(h.stream + 1,
                         ((n == m_.nsteps || domain_tag_ != "d01") && due(h, n)) ||
                                 (h.stream == kAuxinput11 && h.alarm.at(n).ringing) ? 1 : 0,
                         long(h.alarm.at(n).secs_til_next(elapsed(n))));
  if (wrfout_ && wrfrst && m_.adapt) {
    // output_wrf.F:413-435: interval - (current time - PrevRingTime) in whole seconds
    const wrf_time::Interval t = t_end_[std::size_t(n - start_step)];
    wrfout_->set_exact_time(elapsed(n));
    wrfout_->write_restart(n, time_s(n),
                           rst_iv_s_ > 0 ? double(rst_iv_t_.S - (t - rst_prev_t_).S) : 1700000000.0, aux4_first_s_);
  } else if (wrfout_ && wrfrst) {
    wrfout_->set_exact_time(elapsed(n));
    wrfout_->write_restart(n, n * m_.g.clock_dt(), double(rst_secs_to_ring(n, true)), aux4_first_s_);
  }
  if (wrf_timing_ && wrfout_ && wrfrst) wrf_timing_line(writing("restart", domain_tag_), t_rst);
}
#endif

}  // namespace cppwrf::cases
