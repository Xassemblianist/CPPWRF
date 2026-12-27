// SPDX-License-Identifier: GPL-3.0-or-later
// cppwrf_ndown: WRF 4.8.0's ndown.exe (main/ndown_em.F) in C++, offline one-way nesting. In the run directory: the
// coarse run's history files wrfout*d01* (one frame every interval_seconds from the start to the end date of domain 1)
// and the nest's static input wrfndi_d02 (real.exe's wrfinput_d02); namelist.input with max_dom = 2 and
// io_form_auxinput2. Writes wrfinput_d02 (the start) and wrfbdy_d02 (the lateral boundaries of every interval), the
// inputs of the nest's own run as domain 1 (WRF's test/em_real/run_1way.csh).
//   cppwrf_ndown [--namelist namelist.input] [--dir run_dir] [--out-dir dir] [--precision double|float] [--schema f]
// The time loop of ndown_em (ndown_em.F:347-1396), for every time of the coarse run:
//   input_history of the coarse grid (every history field of domain 1's configuration; the others keep their values,
//   0 at the start); vert_cor (the coarse grid's 1-D vertical coordinate recomputed from ZNW, ndown_em.F:1651);
//   the first time: the nest allocated (every field 0) and init_domain_constants_em (dyn_em/nest_init_utils.F:4);
//   med_interp_domain (every Registry "d" field of the nest from the coarse grid, imask 1: the list of
//   data/wrf_schema/nest_interpdown-4.8.0.tsv, share/interp_fcn.F; nest/nest_move.hpp); vertical_interp (ndown_em.F:1752,
//   called whatever vert_refine_fact: with the same levels a monotone cubic through the column's own values);
//   the first time: input_auxinput2 of wrfndi_d02 (the Registry i2 fields), blend_terrain of HGT, VEGCAT / SOILCAT /
//   LU_INDEX, check_consistency and check_consistency2; every time: rebalance (dyn_em/module_initialize_real.F:4990);
//   the first time output_input (wrfinput_d02), then the coupled boundary values and tendencies of U, V, T, PH, MU and
//   every moist and scalar array (couple, stuff_bdy, stuff_bdytend) into wrfbdy_d02.
// T is WRF's REAL: double for the -r8 build (--precision double), float for real*4.
// Refused: vert_refine_fact other than 1 (vertical refinement), vert_refine_method, chemistry, a nest whose
// interpolation stencil leaves the coarse grid, a nest whose vertical coordinate differs from the coarse run's, and
// the paths of ndown_em.F no WRF reference has checked (land_percentages, interp_mask_land_field), MMINLU other than
// MODIS land use with 21 categories (MODIFIED_IGBP_MODIS_NOAH), io_form other than 2, and an iofields_filename that
// changes the streams ndown reads or writes (h:0 of domain 1, i:0 and i:2 of the nest). Unverified (run only with
// &cppwrf allow_unverified = .true., one warning each): every value but the verified configuration's
// (parent_grid_ratio 3, hypsometric_opt 2, use_theta_m 1, hybrid_opt 2, spec_bdy_width 5, blend_width 5,
// fractional_seaice 0, and on both domains mp 6, cu 1, pbl 1, sfclay 1, Noah 2, RRTMG 4 / 4, no lake, no urban).
#include <netcdf.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/data_dir.hpp"
#include "init_real/farray.hpp"
#include "init_real/real_bdy.hpp"
#include "init_real/real_core.hpp"
#include "init_real/real_output.hpp"
#include "init_real/wrf_io_names.hpp"
#include "nest/nest_move.hpp"
#include "wrf_io/global_atts.hpp"

namespace cppwrf::init_real::ndown {

using nest::move::Geo;
using nest::move::HView;
using nest::move::Masks;
constexpr int H = Grid::halo;  // the memory beyond each side of a grid (WRF's serial build: RSL_LITE, one patch)

[[noreturn]] void fail(const std::string& m) { throw std::runtime_error("ndown: " + m); }

// ------------------------------------------------------------------------------------------------ netCDF input
class NcIn {
 public:
  explicit NcIn(const std::string& path) : path_(path) {
    if (nc_open(path.c_str(), NC_NOWRITE, &id_) != NC_NOERR) fail("cannot open " + path);
  }
  ~NcIn() { nc_close(id_); }
  NcIn(const NcIn&) = delete;
  NcIn& operator=(const NcIn&) = delete;
  const std::string& path() const { return path_; }
  bool has(const std::string& v) const {
    int vid;
    return nc_inq_varid(id_, v.c_str(), &vid) == NC_NOERR;
  }
  std::vector<std::string> times() const {
    int vid, dims[2];
    std::vector<std::string> out;
    if (nc_inq_varid(id_, "Times", &vid) != NC_NOERR) return out;
    nc_inq_vardimid(id_, vid, dims);
    std::size_t nt = 0, len = 0;
    nc_inq_dimlen(id_, dims[0], &nt);
    nc_inq_dimlen(id_, dims[1], &len);
    std::vector<char> b(nt * len);
    if (nt && nc_get_var_text(id_, vid, b.data()) != NC_NOERR) fail("cannot read Times of " + path_);
    for (std::size_t t = 0; t < nt; ++t) out.emplace_back(b.data() + t * len, std::min<std::size_t>(len, 19));
    return out;
  }
  // the variable's values of record `rec` (record variables) as doubles / ints; false if it has another size
  bool read(const std::string& v, std::size_t rec, std::size_t n, std::vector<double>* d, std::vector<int>* iv) const {
    int vid, nd, dims[NC_MAX_VAR_DIMS], unl = -1;
    if (nc_inq_varid(id_, v.c_str(), &vid) != NC_NOERR) return false;
    nc_inq_varndims(id_, vid, &nd);
    nc_inq_vardimid(id_, vid, dims);
    nc_inq_unlimdim(id_, &unl);
    std::vector<std::size_t> start(std::size_t(nd), 0), count(std::size_t(nd), 0);
    std::size_t total = 1;
    for (int k = 0; k < nd; ++k) {
      std::size_t len = 0;
      nc_inq_dimlen(id_, dims[k], &len);
      if (k == 0 && dims[0] == unl) {
        start[0] = rec;
        count[0] = 1;
        continue;
      }
      count[std::size_t(k)] = len;
      total *= len;
    }
    if (total != n) fail(v + " of " + path_ + " has " + std::to_string(total) + " values, not " + std::to_string(n));
    int st;
    if (iv) {
      iv->assign(n, 0);
      st = nc_get_vara_int(id_, vid, start.data(), count.data(), iv->data());
    } else {
      d->assign(n, 0.0);
      st = nc_get_vara_double(id_, vid, start.data(), count.data(), d->data());
    }
    if (st != NC_NOERR) fail("cannot read " + v + " of " + path_);
    return true;
  }
  bool att_int(const char* a, int& v) const { return nc_get_att_int(id_, NC_GLOBAL, a, &v) == NC_NOERR; }
  bool att_double(const char* a, double& v) const { return nc_get_att_double(id_, NC_GLOBAL, a, &v) == NC_NOERR; }
  bool att_float(const char* a, float& v) const { return nc_get_att_float(id_, NC_GLOBAL, a, &v) == NC_NOERR; }
  std::string att_text(const char* a) const {
    std::size_t len = 0;
    if (nc_inq_attlen(id_, NC_GLOBAL, a, &len) != NC_NOERR) return "";
    std::string s(len, '\0');
    if (len) nc_get_att_text(id_, NC_GLOBAL, a, s.data());
    return s;
  }

 private:
  std::string path_;
  int id_ = -1;
};

// ------------------------------------------------------------------------------------------------ the grids' fields
// One Registry field of a grid in WRF's memory order (i, k, j): i in [1-H, ide+H], j in [1-H, jde+H], k in [1, nz]
// (whatever the stagger, as WRF's memory ims:ime, jms:jme); a 1-D field k in [1, nz]; a scalar one value.
template <class T>
struct Fld {
  const SchemaVar* v = nullptr;
  const SchemaMember* m = nullptr;  // a member of a 4-D array (v: the array)
  std::string key;                  // varname, or array:member
  OutVar o;                         // as the streams write it (name, type, NetCDF dimensions)
  int nd = 0;                       // 0 scalar, 1 Z, 2 XY, 3 XZY
  bool integer = false;             // INTEGER or LOGICAL
  int nz = 1;
  Layout L;
  std::vector<T> r;
  std::vector<int> iv;
  std::uint32_t streams() const { return m ? m->s1 : v->s1; }
  // stream I/O (input, history, auxinput2) of a field with time levels: the last level only (u_2 as U)
  bool io_level() const { return m || v->ntl == 0 || v->ntl / 100 == v->ntl % 100; }
  HView<T> view() { return {r.data(), &L}; }
  HView<int> iview() { return {iv.data(), &L}; }
  std::size_t at(int i, int k, int j) const { return L.index(i - 1, j - 1, k - 1); }
  T& operator()(int i, int k, int j) { return r[at(i, k, j)]; }
  T operator()(int i, int k, int j) const { return r[at(i, k, j)]; }
  T& z(int k) { return r[std::size_t(k - 1)]; }  // a 1-D field
  T z(int k) const { return r[std::size_t(k - 1)]; }
  T& s() { return r[0]; }  // a scalar
};

template <class T>
class Grid2 {
 public:
  Grid2(const WrfSchema& sc, const WrfConfig& c, int ide, int jde, int kde) : ide(ide), jde(jde), kde(kde) {
    for (const SchemaVar& v : sc.vars()) {
      if (!sc.in_use(v.conds, c)) continue;
      if (v.array4d) {
        for (const SchemaMember* m : sc.members_in_use(v.varname, c)) add(sc, c, v, m);
      } else {
        add(sc, c, v, nullptr);
      }
    }
  }
  const int ide, jde, kde;
  std::map<std::string, Fld<T>> f;
  std::vector<std::string> order;
  Fld<T>* find(const std::string& key) {
    auto it = f.find(key);
    return it == f.end() ? nullptr : &it->second;
  }
  Fld<T>& get(const std::string& key) {
    Fld<T>* p = find(key);
    if (!p) fail("the grid has no field " + key);
    return *p;
  }
  // the in-use members of a 4-D array, in the schema's order (keys array:member)
  std::vector<std::string> members(const std::string& array) const {
    std::vector<std::string> out;
    for (const std::string& k : order)
      if (k.size() > array.size() && k.compare(0, array.size(), array) == 0 && k[array.size()] == ':') out.push_back(k);
    return out;
  }

 private:
  void add(const WrfSchema& sc, const WrfConfig& c, const SchemaVar& v, const SchemaMember* m) {
    Fld<T> x;
    x.v = &v;
    x.m = m;
    x.key = m ? v.varname + ":" + m->member : v.varname;
    if (v.type == "c") return;  // character fields: none on the grids' arithmetic or files here
    x.integer = v.type == "i" || v.type == "l";
    if (!sc.out_var(v, m, c, ide, jde, kde, int(sizeof(T)), x.o)) return;
    const std::string& mo = v.memorder;
    if (v.ndim == 0) {
      x.nd = 0;
    } else if (mo == "Z") {
      x.nd = 1;
      x.nz = int(x.o.dimlens[0]);
    } else if (mo == "XY") {
      x.nd = 2;
    } else if (mo == "XZY") {
      x.nd = 3;
      x.nz = int(x.o.dimlens[0]);
    } else {
      return;  // other memory orders (C, CC, ...): not held
    }
    if (x.nd >= 2) {
      x.L.nx = ide;
      x.L.ny = jde;
      x.L.nz = x.nz;
      x.L.hy = H;
      x.L.wi0 = -H;
      x.L.wi1 = ide + H;
      x.L.wj0 = -H;
      x.L.wj1 = jde + H;
      const std::ptrdiff_t ni = ide + 2 * H, nj = jde + 2 * H;
      x.L.si = 1;
      x.L.sj = ni;
      x.L.sk = ni * nj;
      x.L.offset = H + H * ni;
      x.L.total = std::size_t(ni * nj * x.nz);
    } else {
      x.L.total = std::size_t(x.nd == 1 ? x.nz : 1);
    }
    if (x.integer) x.iv.assign(x.L.total, 0);
    else x.r.assign(x.L.total, T(0));
    order.push_back(x.key);
    f.emplace(x.key, std::move(x));
  }
};

// the values of a field in a file's order (NetCDF: k slowest, then j, then i, no halo)
template <class T>
std::size_t file_size(const Fld<T>& x) {
  std::size_t n = 1;
  for (std::size_t l : x.o.dimlens) n *= l;
  return n;
}
template <class T, class F>
void each_file_point(const Fld<T>& x, F fn) {  // fn(file index, memory index)
  const auto& d = x.o.dimlens;
  if (x.nd == 0) {
    fn(std::size_t(0), std::size_t(0));
  } else if (x.nd == 1) {
    for (std::size_t k = 0; k < d[0]; ++k) fn(k, k);
  } else if (x.nd == 2) {
    for (std::size_t j = 0; j < d[0]; ++j)
      for (std::size_t i = 0; i < d[1]; ++i) fn(j * d[1] + i, x.at(int(i) + 1, 1, int(j) + 1));
  } else {
    for (std::size_t k = 0; k < d[0]; ++k)
      for (std::size_t j = 0; j < d[1]; ++j)
        for (std::size_t i = 0; i < d[2]; ++i)
          fn((k * d[1] + j) * d[2] + i, x.at(int(i) + 1, int(k) + 1, int(j) + 1));
  }
}

// input_wrf of one stream (bit of streams word 0): every field of the grid with that stream, from record `rec` of the
// file where it has the variable (a variable the file lacks keeps its values, as WRF's)
template <class T>
int read_stream(Grid2<T>& g, const NcIn& nc, std::size_t rec, int bit) {
  int n = 0;
  for (const std::string& k : g.order) {
    Fld<T>& x = g.f.at(k);
    if (!((x.streams() >> bit) & 1u) || !x.io_level()) continue;
    // WRF's ndown keeps the nest's INTEGER scalars (SAVE_TOPO_FROM_REAL: 1 in wrfndi_d02, the coarse run's 0 in its
    // wrfinput_d02; WRF reference base_NDN_r8)
    if (bit == 27 && x.nd == 0 && x.integer) continue;
    if (!nc.has(x.o.name)) continue;
    std::vector<double> d;
    std::vector<int> iv;
    nc.read(x.o.name, rec, file_size(x), x.integer ? nullptr : &d, x.integer ? &iv : nullptr);
    if (x.integer) each_file_point(x, [&](std::size_t a, std::size_t b) { x.iv[b] = iv[a]; });
    else each_file_point(x, [&](std::size_t a, std::size_t b) { x.r[b] = T(d[a]); });
    ++n;
  }
  return n;
}

// ------------------------------------------------------------------------------------------------ the namelist
struct Opts {
  std::string start, end;  // domain 1's start and end dates
  int interval = 0, spec_bdy_width = 5, blend_width = 5;
  int ide1 = 0, jde1 = 0, kde = 0, ide2 = 0, jde2 = 0;
  int i_parent_start = 1, j_parent_start = 1, ratio = 3;
  int hybrid_opt = 2, hypsometric_opt = 2, use_theta_m = 1, sf_surface_physics = 0;
  bool use_baseparam_fr_nml = false;
  double etac = 0.2, dx2 = 0, dy2 = 0;
};

std::string date_of(const WrfConfig& c, const char* which) {
  char b[32];
  std::snprintf(b, sizeof b, "%04d-%02d-%02d_%02d:%02d:%02d", c.integer(std::string(which) + "_year", 1),
                c.integer(std::string(which) + "_month", 1), c.integer(std::string(which) + "_day", 1),
                c.integer(std::string(which) + "_hour", 1), c.integer(std::string(which) + "_minute", 1),
                c.integer(std::string(which) + "_second", 1));
  return b;
}

long seconds_between(const std::string& a, const std::string& b) {  // geth_idts: a - b
  long s = 0;
  for (std::string t = b; t < a; t = wrf_io::add_seconds(t, 1)) {
    // whole days, then hours, then seconds (cheap enough for the dates of a run)
    if (wrf_io::add_seconds(t, 86400) <= a) { t = wrf_io::add_seconds(t, 86399); s += 86400; continue; }
    if (wrf_io::add_seconds(t, 3600) <= a) { t = wrf_io::add_seconds(t, 3599); s += 3600; continue; }
    ++s;
  }
  return s;
}

// ------------------------------------------------------------------------------------------------ the computation
template <class T>
class Ndown {
 public:
  Ndown(const WrfSchema& sc, const Namelist& nl, const std::string& dir, const std::string& out_dir,
        const std::string& interp_table)
      : sc_(sc), nl_(nl), dir_(dir), out_(out_dir), c1_(nl, sc.defaults(), 1, &sc.entries()),
        c2_(nl, sc.defaults(), 2, &sc.entries()), table_(interp_table) {
    wrf_io::derive_config(c1_, 2, false);
    wrf_io::derive_config(c2_, 2, false);
    o_.start = date_of(c1_, "start");
    o_.end = date_of(c1_, "end");
    o_.interval = c1_.integer("interval_seconds");
    o_.spec_bdy_width = c1_.integer("spec_bdy_width");
    c1_.set_real4(sizeof(T) == 4);
    c2_.set_real4(sizeof(T) == 4);
    o_.blend_width = c1_.integer("blend_width");
    o_.ide1 = c1_.integer("e_we", 1);
    o_.jde1 = c1_.integer("e_sn", 1);
    o_.kde = c1_.integer("e_vert", 1);  // ndown_em.F:255-260: the nest takes domain 1's e_vert
    o_.ide2 = c2_.integer("e_we", 2);
    o_.jde2 = c2_.integer("e_sn", 2);
    o_.i_parent_start = c2_.integer("i_parent_start", 2);
    o_.j_parent_start = c2_.integer("j_parent_start", 2);
    o_.ratio = c2_.integer("parent_grid_ratio", 2);
    o_.hybrid_opt = c1_.integer("hybrid_opt");
    o_.hypsometric_opt = c2_.integer("hypsometric_opt", 2);
    o_.use_theta_m = c2_.integer("use_theta_m");
    o_.sf_surface_physics = c2_.integer("sf_surface_physics", 2);
    o_.use_baseparam_fr_nml = c2_.logical("use_baseparam_fr_nml");
    o_.etac = c1_.num("etac");
    // check_a_mundo: a nest's dx / dy = domain 1's over the product of the parent_grid_ratios (REAL)
    o_.dx2 = double(T(c1_.num("dx", 1)) / T(o_.ratio));
    o_.dy2 = double(T(c1_.num("dy", 1)) / T(o_.ratio));
    c2_.set("e_vert", std::to_string(o_.kde));
    for (WrfConfig* c : {&c1_, &c2_}) {
      char b[40];
      std::snprintf(b, sizeof b, "%.17g", o_.dx2);
      if (c == &c2_) c->set("dx", b);
      std::snprintf(b, sizeof b, "%.17g", o_.dy2);
      if (c == &c2_) c->set("dy", b);
    }
  }

  void run();

 private:
  // the steps of ndown_em
  void next_frame(const std::string& date);
  void vert_cor();
  void init_domain_constants();
  void med_interp_domain();
  void vertical_interp();
  void land_and_consistency();
  void rebalance();
  void write_input(const std::string& date);
  // the nest's grid%dt (DT of wrfinput_d02 / wrfbdy_d02): set_timekeeping's head grid dt = REAL(time_step) +
  // REAL(time_step_fract_num) / REAL(time_step_fract_den) (share/set_timekeeping.F:343), divided by the nest's
  // parent_time_step_ratio, in WRF's REAL
  double nest_dt() const {
    const T d1 = T(c1_.num("time_step", 1)) + T(c1_.num("time_step_fract_num", 1)) / T(c1_.num("time_step_fract_den", 1));
    return double(d1 / T(c2_.num("parent_time_step_ratio", 2)));
  }
  struct Coupled {
    F3<T> u, v, t, ph, mu;
    std::map<std::string, F3<T>> q;  // moist and scalar members
  };
  Coupled couple_all();

  F3<T> as_f3(Fld<T>& x) const;
  F2<T> as_f2(Fld<T>& x) const;
  F1<T> as_f1(Fld<T>& x) const;
  Dims dims2() const { return Dims{1, o_.ide2, 1, o_.jde2, 1, o_.kde}; }

  const WrfSchema& sc_;
  const Namelist& nl_;
  std::string dir_, out_;
  WrfConfig c1_, c2_;
  std::string table_;
  Opts o_;
  std::unique_ptr<Grid2<T>> p_, n_;
  // the coarse files (unix_ls 'wrfout' d01: ls -1 wrfout*d01*) and the frame last read
  std::vector<std::string> files_;
  std::size_t file_ = 0;
  long frame_ = -1;
  std::vector<std::string> file_times_;
  std::unique_ptr<NcIn> cur_;
  // the grids' configuration values input_wrf sets
  struct Nl {  // nl_set_* of input_wrf (share/input_wrf.F:510-905)
    int iswater = 16, islake = -1, isice = 24, isurban = 1, isoilwater = 14, map_proj = 0, julyr = 0, julday = 1;
    int num_land_cat = 21;
    double gmt = 0, cen_lat = 0, cen_lon = 0, truelat1 = 0, truelat2 = 0, moad_cen_lat = 0, stand_lon = 0,
           pole_lat = 90, pole_lon = 0;
    std::string mminlu;
  } nl1_, nl2_;
  void read_nl(const NcIn& f, Nl& n);
  // ndown_em.F:1755 vertical_interp's coarse constants (the file's, before vert_cor)
  T cf1_c_{}, cf2_c_{}, cf3_c_{}, cfn_c_{}, cfn1_c_{};
  std::vector<T> c3h_c_, c4h_c_, c3f_c_, c4f_c_;
  // the boundary arrays
  std::unique_ptr<WrfBdyWriter<T>> bdy_;
  // the unverified values run with &cppwrf allow_unverified = .true.: CPPWRF_UNVERIFIED_OPTIONS of wrfinput_d02 and
  // wrfbdy_d02 ("ndown:<option>=<value>:unverified;...", as the model marks its files); "" when verified
  std::string unverified_atts_;
};

template <class T>
void Ndown<T>::read_nl(const NcIn& f, Nl& n) {
  int i;
  double d;
  if (f.att_double("CEN_LAT", d)) n.cen_lat = d;
  if (f.att_double("CEN_LON", d)) n.cen_lon = d;
  if (f.att_double("TRUELAT1", d)) n.truelat1 = d;
  if (f.att_double("TRUELAT2", d)) n.truelat2 = d;
  if (f.att_double("MOAD_CEN_LAT", d)) n.moad_cen_lat = d;
  if (f.att_double("STAND_LON", d)) n.stand_lon = d;
  if (f.att_double("POLE_LAT", d)) n.pole_lat = d;
  if (f.att_double("POLE_LON", d)) n.pole_lon = d;
  if (f.att_double("GMT", d)) n.gmt = d;
  if (f.att_int("JULYR", i)) n.julyr = i;
  if (f.att_int("JULDAY", i)) n.julday = i;
  if (f.att_int("MAP_PROJ", i)) n.map_proj = i;
  if (f.att_int("ISWATER", i)) n.iswater = i;
  if (f.att_int("ISLAKE", i)) n.islake = i;
  if (f.att_int("ISICE", i)) n.isice = i;
  if (f.att_int("ISURBAN", i)) n.isurban = i;
  if (f.att_int("ISOILWATER", i)) n.isoilwater = i;
  if (f.att_int("NUM_LAND_CAT", i)) n.num_land_cat = i;
  std::string mm = f.att_text("MMINLU");
  if (const auto z = mm.find('\0'); z != std::string::npos) mm.resize(z);
  n.mminlu = mm;
  // the land use of the WRF references: MODIS with lakes (21 categories, ISWATER 17); USGS and the other tables
  // (other water / lake / ice categories in the masks and check_consistency) are refused
  if (n.mminlu != "MODIFIED_IGBP_MODIS_NOAH" || n.num_land_cat != 21)
    fail("the land use of " + f.path() + " (MMINLU \"" + n.mminlu + "\", NUM_LAND_CAT " +
         std::to_string(n.num_land_cat) + ") is not supported (verified against WRF: MODIFIED_IGBP_MODIS_NOAH, 21)");
}

// ndown_em.F:362-411: the frame of `date` in the coarse files, read into the coarse grid (input_history)
template <class T>
void Ndown<T>::next_frame(const std::string& date) {
  for (;;) {
    ++frame_;
    if (frame_ >= long(file_times_.size())) {
      ++file_;
      if (file_ >= files_.size())
        fail("opening too many files: the coarse run's history has no " + date +
             " (ndown needs every interval_seconds from the start to the end of domain 1)");
      cur_ = std::make_unique<NcIn>(files_[file_]);
      file_times_ = cur_->times();
      frame_ = -1;
      continue;
    }
    const std::string& t = file_times_[std::size_t(frame_)];
    if (t < date) continue;
    if (t == date) break;
    fail("Found " + t + " before I found " + date + ".");
  }
  read_stream(*p_, *cur_, std::size_t(frame_), 0);
  read_nl(*cur_, nl1_);
  // input_wrf.F:567: P_TOP of the file (the variable is read with the other fields)
}

// ndown_em.F:1651 vert_cor (vert_refine_fact 1): the coarse grid's dnw, rdnw, znu, dn, rdn, fnp, fnm, cf1, cf2, cf3,
// cfn, cfn1 from znw, then compute_vcoord_1d_coeffs
template <class T>
void Ndown<T>::vert_cor() {
  Grid2<T>& p = *p_;
  const int kde_n = o_.kde;
  Fld<T>& znw = p.get("znw");
  Fld<T>& dnw = p.get("dnw");
  Fld<T>& rdnw = p.get("rdnw");
  Fld<T>& znu = p.get("znu");
  Fld<T>& dn = p.get("dn");
  Fld<T>& rdn = p.get("rdn");
  Fld<T>& fnp = p.get("fnp");
  Fld<T>& fnm = p.get("fnm");
  // znw(kkk) = znw_c(k) + float(ii-1)/float(n_refine)*dznw_m with n_refine = 1: znw_c(k) + 0*dznw_m
  {
    std::vector<T> znw_c(static_cast<std::size_t>(kde_n));
    for (int k = 1; k <= kde_n; ++k) znw_c[std::size_t(k - 1)] = znw.z(k);
    for (int k = 1; k <= kde_n - 1; ++k) {
      const T dznw_m = znw_c[std::size_t(k)] - znw_c[std::size_t(k - 1)];
      znw.z(k) = znw_c[std::size_t(k - 1)] + T(0) / T(1) * dznw_m;
    }
    znw.z(kde_n) = znw_c[std::size_t(kde_n - 1)];
    znw.z(1) = znw_c[0];
  }
  for (int k = 1; k <= kde_n - 1; ++k) {
    dnw.z(k) = znw.z(k + 1) - znw.z(k);
    rdnw.z(k) = T(1.) / dnw.z(k);
    znu.z(k) = T(0.5) * (znw.z(k + 1) + znw.z(k));
  }
  for (int k = 2; k <= kde_n - 1; ++k) {
    dn.z(k) = T(0.5) * (dnw.z(k) + dnw.z(k - 1));
    rdn.z(k) = T(1.) / dn.z(k);
    fnp.z(k) = T(.5) * dnw.z(k) / dn.z(k);
    fnm.z(k) = T(.5) * dnw.z(k - 1) / dn.z(k);
  }
  const T cof1 = (T(2.) * dn.z(2) + dn.z(3)) / (dn.z(2) + dn.z(3)) * dnw.z(1) / dn.z(2);
  const T cof2 = dn.z(2) / (dn.z(2) + dn.z(3)) * dnw.z(1) / dn.z(3);
  p.get("cf1").s() = fnp.z(2) + cof1;
  p.get("cf2").s() = fnm.z(2) - cof1 - cof2;
  p.get("cf3").s() = cof2;
  p.get("cfn").s() = (T(.5) * dnw.z(kde_n - 1) + dn.z(kde_n - 1)) / dn.z(kde_n - 1);
  p.get("cfn1").s() = -T(.5) * dnw.z(kde_n - 1) / dn.z(kde_n - 1);
  F1<T> fznw(1, kde_n), fznu(1, kde_n), c1f(1, kde_n), c2f(1, kde_n), c3f(1, kde_n), c4f(1, kde_n), c1h(1, kde_n),
      c2h(1, kde_n), c3h(1, kde_n), c4h(1, kde_n);
  for (int k = 1; k <= kde_n; ++k) {
    fznw(k) = znw.z(k);
    fznu(k) = znu.z(k);
    c1f(k) = p.get("c1f").z(k); c2f(k) = p.get("c2f").z(k); c3f(k) = p.get("c3f").z(k); c4f(k) = p.get("c4f").z(k);
    c1h(k) = p.get("c1h").z(k); c2h(k) = p.get("c2h").z(k); c3h(k) = p.get("c3h").z(k); c4h(k) = p.get("c4h").z(k);
  }
  if (o_.hybrid_opt < 0 || o_.hybrid_opt > 2) fail("hybrid_opt " + std::to_string(o_.hybrid_opt) + " is not ported");
  compute_vcoord_1d_coeffs<T>(T(o_.etac), fznw, o_.hybrid_opt, p.get("p_top").s(), kde_n, fznu, c1f, c2f, c3f, c4f,
                              c1h, c2h, c3h, c4h);
  for (int k = 1; k <= kde_n; ++k) {
    znu.z(k) = fznu(k);
    p.get("c1f").z(k) = c1f(k); p.get("c2f").z(k) = c2f(k); p.get("c3f").z(k) = c3f(k); p.get("c4f").z(k) = c4f(k);
    p.get("c1h").z(k) = c1h(k); p.get("c2h").z(k) = c2h(k); p.get("c3h").z(k) = c3h(k); p.get("c4h").z(k) = c4h(k);
  }
}

// dyn_em/nest_init_utils.F:4 init_domain_constants_em (the grid's scalars and 1-D constants from the parent; the
// configuration values from domain 1's)
template <class T>
void Ndown<T>::init_domain_constants() {
  Grid2<T>& p = *p_;
  Grid2<T>& n = *n_;
  auto copy = [&](const char* k) {
    Fld<T>* a = p.find(k);
    Fld<T>* b = n.find(k);
    if (!a || !b) return;
    if (a->integer) b->iv = a->iv;
    else b->r = a->r;
  };
  for (const char* k : {"p_top", "save_topo_from_real", "cfn", "cfn1", "dtseps", "resm", "zetatop", "cf1", "cf2", "cf3",
                        "tiso", "tlp", "p00", "t00", "tlp_strat", "p_strat", "traj_k", "traj_long", "traj_lat",
                        "this_is_an_ideal_run", "lake_depth_flag", "bathymetry_flag", "step_number"})
    copy(k);
  if (Fld<T>* x = n.find("rdx")) x->s() = T(1.) / T(o_.dx2);
  if (Fld<T>* x = n.find("rdy")) x->s() = T(1.) / T(o_.dy2);
  // the 1-D constants (1:parent%e_vert)
  for (const char* k : {"fnm", "fnp", "rdnw", "rdn", "dnw", "dn", "znu", "znw", "t_base", "u_base", "v_base",
                        "qv_base", "z_base", "c1h", "c2h", "c3h", "c4h", "c1f", "c2f", "c3f", "c4f", "dzs", "zs"})
    copy(k);
  nl2_ = nl1_;  // the nest's iswater ... map_proj, gmt, julyr, julday: domain 1's
}

// share/mediation_interp_domain.F med_interp_domain: every Registry "d" field of the nest (the list of
// inc/nest_interpdown_interp.inc, WRF's order), imask 1 everywhere (ndown_em.F:574-577)
template <class T>
void Ndown<T>::med_interp_domain() {
  Grid2<T>& P = *p_;
  Grid2<T>& N = *n_;
  struct Row {
    std::string fn, field, mask;
    bool xstag = false, ystag = false;
    std::vector<std::string> extra;
  };
  static std::vector<Row> rows;
  if (rows.empty()) {
    std::ifstream in(table_);
    if (!in) fail("cannot read " + table_);
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#') continue;
      std::vector<std::string> c;
      std::stringstream ss(line);
      std::string w;
      while (std::getline(ss, w, '\t')) c.push_back(w);
      if (c.size() != 6) fail(table_ + ": a line without 6 fields: " + line);
      Row r;
      r.fn = c[0];
      r.field = c[1];
      r.xstag = c[2] == "T";
      r.ystag = c[3] == "T";
      r.mask = c[4];
      if (c[5] != "-") {
        std::stringstream es(c[5]);
        while (std::getline(es, w, ',')) r.extra.push_back(w);
      }
      rows.push_back(std::move(r));
    }
  }
  Masks M;
  M.reset(o_.ide2 - 1, o_.jde2 - 1);
  for (auto& v : M.m) std::fill(v.begin(), v.end(), 1);
  Geo G;
  G.nide = o_.ide2;
  G.njde = o_.jde2;
  G.ipos = o_.i_parent_start;
  G.jpos = o_.j_parent_start;
  G.nri = G.nrj = o_.ratio;
  // the coarse points the interpolation reads (SINT: two cells beyond the nest's) must be the coarse grid's
  {
    const int ci0 = G.ipos - 2, cj0 = G.jpos - 2;
    const int ci1 = G.ipos + (G.nide + 1) / G.nri + 3, cj1 = G.jpos + (G.njde + 1) / G.nrj + 3;
    if (ci0 < 1 || cj0 < 1 || ci1 > o_.ide1 || cj1 > o_.jde1)
      fail("the nest's interpolation reads coarse points beyond the coarse grid (i_parent_start / j_parent_start "
           "too close to its edge): not supported");
  }
  const int iswater_n = nl2_.iswater, isice_n = nl2_.isice, islake_n = nl2_.islake, iswater_1 = nl1_.iswater;
  auto lu = [&](Grid2<T>& g) -> Fld<T>& { return g.get("lu_index"); };
  for (const Row& row : rows) {
    std::vector<std::string> names = N.members(row.field);
    if (names.empty()) {
      if (!N.find(row.field)) continue;  // not in use for the nest's configuration
      names = {row.field};
    }
    const int mw = row.mask == "imask_nostag" ? Masks::NOSTAG : row.mask == "imask_xstag" ? Masks::XSTAG
                 : row.mask == "imask_ystag" ? Masks::YSTAG : Masks::XYSTAG;
    auto has_extra = [&](const char* e) { return std::find(row.extra.begin(), row.extra.end(), e) != row.extra.end(); };
    for (const std::string& name : names) {
      Fld<T>& d = N.get(name);
      Fld<T>* cp = P.find(name);
      if (!cp) fail("the nest has " + name + ", the coarse grid does not");
      Fld<T>& c = *cp;
      if (d.nd < 2 || c.nd != d.nd) fail("the interpolation of the field " + name + " of " + std::to_string(d.nd) + " dimensions");
      const int nk = d.nz;
      const std::string& fn = row.fn;
      if (d.integer && fn != "interp_fcni" && fn != "interp_fcnm" && fn != "interp_mask_soil")
        fail(fn + " of the integer field " + name);
      if (fn == "interp_fcn") {
        nest::move::interp_fcn_sint(c.view(), d.view(), nk, M, mw, row.xstag, row.ystag, G);
      } else if (fn == "interp_fcnm" || fn == "interp_fcni" || fn == "interp_fcnm_imask" || fn == "interp_fcnm_lu") {
        const bool masked = fn != "interp_fcnm";
        if (d.integer) nest::move::interp_nearest(c.iview(), d.iview(), nk, M, mw, G, masked);
        else nest::move::interp_nearest(c.view(), d.view(), nk, M, mw, G, masked);
      } else if (fn == "interp_mask_field") {
        const int flag = has_extra("n.isice") ? isice_n : iswater_n;
        nest::move::interp_mask_field(c.view(), d.view(), nk, M, mw, lu(P).view(), lu(N).view(), flag, G);
      } else if (fn == "interp_mask_soil") {
        if (d.integer) nest::move::interp_mask_soil(c.iview(), d.iview(), nk, M, mw, lu(P).view(), lu(N).view(), iswater_1, G);
        else nest::move::interp_mask_soil(c.view(), d.view(), nk, M, mw, lu(P).view(), lu(N).view(), iswater_1, G);
      } else if (fn == "interp_fcn_blint_ll") {
        std::string lat = "n.xlat";
        for (const std::string& e : row.extra)
          if (e.compare(0, 6, "n.xlat") == 0) lat = e;
        nest::move::interp_fcn_blint_ll(c.view(), d.view(), M, mw, row.xstag, row.ystag, N.get(lat.substr(2)).view(),
                                        true, G);
      } else if (fn == "interp_mask_water_field") {
        // the intermediate domain (external/RSL_LITE/module_dm.F, one task): c_ids = i_parent_start - shw,
        // c_ide = c_ids + e_we / ratio + 1 + 2 shw, its patch c_ids - shw .. c_ide + shw (shw = 2)
        constexpr int shw = 2;
        const int c_ids = G.ipos - shw, c_ide = c_ids + G.nide / G.nri + 1 + 2 * shw, c_jds = G.jpos - shw,
                  c_jde = c_jds + G.njde / G.nrj + 1 + 2 * shw;
        const int flag = has_extra("n.islake") ? islake_n : iswater_n;
        nest::move::interp_mask_water_field(c.view(), d.view(), nk, lu(P).view(), lu(N).view(), flag, G, c_ids - shw,
                                            c_ide + shw, c_ide, c_jds - shw, c_jde + shw, c_jde);
      } else {
        fail("the nest interpolation " + fn + " of " + name + " is not supported (not checked against WRF)");
      }
    }
  }
}

// ndown_em.F:2204 coeff_mon and :2169 inter (the monotone cubic through the coarse column)
template <class T>
void coeff_mon(const std::vector<T>& x, const std::vector<T>& y, std::vector<T>& a, std::vector<T>& b,
               std::vector<T>& c, std::vector<T>& d, int n) {
  std::vector<T> h(std::size_t(n) + 1), s(std::size_t(n) + 1), p(std::size_t(n) + 1), yp(std::size_t(n) + 1);
  auto X = [&](int i) { return x[std::size_t(i)]; };
  auto Y = [&](int i) { return y[std::size_t(i)]; };
  for (int i = 1; i <= n - 1; ++i) {
    h[std::size_t(i)] = X(i + 1) - X(i);
    s[std::size_t(i)] = (Y(i + 1) - Y(i)) / h[std::size_t(i)];
  }
  for (int i = 2; i <= n - 1; ++i)
    p[std::size_t(i)] = (s[std::size_t(i - 1)] * h[std::size_t(i)] + s[std::size_t(i)] * h[std::size_t(i - 1)]) /
                        (h[std::size_t(i - 1)] + h[std::size_t(i)]);
  p[1] = s[1];
  p[std::size_t(n)] = s[std::size_t(n - 1)];
  for (int i = 1; i <= n; ++i) yp[std::size_t(i)] = p[std::size_t(i)];
  // yp = (sign(1.,s(i-1)) + sign(1.,s(i))) * min(abs(s(i-1)), abs(s(i)), 0.5*abs(p(i))): SIGN(1., -0.) = -1
  for (int i = 2; i <= n - 1; ++i) {
    const T m1 = std::abs(s[std::size_t(i - 1)]), m2 = std::abs(s[std::size_t(i)]), m3 = T(0.5) * std::abs(p[std::size_t(i)]);
    T mn = m1;
    if (m2 < mn) mn = m2;
    if (m3 < mn) mn = m3;
    yp[std::size_t(i)] = (std::copysign(T(1.), s[std::size_t(i - 1)]) + std::copysign(T(1.), s[std::size_t(i)])) * mn;
  }
  for (int i = 1; i <= n - 1; ++i) {
    const std::size_t u = std::size_t(i);
    a[u] = (yp[u] + yp[u + 1] - T(2.) * s[u]) / (h[u] * h[u]);
    b[u] = (T(3.) * s[u] - T(2.) * yp[u] - yp[u + 1]) / h[u];
    c[u] = yp[u];
    d[u] = Y(i);
  }
}

// inter: pro_n(i) for the levels i of the nest's column whose height lies in a coarse layer; a level without one keeps
// pro_n's previous value (`set` false until a level is written: refused by the caller)
template <class T>
void inter(const std::vector<T>& pro_c, const std::vector<T>& alt_c, int kde_c, std::vector<T>& pro_n,
           const std::vector<T>& alt_n, int kde_n, std::vector<char>& set) {
  std::vector<T> a(std::size_t(kde_c) + 1), b(a), c(a), d(a);
  coeff_mon(alt_c, pro_c, a, b, c, d, kde_c);
  for (int i = 1; i <= kde_n - 1; ++i)
    for (int j = 1; j <= kde_c - 1; ++j)
      if (alt_n[std::size_t(i)] >= alt_c[std::size_t(j)] && alt_n[std::size_t(i)] < alt_c[std::size_t(j + 1)]) {
        const T p = alt_n[std::size_t(i)] - alt_c[std::size_t(j)];
        const std::size_t u = std::size_t(j);
        pro_n[std::size_t(i)] = p * (p * (a[u] * p + b[u]) + c[u]) + d[u];
        set[std::size_t(i)] = 1;
        break;
      }
  pro_n[std::size_t(kde_n)] = pro_c[std::size_t(kde_c)];
  set[std::size_t(kde_n)] = 1;
}

// ndown_em.F:1752 vertical_interp (called with the nest): u_2, v_2, w_2, t_2, moist, scalar, f_ice_phy, f_rain_phy,
// f_rimef_phy, h_diabatic, rthraten through inter from the coarse levels (the file's c3/c4 coefficients and its cf1 ...
// cfn1) to the nest's (its current c3/c4). With the same levels this keeps the values (but for the sign of a zero).
template <class T>
void Ndown<T>::vertical_interp() {
  Grid2<T>& N = *n_;
  const int kde_c = o_.kde, kde_n = o_.kde;
  const T hsca_m = T(6.7);
  const T p_top_m = N.get("p_top").s();
  const T p_surf_m = T(1.e5);
  const T mu_m = p_surf_m - p_top_m;
  // alt: -hsca_m * alog(pre / p_surf_m), the loops vectorized with libmvec (ndown_em.o: _ZGVbN2v_log)
  auto alts = [&](const std::vector<T>& c3f, const std::vector<T>& c4f, const std::vector<T>& c3h,
                  const std::vector<T>& c4h, int kde, std::vector<T>& w, std::vector<T>& u) {
    w.assign(std::size_t(kde) + 2, T(0));
    u.assign(std::size_t(kde) + 2, T(0));
    for (int k = 1; k <= kde; ++k) {
      const T pre = mu_m * c3f[std::size_t(k)] + c4f[std::size_t(k)] + p_top_m;
      w[std::size_t(k)] = -hsca_m * vlog(pre / p_surf_m, k - 1, kde);
    }
    for (int k = 1; k <= kde - 1; ++k) {
      const T pre = mu_m * c3h[std::size_t(k)] + c4h[std::size_t(k)] + p_top_m;
      u[std::size_t(k + 1)] = -hsca_m * vlog(pre / p_surf_m, k - 1, kde - 1);
    }
    u[1] = w[1];
    u[std::size_t(kde) + 1] = w[std::size_t(kde)];
  };
  auto col = [&](const char* k) {
    std::vector<T> v(std::size_t(kde_n) + 1, T(0));
    Fld<T>& f = N.get(k);
    for (int i = 1; i <= kde_n; ++i) v[std::size_t(i)] = f.z(i);
    return v;
  };
  std::vector<T> alt_w_c, alt_u_c, alt_w_n, alt_u_n;
  alts(c3f_c_, c4f_c_, c3h_c_, c4h_c_, kde_c, alt_w_c, alt_u_c);
  alts(col("c3f"), col("c4f"), col("c3h"), col("c4h"), kde_n, alt_w_n, alt_u_n);
  // the nest's levels must be the coarse run's (vert_refine_fact 1): otherwise the column values change, and a level
  // below the lowest coarse one would keep an undefined value (inter)
  for (int k = 1; k <= kde_n + 1; ++k)
    if (alt_u_n[std::size_t(k)] != alt_u_c[std::size_t(k)] || (k <= kde_n && alt_w_n[std::size_t(k)] != alt_w_c[std::size_t(k)]))
      fail("the nest's vertical coordinate (wrfndi_d02 C3F, C4F, C3H, C4H) differs from the coarse run's: not "
           "supported");
  std::vector<T> pro_c(std::size_t(kde_c) + 2), pro_n(std::size_t(kde_n) + 2);
  std::vector<char> set_u(std::size_t(kde_n) + 2, 0), set_w(std::size_t(kde_n) + 2, 0);
  auto mass = [&](Fld<T>& f) {
    for (int j = 1 - H; j <= N.jde + H; ++j)
      for (int i = 1 - H; i <= N.ide + H; ++i) {
        for (int k = 1; k <= kde_c - 1; ++k) pro_c[std::size_t(k + 1)] = f(i, k, j);
        pro_c[1] = cf1_c_ * f(i, 1, j) + cf2_c_ * f(i, 2, j) + cf3_c_ * f(i, 3, j);
        pro_c[std::size_t(kde_c) + 1] = cfn_c_ * f(i, kde_c - 1, j) + cfn1_c_ * f(i, kde_c - 2, j);
        inter(pro_c, alt_u_c, kde_c + 1, pro_n, alt_u_n, kde_n + 1, set_u);
        for (int k = 1; k <= kde_n - 1; ++k) {
          if (!set_u[std::size_t(k + 1)]) fail("vertical_interp: a nest level without a coarse layer");
          f(i, k, j) = pro_n[std::size_t(k + 1)];
        }
      }
  };
  auto full = [&](Fld<T>& f) {
    for (int j = 1 - H; j <= N.jde + H; ++j)
      for (int i = 1 - H; i <= N.ide + H; ++i) {
        for (int k = 1; k <= kde_c; ++k) pro_c[std::size_t(k)] = f(i, k, j);
        inter(pro_c, alt_w_c, kde_c, pro_n, alt_w_n, kde_n, set_w);
        for (int k = 1; k <= kde_n; ++k) {
          if (!set_w[std::size_t(k)]) fail("vertical_interp: a nest level without a coarse layer");
          f(i, k, j) = pro_n[std::size_t(k)];
        }
      }
  };
  auto do_mass = [&](const std::string& k) {
    if (Fld<T>* f = N.find(k)) {
      if (f->nd != 3 || f->nz < kde_n - 1) fail("vertical_interp: the levels of " + k);
      mass(*f);
    }
  };
  do_mass("u_2");
  do_mass("v_2");
  if (Fld<T>* f = N.find("w_2")) full(*f);
  do_mass("t_2");
  for (const std::string& k : N.members("moist")) do_mass(k);
  for (const std::string& k : N.members("dfi_moist")) do_mass(k);
  for (const std::string& k : N.members("scalar")) do_mass(k);
  for (const std::string& k : N.members("dfi_scalar")) do_mass(k);
  for (const char* k : {"f_ice_phy", "f_rain_phy", "f_rimef_phy", "h_diabatic", "rthraten"}) do_mass(k);
}

// ndown_em.F:637-688: VEGCAT / SOILCAT / IVGTYP / ISLTYP, LU_INDEX, check_consistency, check_consistency2
template <class T>
void Ndown<T>::land_and_consistency() {
  Grid2<T>& N = *n_;
  const int ide = N.ide, jde = N.jde;
  Fld<T>& vegcat = N.get("vegcat");
  Fld<T>& soilcat = N.get("soilcat");
  Fld<T>& ivgtyp = N.get("ivgtyp");
  Fld<T>& isltyp = N.get("isltyp");
  auto I = [](Fld<T>& f, int i, int j) -> int& { return f.iv[f.at(i, 1, j)]; };
  if (I(ivgtyp, 1, 1) > 0 && I(isltyp, 1, 1) > 0) {
    for (int j = 1; j <= jde - 1; ++j)
      for (int i = 1; i <= ide - 1; ++i) {
        vegcat(i, 1, j) = T(I(ivgtyp, i, j));
        soilcat(i, 1, j) = T(I(isltyp, i, j));
      }
  } else if (vegcat(1, 1, 1) > T(0.5) && soilcat(1, 1, 1) > T(0.5)) {
    for (int j = 1; j <= jde - 1; ++j)
      for (int i = 1; i <= ide - 1; ++i) {
        I(ivgtyp, i, j) = int(std::lround(vegcat(i, 1, j)));
        I(isltyp, i, j) = int(std::lround(soilcat(i, 1, j)));
      }
  } else {
    fail("the nest's land use from LANDUSEF / SOILCTOP (land_percentages) is not supported");
  }
  Fld<T>& lu_index = N.get("lu_index");
  for (int j = 1; j <= jde - 1; ++j)
    for (int i = 1; i <= ide - 1; ++i) lu_index(i, 1, j) = T(I(ivgtyp, i, j));
  const int iswater = nl2_.iswater;
  Fld<T>& landmask = N.get("landmask");
  // check_consistency (ndown_em.F:1450)
  for (int j = 1; j <= jde - 1; ++j)
    for (int i = 1; i <= ide - 1; ++i)
      if ((landmask(i, 1, j) < T(0.5) && I(ivgtyp, i, j) != iswater) ||
          (landmask(i, 1, j) > T(0.5) && I(ivgtyp, i, j) == iswater)) {
        std::printf("mismatch in landmask and veg type\n");
        landmask(i, 1, j) = T(0);
        I(ivgtyp, i, j) = 16;
        I(isltyp, i, j) = 14;
      }
  // check_consistency2 (ndown_em.F:1497); flag_sst of module_optional_input is 0 in ndown
  Fld<T>& tmn = N.get("tmn");
  Fld<T>& tsk = N.get("tsk");
  Fld<T>& sst = N.get("sst");
  Fld<T>& xland = N.get("xland");
  Fld<T>& tslb = N.get("tslb");
  Fld<T>& smois = N.get("smois");
  Fld<T>& sh2o = N.get("sh2o");
  const int nsl = tslb.nz;
  const int flag_sst = 0;
  const int lsm = o_.sf_surface_physics;
  if (lsm == 1 || lsm == 2 || lsm == 3)
    for (int j = 1; j <= jde - 1; ++j)
      for (int i = 1; i <= ide - 1; ++i) {
        if (landmask(i, 1, j) < T(0.5) && flag_sst == 1) {
          tmn(i, 1, j) = sst(i, 1, j);
          tsk(i, 1, j) = sst(i, 1, j);
        } else if (landmask(i, 1, j) < T(0.5)) {
          tmn(i, 1, j) = tsk(i, 1, j);
        }
      }
  auto ok = [](T x) { return x > T(170.) && x < T(400.); };
  for (int j = 1; j <= jde - 1; ++j)
    for (int i = 1; i <= ide - 1; ++i)
      if (tsk(i, 1, j) < T(170) || tsk(i, 1, j) > T(400.)) {
        if (ok(tmn(i, 1, j))) tsk(i, 1, j) = tmn(i, 1, j);
        else if (ok(sst(i, 1, j))) tsk(i, 1, j) = sst(i, 1, j);
        else fail("TSK unreasonable");
      }
  for (int j = 1; j <= jde - 1; ++j)
    for (int i = 1; i <= ide - 1; ++i)
      if ((tmn(i, 1, j) < T(170.) || tmn(i, 1, j) > T(400.)) && landmask(i, 1, j) > T(0.5)) {
        if (ok(tsk(i, 1, j))) tmn(i, 1, j) = tsk(i, 1, j);
        else if (ok(sst(i, 1, j))) tmn(i, 1, j) = sst(i, 1, j);
        else fail("TMN unreasonable");
      }
  for (int j = 1; j <= jde - 1; ++j)
    for (int i = 1; i <= ide - 1; ++i)
      if ((tslb(i, 1, j) < T(170.) || tslb(i, 1, j) > T(400.)) && landmask(i, 1, j) > T(0.5)) {
        for (int l = 1; l <= nsl; ++l) sh2o(i, l, j) = T(0.0);
        for (int l = 1; l <= nsl; ++l) smois(i, l, j) = T(0.3);
        T v;
        if (ok(tsk(i, 1, j))) v = tsk(i, 1, j);
        else if (ok(sst(i, 1, j))) v = sst(i, 1, j);
        else if (ok(tmn(i, 1, j))) v = tmn(i, 1, j);
        else fail("TSLB unreasonable");
        for (int l = 1; l <= nsl; ++l) tslb(i, l, j) = v;
      }
  for (int j = 1; j <= jde - 1; ++j)
    for (int i = 1; i <= ide - 1; ++i)
      if ((landmask(i, 1, j) < T(0.5) && (I(ivgtyp, i, j) != iswater || I(isltyp, i, j) != 14)) ||
          (landmask(i, 1, j) > T(0.5) && (I(ivgtyp, i, j) == iswater || I(isltyp, i, j) == 14))) {
        if (tslb(i, 1, j) > T(1.)) {
          I(ivgtyp, i, j) = 5;
          I(isltyp, i, j) = 8;
          landmask(i, 1, j) = T(1);
          xland(i, 1, j) = T(1);
        } else if (sst(i, 1, j) > T(1.)) {
          I(ivgtyp, i, j) = iswater;
          I(isltyp, i, j) = 14;
          landmask(i, 1, j) = T(0);
          xland(i, 1, j) = T(2);
        } else {
          fail("mismatch_landmask_ivgtyp");
        }
      }
}

// dyn_em/module_initialize_real.F:4990 rebalance (one patch: its..ite = 1..ide, jts..jte = 1..jde)
template <class T>
void Ndown<T>::rebalance() {
  using C = Const<T>;
  Grid2<T>& N = *n_;
  const int ide = N.ide, jde = N.jde, kde = N.kde, kte = kde;
  const T g = C::g, r_d = C::r_d, cp = C::cp, t0 = C::t0, p1000mb = C::p1000mb, cvpm = C::cvpm, rvovrd = C::rvovrd;
  Fld<T>& ph0 = N.get("ph0");
  Fld<T>& ph_2 = N.get("ph_2");
  Fld<T>& ht_fine = N.get("ht_fine");
  Fld<T>& ht = N.get("ht");
  Fld<T>& pb = N.get("pb");
  Fld<T>& t_init = N.get("t_init");
  Fld<T>& alb = N.get("alb");
  Fld<T>& mub = N.get("mub");
  Fld<T>& mu_2 = N.get("mu_2");
  Fld<T>& phb = N.get("phb");
  Fld<T>& t_2 = N.get("t_2");
  Fld<T>& p = N.get("p");
  Fld<T>& alt = N.get("alt");
  Fld<T>& al = N.get("al");
  Fld<T>& p_hyd = N.get("p_hyd");
  Fld<T>& psfc = N.get("psfc");
  Fld<T>& qv = N.get("moist:qv");
  Fld<T>& c1h = N.get("c1h");
  Fld<T>& c2h = N.get("c2h");
  Fld<T>& c3h = N.get("c3h");
  Fld<T>& c4h = N.get("c4h");
  Fld<T>& c1f = N.get("c1f");
  Fld<T>& c2f = N.get("c2f");
  Fld<T>& c3f = N.get("c3f");
  Fld<T>& c4f = N.get("c4f");
  Fld<T>& dnw = N.get("dnw");
  Fld<T>& rdnw = N.get("rdnw");
  Fld<T>& rdn = N.get("rdn");
  const T p_top = N.get("p_top").s();
  for (int j = 1; j <= jde; ++j)
    for (int i = 1; i <= ide; ++i) {
      ph0(i, 1, j) = ht_fine(i, 1, j) * g;
      ph_2(i, 1, j) = T(0.);
    }
  T p00, t00, a, tiso, p_strat, a_strat;
  if (o_.use_baseparam_fr_nml) {
    fail("use_baseparam_fr_nml is not supported");
  } else {
    t00 = N.get("t00").s();
    p00 = N.get("p00").s();
    a = N.get("tlp").s();
    tiso = N.get("tiso").s();
    p_strat = N.get("p_strat").s();
    a_strat = N.get("tlp_strat").s();
    if (t00 < T(100.) || p00 < T(10000.))
      fail("did not find base state parameters in wrfout. Add use_baseparam_fr_nml = .t. in &dynamics and rerun");
  }
  if (o_.hypsometric_opt != 1 && o_.hypsometric_opt != 2) fail("hypsometric_opt should be 1 or 2");
  // t_init_int(i, k, j)
  std::vector<T> tii(std::size_t(ide + 1) * std::size_t(kde + 1) * std::size_t(jde + 1), T(0));
  auto TII = [&](int i, int k, int j) -> T& {
    return tii[(std::size_t(j) * std::size_t(kde + 1) + std::size_t(k)) * std::size_t(ide + 1) + std::size_t(i)];
  };
  const T rcp = r_d / cp;
  for (int j = 1; j <= std::min(jde, jde - 1); ++j)
    for (int i = 1; i <= std::min(ide, ide - 1); ++i) {
      const T ta = t00 / a;
      const T p_surf = p00 * std::exp(-ta + std::pow(ta * ta - T(2.) * g * ht_fine(i, 1, j) / a / r_d, T(0.5)));
      const T p_surf_int = p00 * std::exp(-ta + std::pow(ta * ta - T(2.) * g * ht(i, 1, j) / a / r_d, T(0.5)));
      for (int k = 1; k <= kte - 1; ++k) {
        pb(i, k, j) = c3h.z(k) * (p_surf - p_top) + c4h.z(k) + p_top;
        const T pb_int = c3h.z(k) * (p_surf_int - p_top) + c4h.z(k) + p_top;
        T temp = std::max(tiso, t00 + a * std::log(pb(i, k, j) / p00));
        if (pb(i, k, j) < p_strat) temp = tiso + a_strat * std::log(pb(i, k, j) / p_strat);
        t_init(i, k, j) = temp * std::pow(p00 / pb(i, k, j), rcp) - t0;
        T temp_int = std::max(tiso, t00 + a * std::log(pb_int / p00));
        if (pb_int < p_strat) temp_int = tiso + a_strat * std::log(pb_int / p_strat);
        TII(i, k, j) = temp_int * std::pow(p00 / pb_int, rcp) - t0;
        alb(i, k, j) = (r_d / p1000mb) * (t_init(i, k, j) + t0) * std::pow(pb(i, k, j) / p1000mb, cvpm);
      }
      mub(i, 1, j) = p_surf - p_top;
      phb(i, 1, j) = ht_fine(i, 1, j) * g;
      if (o_.hypsometric_opt == 1) {
        for (int kk = 2; kk <= kte; ++kk) {
          const int k = kk - 1;
          phb(i, kk, j) = phb(i, kk - 1, j) - dnw.z(kk - 1) * (c1h.z(k) * mub(i, 1, j) + c2h.z(k)) * alb(i, kk - 1, j);
        }
      } else {
        for (int k = 2; k <= kte; ++k) {
          const T pfu = c3f.z(k) * mub(i, 1, j) + c4f.z(k) + p_top;
          const T pfd = c3f.z(k - 1) * mub(i, 1, j) + c4f.z(k - 1) + p_top;
          const T phm = c3h.z(k - 1) * mub(i, 1, j) + c4h.z(k - 1) + p_top;
          phb(i, k, j) = phb(i, k - 1, j) + alb(i, k - 1, j) * phm * std::log(pfd / pfu);
        }
      }
    }
  for (int j = 1; j <= jde - 1; ++j)
    for (int i = 1; i <= ide - 1; ++i) ht(i, 1, j) = ht_fine(i, 1, j);
  for (int j = 1; j <= jde - 1; ++j)
    for (int i = 1; i <= ide - 1; ++i) {
      for (int k = 1; k <= kde - 1; ++k) t_2(i, k, j) = t_2(i, k, j) + (t_init(i, k, j) - TII(i, k, j));
      auto alt_of = [&](int kk) {
        const T qvf = T(1.) + rvovrd * qv(i, kk, j);
        if (o_.use_theta_m == 1)
          alt(i, kk, j) = (r_d / p1000mb) * (t_2(i, kk, j) + t0) * std::pow((p(i, kk, j) + pb(i, kk, j)) / p1000mb, cvpm);
        else
          alt(i, kk, j) =
              (r_d / p1000mb) * (t_2(i, kk, j) + t0) * qvf * std::pow((p(i, kk, j) + pb(i, kk, j)) / p1000mb, cvpm);
        al(i, kk, j) = alt(i, kk, j) - alb(i, kk, j);
        p_hyd(i, kk, j) = p(i, kk, j) + pb(i, kk, j);
      };
      {
        const int kk = kte - 1, k = kk + 1;
        T qvf1 = T(0.5) * (qv(i, kk, j) + qv(i, kk, j));
        const T qvf2 = T(1.) / (T(1.) + qvf1);
        qvf1 = qvf1 * qvf2;
        p(i, kk, j) = -T(0.5) * ((c1f.z(k) * mu_2(i, 1, j)) + qvf1 * (c1f.z(k) * mub(i, 1, j) + c2f.z(k))) / rdnw.z(kk) / qvf2;
        alt_of(kk);
      }
      for (int kk = kte - 2; kk >= 1; --kk) {
        const int k = kk + 1;
        T qvf1 = T(0.5) * (qv(i, kk, j) + qv(i, kk + 1, j));
        const T qvf2 = T(1.) / (T(1.) + qvf1);
        qvf1 = qvf1 * qvf2;
        p(i, kk, j) = p(i, kk + 1, j) -
                      ((c1f.z(k) * mu_2(i, 1, j)) + qvf1 * (c1f.z(k) * mub(i, 1, j) + c2f.z(k))) / qvf2 / rdn.z(kk + 1);
        alt_of(kk);
      }
      if (o_.hypsometric_opt == 1) {
        for (int kk = 2; kk <= kte; ++kk) {
          const int k = kk - 1;
          ph_2(i, kk, j) = ph_2(i, kk - 1, j) -
                           dnw.z(kk - 1) * (((c1h.z(k) * mub(i, 1, j) + c2h.z(k)) + (c1h.z(k) * mu_2(i, 1, j))) * al(i, kk - 1, j) +
                                            (c1h.z(k) * mu_2(i, 1, j)) * alb(i, kk - 1, j));
          ph0(i, kk, j) = ph_2(i, kk, j) + phb(i, kk, j);
        }
      } else {
        ph_2(i, 1, j) = phb(i, 1, j);
        for (int k = 2; k <= kte; ++k) {
          const T mt = mub(i, 1, j) + mu_2(i, 1, j);
          const T pfu = c3f.z(k) * mt + c4f.z(k) + p_top;
          const T pfd = c3f.z(k - 1) * mt + c4f.z(k - 1) + p_top;
          const T phm = c3h.z(k - 1) * mt + c4h.z(k - 1) + p_top;
          ph_2(i, k, j) = ph_2(i, k - 1, j) + alt(i, k - 1, j) * phm * std::log(pfd / pfu);
        }
        for (int k = 1; k <= kte; ++k) ph_2(i, k, j) = ph_2(i, k, j) - phb(i, k, j);
        for (int k = 1; k <= kte; ++k) ph0(i, k, j) = ph_2(i, k, j) + phb(i, k, j);
      }
      const T z0 = ph0(i, 1, j) / g;
      const T z1 = T(0.5) * (ph0(i, 1, j) + ph0(i, 2, j)) / g;
      const T z2 = T(0.5) * (ph0(i, 2, j) + ph0(i, 3, j)) / g;
      const T w1 = (z0 - z2) / (z1 - z2);
      const T w2 = T(1.) - w1;
      psfc(i, 1, j) = w1 * (p(i, 1, j) + pb(i, 1, j)) + w2 * (p(i, 2, j) + pb(i, 2, j));
    }
}

template <class T>
F3<T> Ndown<T>::as_f3(Fld<T>& x) const {
  F3<T> a(1, n_->ide, 1, x.nz, 1, n_->jde);
  for (int j = 1; j <= n_->jde; ++j)
    for (int k = 1; k <= x.nz; ++k)
      for (int i = 1; i <= n_->ide; ++i) a(i, k, j) = x(i, k, j);
  return a;
}
template <class T>
F2<T> Ndown<T>::as_f2(Fld<T>& x) const {
  F2<T> a(1, n_->ide, 1, n_->jde);
  for (int j = 1; j <= n_->jde; ++j)
    for (int i = 1; i <= n_->ide; ++i) a(i, j) = x(i, 1, j);
  return a;
}
template <class T>
F1<T> Ndown<T>::as_f1(Fld<T>& x) const {
  F1<T> a(1, x.nz);
  for (int k = 1; k <= x.nz; ++k) a(k) = x.z(k);
  return a;
}

// ndown_em.F:808-848: u, v, t, ph and every moist and scalar array coupled with the total dry mass (u, theta, h and the
// scalars with my, v with mx; 't' with c1f / c2f, as ndown passes them), mu
template <class T>
typename Ndown<T>::Coupled Ndown<T>::couple_all() {
  Grid2<T>& N = *n_;
  const Dims d = dims2();
  const F2<T> mu = as_f2(N.get("mu_2")), mub = as_f2(N.get("mub"));
  const F2<T> msfuy = as_f2(N.get("msfuy")), msfvx = as_f2(N.get("msfvx")), msfty = as_f2(N.get("msfty"));
  const F1<T> c1h = as_f1(N.get("c1h")), c2h = as_f1(N.get("c2h")), c1f = as_f1(N.get("c1f")), c2f = as_f1(N.get("c2f"));
  Coupled c;
  auto one = [&](const char* field, char name, const F2<T>& msf) {
    F3<T> r(1, d.ide, 1, d.kde, 1, d.jde);
    couple(mu, mub, r, as_f3(N.get(field)), name, msf, c1h, c2h, c1f, c2f, d);
    return r;
  };
  c.u = one("u_2", 'u', msfuy);
  c.v = one("v_2", 'v', msfvx);
  c.t = one("t_2", 't', msfty);
  c.ph = one("ph_2", 'h', msfty);
  for (const char* array : {"moist", "scalar"})
    for (const std::string& k : N.members(array)) c.q[k] = one(k.c_str(), 't', msfty);
  c.mu = F3<T>(1, d.ide, 1, 1, 1, d.jde);
  for (int j = 1; j <= d.jde; ++j)
    for (int i = 1; i <= d.ide; ++i) c.mu(i, 1, j) = mu(i, j);
  return c;
}

// the nest's global attributes (output_wrf of the nest's configuration)
template <class T>
wrf_io::DomainAtts nest_atts(const WrfConfig& c, int ide, int jde, int kde, const std::string& start,
                             int ipos, int jpos, int ratio, double dt) {
  wrf_io::DomainAtts a;
  a.title = " OUTPUT FROM NDOWN_EM V4.8.0 PREPROCESSOR";
  a.start_date = start;
  a.ide = ide; a.jde = jde; a.kde = kde;
  a.grid_id = 2; a.parent_id = 1; a.i_parent_start = ipos; a.j_parent_start = jpos; a.parent_grid_ratio = ratio;
  a.dt = dt;
  a.real_bytes = int(sizeof(T));
  (void)c;
  return a;
}

template <class T>
void Ndown<T>::write_input(const std::string& date) {
  Grid2<T>& N = *n_;
  const std::string path = out_ + "/wrfinput_d02";
  std::vector<OutVar> vars = sc_.input_vars(c2_, N.ide, N.jde, N.kde, int(sizeof(T)));
  NcOut nc(path, !c2_.logical("use_netcdf_classic"));
  wrf_io::define_stream_vars(nc, vars, int(sizeof(T)));
  const double dt = nest_dt();
  wrf_io::DomainAtts a = nest_atts<T>(c2_, N.ide, N.jde, N.kde, date, o_.i_parent_start, o_.j_parent_start, o_.ratio, dt);
  // the nest's configuration values (input_wrf of wrfndi_d02); ndown_em.F:770-794's wrf_put_dom_ti of the coarse
  // file's MAP_PROJ, CEN_LAT, ... ISWATER, GMT, JULYR, JULDAY after output_input do not change the file (WRF
  // reference base_NDN_r8)
  a.proj["CEN_LAT"] = nl2_.cen_lat; a.proj["CEN_LON"] = nl2_.cen_lon;
  a.proj["TRUELAT1"] = nl2_.truelat1; a.proj["TRUELAT2"] = nl2_.truelat2;
  a.proj["MOAD_CEN_LAT"] = nl2_.moad_cen_lat; a.proj["STAND_LON"] = nl2_.stand_lon;
  a.proj["POLE_LAT"] = nl2_.pole_lat; a.proj["POLE_LON"] = nl2_.pole_lon;
  a.map_proj = nl2_.map_proj;
  a.mminlu = nl2_.mminlu;
  a.num_land_cat = nl2_.num_land_cat;
  a.iswater = nl2_.iswater; a.islake = nl2_.islake; a.isice = nl2_.isice; a.isurban = nl2_.isurban;
  a.isoilwater = nl2_.isoilwater;
  a.have_julgmt = true;
  a.gmt = nl2_.gmt; a.julyr = nl2_.julyr; a.julday = nl2_.julday;
  a.unverified_options = unverified_atts_;
  wrf_io::write_global_atts(nc, c2_, a, wrf_io::Stream::input);
  nc.enddef();
  nc.put_text("Times", date);
  for (const OutVar& v : vars) {
    const std::string key = v.member ? v.var->varname + ":" + v.member->member : v.var->varname;
    Fld<T>* x = N.find(key);
    std::size_t n = 1;
    for (std::size_t l : v.dimlens) n *= l;
    if (!x || x->o.dimlens != v.dimlens) {  // a field of another memory order (EROD, FCX, GCX): WRF's initial 0
      if (v.type == 'i' || v.type == 'l') nc.put_int(v.name, std::vector<int>(n, 0));
      else if (v.type != 'c') nc.put(v.name, std::vector<double>(n, 0.0));
      continue;
    }
    if (x->integer) {
      std::vector<int> out(n, 0);
      each_file_point(*x, [&](std::size_t a2, std::size_t b) { out[a2] = x->iv[b]; });
      nc.put_int(v.name, out);
    } else {
      std::vector<double> out(n, 0.0);
      each_file_point(*x, [&](std::size_t a2, std::size_t b) { out[a2] = double(x->r[b]); });
      nc.put(v.name, out);
    }
  }
  std::cout << "cppwrf_ndown: wrote " << path << "\n";
}

template <class T>
void Ndown<T>::run() {
  // ndown_em.F checks
  if (c1_.integer("max_dom") != 2) fail("max_dom must be 2 (the coarse domain and the nest)");
  if (c1_.integer("io_form_auxinput2") == 0)
    fail("Please set io_form_auxinput2 in the time_control namelist record (probably to 2).");
  if (c1_.integer("vert_refine_fact") != 1)
    fail("vert_refine_fact " + std::to_string(c1_.integer("vert_refine_fact")) +
         " (vertical refinement of the nest) is not supported");
  for (int id = 1; id <= 2; ++id)
    for (const char* opt : {"vert_refine_method", "chem_opt", "tracer_opt"})
      if (c1_.integer(opt, id) != 0) fail(std::string(opt) + " is not supported");
  // the streams ndown reads and writes: NetCDF only (io_form 2), the formats of the files cppwrf_ndown reads and writes
  for (const char* opt : {"io_form_history", "io_form_input", "io_form_boundary", "io_form_auxinput2"})
    if (c1_.integer(opt) != 2) fail(std::string(opt) + " " + std::to_string(c1_.integer(opt)) + " is not supported (2, NetCDF)");
  if (c1_.integer("time_step_fract_den") <= 0) fail("time_step_fract_den must be > 0");
  // the one configuration checked against WRF ndown.exe (base_NDN_r8 / base_NDN_r4): the other values reach paths of
  // ndown_em.F (the mask kernels' even-ratio branch, rebalance's hypsometric_opt 1 and use_theta_m 0 forms, vert_cor
  // with hybrid_opt 0 / 1, check_consistency2's other land models, the lake mask kernel, the state and boundary
  // fields of other physics packages, other boundary and blending widths) no WRF reference has run: they are
  // unverified, refused unless &cppwrf allow_unverified = .true. (then one warning each), as the model and cppwrf_real
  // treat their unverified options
  std::vector<std::string> unverified, marks;
  auto verified = [&](const std::string& opt, int v, int ok) {
    if (v != ok) {
      unverified.push_back(opt + " " + std::to_string(v) + " (verified against WRF: " + opt + " = " +
                           std::to_string(ok) + ")");
      marks.push_back("ndown:" + opt + "=" + std::to_string(v) + ":unverified");
    }
  };
  verified("parent_grid_ratio", o_.ratio, 3);
  verified("hypsometric_opt", o_.hypsometric_opt, 2);
  verified("use_theta_m", o_.use_theta_m, 1);
  verified("hybrid_opt", o_.hybrid_opt, 2);
  verified("spec_bdy_width", o_.spec_bdy_width, 5);
  verified("blend_width", o_.blend_width, 5);
  verified("fractional_seaice", c1_.integer("fractional_seaice"), 0);
  for (int id = 1; id <= 2; ++id)
    for (const auto& [opt, ok] : std::vector<std::pair<const char*, int>>{
             {"sf_surface_physics", 2}, {"sf_lake_physics", 0}, {"sf_urban_physics", 0}, {"mp_physics", 6},
             {"cu_physics", 1}, {"bl_pbl_physics", 1}, {"sf_sfclay_physics", 1}, {"ra_lw_physics", 4},
             {"ra_sw_physics", 4}})
      verified(std::string(opt) + (id == 1 ? "" : "(2)"), c1_.integer(opt, id), ok);
  if (!unverified.empty()) {
    std::string a = nl_.raw("cppwrf", "allow_unverified").value_or("");
    for (char& ch : a) ch = char(std::tolower(static_cast<unsigned char>(ch)));
    a.erase(0, a.find_first_not_of(" \t"));
    a.erase(a.find_last_not_of(" \t") + 1);
    const bool allow = a == ".true." || a == "t" || a == ".t." || a == "true";
    std::string all;
    for (const std::string& u : unverified) {
      if (allow) std::cerr << "cppwrf_ndown: warning: " << u << " is not verified against WRF ndown.exe\n";
      all += (all.empty() ? "" : "; ") + u;
    }
    if (!allow)
      fail(all + ": not verified against WRF ndown.exe; &cppwrf allow_unverified = .true. in namelist.input runs it");
    // the files carry them, as the model's wrfout / wrfrst carry its unverified options
    for (const std::string& m : marks) unverified_atts_ += (unverified_atts_.empty() ? "" : ";") + m;
  }
  // iofields_filename (input_wrf / output_wrf: modify_io_masks of each domain's entry, looked up in the run
  // directory): WRF stops on a warning without ignore_iofields_warning; a file that changes the streams ndown reads or
  // writes (domain 1's history h:0 of the coarse wrfout, the nest's wrfinput i:0 and wrfndi i:2) is refused, the
  // other streams' masks do not reach ndown's files
  {
    WrfSchema io = sc_;
    wrf_io::apply_iofields_option(io, c1_, dir_, {0});
  }
  {
    WrfSchema io = sc_;
    wrf_io::apply_iofields_option(io, c2_, dir_, {25, 27});
  }
  if (o_.interval <= 0) fail("interval_seconds must be > 0");
  if (o_.end < o_.start) fail("the end date is before the start date");
  const long total = seconds_between(o_.end, o_.start);
  const int time_loop_max = int(total / o_.interval) + 1;
  // unix_ls ( 'wrfout' , 1 ): ls -1 wrfout*d01*
  for (const auto& e : std::filesystem::directory_iterator(dir_)) {
    const std::string n = e.path().filename().string();
    if (n.rfind("wrfout", 0) == 0 && n.find("d01", 6) != std::string::npos) files_.push_back(e.path().string());
  }
  std::sort(files_.begin(), files_.end());
  if (files_.empty()) fail("no coarse history file wrfout*d01* in " + dir_);
  cur_ = std::make_unique<NcIn>(files_[0]);
  file_times_ = cur_->times();
  p_ = std::make_unique<Grid2<T>>(sc_, c1_, o_.ide1, o_.jde1, o_.kde);
  const T frq = T(o_.interval);
  const int w = o_.spec_bdy_width;
  const Dims d = dims2();
  Coupled c1;
  struct BdySet {
    BdyVar<T> val, tend;
  };
  std::map<std::string, BdySet> b;  // by the boundary file's name
  auto bdy_name = [&](const std::string& key) -> std::string {
    if (key == "u") return "U";
    if (key == "v") return "V";
    if (key == "t") return "T";
    if (key == "ph") return "PH";
    if (key == "mu") return "MU";
    return n_->get(key).o.name;
  };
  auto each_coupled = [&](Coupled& c, auto fn) {
    fn(std::string("u"), 'U', c.u);
    fn(std::string("v"), 'V', c.v);
    fn(std::string("t"), 'T', c.t);
    fn(std::string("ph"), 'W', c.ph);
    for (auto& [k, f] : c.q) fn(k, 'T', f);
    fn(std::string("mu"), 'M', c.mu);
  };
  for (int loop = 1; loop <= time_loop_max; ++loop) {
    const std::string date = wrf_io::add_seconds(o_.start, long(loop - 1) * o_.interval);
    next_frame(date);
    {  // ndown_em.F:418-430: the coarse constants vertical_interp takes (the file's, before vert_cor)
      Grid2<T>& P = *p_;
      cf1_c_ = P.get("cf1").s(); cf2_c_ = P.get("cf2").s(); cf3_c_ = P.get("cf3").s();
      cfn_c_ = P.get("cfn").s(); cfn1_c_ = P.get("cfn1").s();
      for (auto [dst, k] : {std::pair<std::vector<T>*, const char*>{&c3h_c_, "c3h"}, {&c4h_c_, "c4h"},
                            {&c3f_c_, "c3f"}, {&c4f_c_, "c4f"}}) {
        dst->assign(std::size_t(o_.kde) + 1, T(0));
        for (int kk = 1; kk <= o_.kde; ++kk) (*dst)[std::size_t(kk)] = P.get(k).z(kk);
      }
    }
    vert_cor();
    if (loop == 1) {
      n_ = std::make_unique<Grid2<T>>(sc_, c2_, o_.ide2, o_.jde2, o_.kde);
      init_domain_constants();
    }
    Grid2<T>& N = *n_;
    med_interp_domain();
    vertical_interp();
    N.get("ht_int").r = N.get("ht").r;
    if (loop == 1) {
      // copy_3d_field: ht_fine = the interpolated terrain
      {
        Fld<T>& hf = N.get("ht_fine");
        Fld<T>& h = N.get("ht");
        for (int j = 1; j <= N.jde - 1; ++j)
          for (int i = 1; i <= N.ide - 1; ++i) hf(i, 1, j) = h(i, 1, j);
      }
      {  // input_auxinput2 of wrfndi_d02 (its frame of this date)
        NcIn ndi(dir_ + "/wrfndi_d02");
        const std::vector<std::string> t = ndi.times();
        const auto it = std::find(t.begin(), t.end(), date);
        if (it == t.end()) fail("Could not find matching time in input file wrfndi_d02 (" + date + ")");
        if (read_stream(N, ndi, std::size_t(it - t.begin()), 27) == 0) fail("wrfndi_d02 holds no auxinput2 field");
        read_nl(ndi, nl2_);
        int ip = 0, jp = 0;
        if (!ndi.att_int("I_PARENT_START", ip) || !ndi.att_int("J_PARENT_START", jp) || ip != o_.i_parent_start ||
            jp != o_.j_parent_start)
          fail("Nest start locations do not match: namelist.input vs gridded input file (wrfndi_d02)");
      }
      N.get("ht_input").r = N.get("ht").r;
      {  // blend_terrain(ht_fine, ht): spec_bdy_width and blend_width of domain 1
        Fld<T>& tint = N.get("ht_fine");
        Fld<T>& tin = N.get("ht");
        const int sbw = o_.spec_bdy_width, bw = o_.blend_width, ide = N.ide, jde = N.jde;
        const T r_blend_zones = T(1.) / T(bw + 1);
        std::vector<T> tmp(tin.r);
        for (int j = 1; j <= jde - 1; ++j)
          for (int i = 1; i <= ide - 1; ++i) {
            T& v = tmp[tin.at(i, 1, j)];
            for (int bc = bw; bc >= 1; --bc)
              if (i == sbw + bc || j == sbw + bc || i == ide - sbw - bc || j == jde - sbw - bc)
                v = (T(bc) * tin(i, 1, j) + T(bw + 1 - bc) * tint(i, 1, j)) * r_blend_zones;
            if (i <= sbw || j <= sbw || i >= ide - sbw || j >= jde - sbw) v = tint(i, 1, j);
          }
        for (int j = 1; j <= jde - 1; ++j)
          for (int i = 1; i <= ide - 1; ++i) tin(i, 1, j) = tmp[tin.at(i, 1, j)];
      }
      N.get("ht_input").r = N.get("ht").r;
      N.get("ht_int").r = N.get("ht_fine").r;
      land_and_consistency();
    }
    N.get("ht_fine").r = N.get("ht_input").r;
    N.get("ht").r = N.get("ht_int").r;
    rebalance();
    if (loop == 1) {
      write_input(date);
      c1 = couple_all();
      each_coupled(c1, [&](const std::string& k, char st, F3<T>& f) {
        BdySet& s = b[bdy_name(k)];
        const int k1 = st == 'M' ? 1 : d.kde;
        s.val.alloc(d, 1, k1, w);
        s.tend.alloc(d, 1, k1, w);
        stuff(s.val, st, w, 1, k1, d, [&](int i, int kk, int j) { return f(i, kk, j); });
      });
    } else {
      Coupled c2 = couple_all();
      each_coupled(c2, [&](const std::string& k, char st, F3<T>& f2) {
        BdySet& s = b.at(bdy_name(k));
        const int k1 = st == 'M' ? 1 : d.kde;
        F3<T>* f1 = nullptr;
        if (k == "u") f1 = &c1.u; else if (k == "v") f1 = &c1.v; else if (k == "t") f1 = &c1.t;
        else if (k == "ph") f1 = &c1.ph; else if (k == "mu") f1 = &c1.mu; else f1 = &c1.q.at(k);
        stuff(s.tend, st, w, 1, k1, d, [&](int i, int kk, int j) { return (f2(i, kk, j) - (*f1)(i, kk, j)) / frq; });
      });
      const std::string this_date = wrf_io::add_seconds(o_.start, long(loop - 2) * o_.interval);
      if (loop == 2) {
        const double dt = nest_dt();
        wrf_io::DomainAtts a =
            nest_atts<T>(c2_, N.ide, N.jde, N.kde, o_.start, o_.i_parent_start, o_.j_parent_start, o_.ratio, dt);
        // config_flags of the nest after input_history of the coarse file at this time: its CEN_LAT ... ISWATER
        // (ndown_em.F:411 passes the nest's config_flags; output_boundary writes them)
        const Nl& q = nl1_;
        a.proj["CEN_LAT"] = q.cen_lat; a.proj["CEN_LON"] = q.cen_lon;
        a.proj["TRUELAT1"] = q.truelat1; a.proj["TRUELAT2"] = q.truelat2;
        a.proj["MOAD_CEN_LAT"] = q.moad_cen_lat; a.proj["STAND_LON"] = q.stand_lon;
        a.proj["POLE_LAT"] = q.pole_lat; a.proj["POLE_LON"] = q.pole_lon;
        a.map_proj = q.map_proj;
        a.mminlu = nl2_.mminlu;
        a.num_land_cat = nl2_.num_land_cat;
        a.iswater = q.iswater; a.islake = q.islake; a.isice = q.isice; a.isurban = q.isurban;
        a.isoilwater = q.isoilwater;
        // ndown_em.F:1080-1105: GMT, JULYR, JULDAY of the first record's date, put before its output_boundary: ahead
        // of output_wrf's attributes; the later records' puts and BDYFRQ (after the first record) do not change the
        // file (WRF reference base_NDN_r8)
        auto first = [&](NcOut& o) {
          int jy, jd;
          double gm;
          wrf_io::julgmt(this_date, jy, jd, gm, int(sizeof(T)));
          if (sizeof(T) == 8) o.att_d("GMT", gm); else o.att_f("GMT", float(gm));
          o.att("JULYR", jy);
          o.att("JULDAY", jd);
        };
        a.unverified_options = unverified_atts_;
        bdy_ = std::make_unique<WrfBdyWriter<T>>(out_ + "/wrfbdy_d02", d, a, sc_, c2_, w, first);
      }
      std::map<std::string, typename WrfBdyWriter<T>::Vars> vars;
      for (auto& [name, s] : b) vars[name] = {&s.val, &s.tend};
      bdy_->write(std::size_t(loop - 2), this_date, date, vars);
      if (loop < time_loop_max) {
        c1 = std::move(c2);
        each_coupled(c1, [&](const std::string& k, char st, F3<T>& f) {
          BdySet& s = b.at(bdy_name(k));
          const int k1 = st == 'M' ? 1 : d.kde;
          stuff(s.val, st, w, 1, k1, d, [&](int i, int kk, int j) { return f(i, kk, j); });
        });
      }
    }
  }
  if (bdy_) std::cout << "cppwrf_ndown: wrote " << out_ << "/wrfbdy_d02 (" << time_loop_max - 1 << " times)\n";
  std::cout << "cppwrf_ndown: SUCCESS COMPLETE NDOWN_EM INIT\n";
}

}  // namespace cppwrf::init_real::ndown

int main(int argc, char** argv) {
  using namespace cppwrf::init_real;
  std::string nml, dir = ".", out_dir = ".", prec = "double";
  std::string schema = cppwrf::data_dir() + "/wrf_schema/wrf-4.8.0.tsv";
  std::string table = cppwrf::data_dir() + "/wrf_schema/nest_interpdown-4.8.0.tsv";
  for (int a = 1; a < argc; ++a) {
    const std::string s = argv[a];
    auto next = [&]() -> std::string {
      if (a + 1 >= argc) throw std::runtime_error("missing value for " + s);
      return argv[++a];
    };
    try {
      if (s == "--namelist") nml = next();
      else if (s == "--dir") dir = next();
      else if (s == "--out-dir") out_dir = next();
      else if (s == "--precision") prec = next();
      else if (s == "--schema") schema = next();
      else {
        std::cerr << "usage: cppwrf_ndown [--namelist f] [--dir run_dir] [--out-dir d] [--precision double|float]\n";
        return 2;
      }
    } catch (const std::exception& e) {
      std::cerr << "cppwrf_ndown: " << e.what() << "\n";
      return 2;
    }
  }
  if (nml.empty()) nml = dir + "/namelist.input";
  if (prec != "double" && prec != "float") {
    std::cerr << "cppwrf_ndown: --precision double or float\n";
    return 2;
  }
  try {
    const Namelist nl = Namelist::read(nml);
    const WrfSchema sc = WrfSchema::load(schema);
    if (prec == "float") {
      ndown::Ndown<float> n(sc, nl, dir, out_dir, table);
      n.run();
    } else {
      ndown::Ndown<double> n(sc, nl, dir, out_dir, table);
      n.run();
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "cppwrf_ndown: " << e.what() << "\n";
    return 1;
  }
}
