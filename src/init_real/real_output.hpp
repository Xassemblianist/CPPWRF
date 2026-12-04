// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// wrfinput_d01 / wrfbdy_d01 writers (WRF names, dimensions and per-variable attributes).
#include <algorithm>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include <string>

#include "init_real/met_em.hpp"
#include "init_real/nc_order.hpp"
#include "init_real/wrf_io_names.hpp"
#include "wrf_io/global_atts.hpp"
#include "wrf_io/stream_file.hpp"
#include "init_real/real_bdy.hpp"
#include "init_real/real_domain.hpp"
#include "init_real/real_values.hpp"

namespace cppwrf::init_real {

// The grid values of WRF's output_wrf global attributes.
template <typename T>
wrf_io::DomainAtts domain_atts(const WrfConfig& c, const MetEm& m, const RealDomain<T>& dm,
                               const std::string& start_date) {
  wrf_io::DomainAtts d;
  d.title = " OUTPUT FROM CPPWRF REAL V4.8.0 PREPROCESSOR";
  d.start_date = start_date;
  d.ide = dm.d.ide; d.jde = dm.d.jde; d.kde = dm.d.kde;
  d.grid_id = dm.o.dom; d.parent_id = dm.o.parent_id; d.i_parent_start = dm.o.i_parent_start;
  d.j_parent_start = dm.o.j_parent_start; d.parent_grid_ratio = dm.o.parent_grid_ratio;
  // grid%dt: time_step divided by the parent time-step ratios down to this domain
  d.dt = c.num("time_step", 1) + c.num("time_step_fract_num", 1) / std::max(1.0, c.num("time_step_fract_den", 1));
  for (int id = dm.o.dom; id > 1; id = c.integer("parent_id", id)) d.dt = d.dt / c.num("parent_time_step_ratio", id);
  // the projection comes from the metgrid input (float attributes there)
  for (const char* a : {"CEN_LAT", "CEN_LON", "TRUELAT1", "TRUELAT2", "MOAD_CEN_LAT", "STAND_LON", "POLE_LAT", "POLE_LON"})
    d.proj[a] = double(float(m.att_real(a)));
  d.map_proj = m.att_int("MAP_PROJ");
  d.mminlu = dm.mminlu;
  d.num_land_cat = m.att_int("NUM_LAND_CAT"); d.iswater = dm.iswater; d.islake = dm.islake;
  d.isice = dm.isice; d.isurban = dm.isurban; d.isoilwater = dm.isoilwater;
  d.real_bytes = int(sizeof(T));
  return d;
}

// auxinput1 fields that real.exe copies from met_em into wrfinput (and UOCE / VOCE into wrflowinp) unchanged: no
// grid%<name> statement in module_initialize_real.F or real_em.F (LAKE_DEPTH: only with sf_lake_physics = 1,
// FRC_URB2D: only with sf_urban_physics > 0, both refused). Registry DataNames (Registry.EM_COMMON,
// registry.noahmp).
inline bool pass_through(const MetEm& m, const OutVar& v, std::vector<double>& out) {
  static const std::set<std::string> kPassThrough = {
      "LAKE_DEPTH", "FRC_URB2D", "ELVMAX", "EROD", "TOPOSLPX", "TOPOSLPY", "UOCE", "VOCE", "H0ML", "TMOML",
      "VARLS", "CONLS", "OA1LS", "OA2LS", "OA3LS", "OA4LS", "OL1LS", "OL2LS", "OL3LS", "OL4LS",
      "VARSS", "CONSS", "OA1SS", "OA2SS", "OA3SS", "OA4SS", "OL1SS", "OL2SS", "OL3SS", "OL4SS",
      "FDEPTH", "EQZWT", "RECHCLIM", "RIVERBED", "SOILCOMP", "SOILCL1", "SOILCL2", "SOILCL3", "SOILCL4",
      "CROPTYPE", "PLANTING", "HARVEST", "SEASON_GDD", "TD_FRACTION", "IRFRACT", "SIFRACT", "MIFRACT", "FIFRACT",
      "IRRIGATION", "PCT_PFT", "IMPERV", "CANFRA", "Z0_URB2D", "LF_URB2D_S", "AHE"};
  if (!kPassThrough.count(v.name) || !m.has(v.name)) return false;
  const MetVar& mv = m.var(v.name);
  std::size_t n = 1;
  for (std::size_t l : v.dimlens) n *= l;
  if (mv.v.size() != n)
    throw std::runtime_error("real: met_em field " + v.name + " does not have the shape of its wrfinput variable");
  out = mv.v;
  return true;
}

// Global attributes of WRF's output_wrf (switch input_only / boundary_only), in WRF's order.
template <typename T>
void write_global_atts(NcOut& nc, const WrfConfig& c, const MetEm& m, const RealDomain<T>& dm,
                       const std::string& start_date, bool input) {
  wrf_io::write_global_atts(nc, c, domain_atts(c, m, dm, start_date),
                            input ? wrf_io::Stream::input : wrf_io::Stream::boundary);
}

// wrfinput_d01: every variable of WRF's input stream for this configuration (tools/wrf_schema), with the
// fields real.exe computes and WRF's initial value 0 elsewhere.
template <typename T>
void write_wrfinput(const RealDomain<T>& dm, const MetEm& m, const WrfSchema& sc, const WrfConfig& c,
                    const std::string& path, const std::string& date) {
  const int ide = dm.d.ide, jde = dm.d.jde, kde = dm.d.kde;
  std::vector<OutVar> vars = sc.input_vars(c, ide, jde, kde, int(sizeof(T)));
  NcOut nc(path, !c.logical("use_netcdf_classic"));
  wrf_io::define_stream_vars(nc, vars, int(sizeof(T)));
  write_global_atts(nc, c, m, dm, date, true);
  nc.enddef();
  nc.put_text("Times", date);
  const auto values = wrfinput_values(dm, m);
  for (const OutVar& v : vars) {
    std::size_t n = 1;
    for (std::size_t l : v.dimlens) n *= l;
    std::vector<double> data(n, 0.0);
    auto it = values.find(v.name);
    if (it != values.end()) {
      data = it->second(v);
      if (data.size() != n) throw std::runtime_error("wrfinput: size mismatch for " + v.name);
    } else if (pass_through(m, v, data)) {
    } else if (m.has(v.name) && ((v.var ? v.var->s1 : v.member ? v.member->s1 : 0u) >> 26 & 1u)) {
      // an auxinput1 (i1) field of wrfinput: real.exe reads it from met_em and writes it (input_wrf / output_wrf);
      // cppwrf_real would write zeros (ELVMAX, the GSL drag fields, Noah-MP's FDEPTH ... SOILCOMP, H0ML, ...)
      throw std::runtime_error("real: met_em field " + v.name + " (copied into wrfinput by real.exe) is not ported");
    }
    if (v.type == 'i' || v.type == 'l') nc.put_int(v.name, std::vector<int>(data.begin(), data.end()));
    else nc.put(v.name, data);
  }
}

// wrflowinp_d0N (sst_update = 1): the auxinput4 stream (SST, SEAICE, VEGFRA, ALBBCK, LAI, UOCE, VOCE) of
// every input time, one record each, values as in wrfinput
template <typename T>
class WrfLowinpWriter {
 public:
  WrfLowinpWriter(const std::string& path, const RealDomain<T>& dm, const MetEm& m, const WrfSchema& sc,
                  const WrfConfig& c, const std::string& start_date)
      : f_(path, sc.stream_vars(c, dm.d.ide, dm.d.jde, dm.d.kde, int(sizeof(T)), 0, 29), c,
           domain_atts(c, m, dm, start_date), wrf_io::Stream::auxinput, !c.logical("use_netcdf_classic")) {}
  void write(const RealDomain<T>& dm, const MetEm& m, const std::string& date) {
    const auto values = wrfinput_values(dm, m);
    f_.write(date, [&](const OutVar& v, std::vector<double>& out) {
      auto it = values.find(v.name);
      if (it == values.end()) return pass_through(m, v, out);
      out = it->second(v);
      return true;
    });
  }

 private:
  wrf_io::StreamFile f_;
};

// wrffdda_d0N (grid_fdda >= 1): the auxinput10 stream, one record per input time after the first (real_em.F
// assemble_output: Times = the previous time; the analyses of that time (*_NDG_OLD) and of this time (*_NDG_NEW):
// u_2, v_2, th_phy_m_t0, QV, ph_2 on the mass dimensions and mu_2)
template <typename T>
class WrfFddaWriter {
 public:
  struct Analysis {
    F3<T> u, v, t, q, ph;
    F2<T> mu;
    explicit Analysis(const RealDomain<T>& dm)
        : u(dm.u_2), v(dm.v_2), t(dm.th_phy_m_t0), q(dm.qv), ph(dm.ph_2), mu(dm.mu_2) {}
  };
  WrfFddaWriter(const std::string& path, const RealDomain<T>& dm, const MetEm& m, const WrfSchema& sc,
                const WrfConfig& c, const std::string& start_date)
      : f_(path, sc.stream_vars(c, dm.d.ide, dm.d.jde, dm.d.kde, int(sizeof(T)), 1, 4), c,
           domain_atts(c, m, dm, start_date), wrf_io::Stream::auxinput10, !c.logical("use_netcdf_classic")) {}
  void write(const std::string& date, const Analysis& old, const Analysis& nw) {
    f_.write(date, [&](const OutVar& v, std::vector<double>& out) {
      const std::string& n = v.name;
      const std::size_t u = n.rfind("_NDG_");
      if (u == std::string::npos) return false;
      const Analysis& a = n.compare(u, 8, "_NDG_OLD") == 0 ? old : nw;
      const std::string f = n.substr(0, u);
      if (f == "MU") {  // fdda2d (XZY, Z = one_stag): NetCDF (one_stag = 1, south_north, west_east)
        out = nc_order(a.mu, int(v.dimlens[2]), int(v.dimlens[1]));
        return true;
      }
      const F3<T>* x = f == "U" ? &a.u : f == "V" ? &a.v : f == "T" ? &a.t : f == "Q" ? &a.q : f == "PH" ? &a.ph : nullptr;
      if (!x) return false;
      out = nc_order(*x, int(v.dimlens[2]), int(v.dimlens[0]), int(v.dimlens[1]));
      return true;
    });
  }

 private:
  wrf_io::StreamFile f_;
};

}  // namespace cppwrf::init_real

namespace cppwrf::init_real {

// wrfbdy_d01: one record per boundary interval (values at the start time of the interval and
// tendencies over it).
template <typename T>
class WrfBdyWriter {
 public:
  struct Vars {  // values and tendencies of one field
    const BdyVar<T>* val;
    const BdyVar<T>* tend;
  };
  WrfBdyWriter(const std::string& path, const RealDomain<T>& dm, const MetEm& m, const WrfSchema& sc,
               const WrfConfig& c, const std::string& start_date, int w)
      : WrfBdyWriter(path, dm.d, domain_atts(c, m, dm, start_date), sc, c, w) {}
  // the grid's dimensions d and its global attributes `atts` (ndown: the nest's); `first` writes global attributes
  // ahead of output_wrf's (ndown's GMT / JULYR / JULDAY)
  WrfBdyWriter(const std::string& path, const Dims& d, const wrf_io::DomainAtts& atts, const WrfSchema& sc,
               const WrfConfig& c, int w, const std::function<void(NcOut&)>& first = {})
      : nc_(path, !c.logical("use_netcdf_classic")), d_(d), w_(w) {
    const int nx = d_.ide - 1, ny = d_.jde - 1, nz = d_.kde - 1;
    nc_.dim("Time", 0);
    nc_.dim("DateStrLen", 19);
    nc_.dim("south_north", std::size_t(ny));
    nc_.dim("bottom_top", std::size_t(nz));
    nc_.dim("bdy_width", std::size_t(w));
    nc_.dim("west_east_stag", std::size_t(nx + 1));
    nc_.dim("south_north_stag", std::size_t(ny + 1));
    nc_.dim("west_east", std::size_t(nx));
    nc_.dim("bottom_top_stag", std::size_t(nz + 1));
    nc_.var("Times", 'c', {"Time", "DateStrLen"}, {}, 0);
    nc_.var("md___thisbdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_", 'c', {"Time", "DateStrLen"}, {}, 0);
    nc_.var("md___nextbdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_", 'c', {"Time", "DateStrLen"}, {}, 0);
    // share/wrf_bdyout: U V W PH T MU, the moist and scalar members with boundary data, HT_SHAD, PC
    auto state = [&](const char* name, const char* varname, const char* kdim, const char* xdim, const char* ydim) {
      const SchemaVar* v = sc.find(varname);
      if (!v) throw std::runtime_error(std::string("wrfbdy: no schema entry for ") + varname);
      specs_.push_back({name, kdim, xdim, ydim, v->desc_full, v->units, v->stagger, ""});
    };
    state("U", "u_2", "bottom_top", "south_north", "west_east_stag");
    state("V", "v_2", "bottom_top", "south_north_stag", "west_east");
    state("W", "w_2", "bottom_top_stag", "south_north", "west_east");
    state("PH", "ph_2", "bottom_top_stag", "south_north", "west_east");
    state("T", "t_2", "bottom_top", "south_north", "west_east");
    state("MU", "mu_2", nullptr, "south_north", "west_east");
    for (const char* array : {"moist", "scalar"})
      for (const SchemaMember* mb : sc.boundary_members(array, c))
        specs_.push_back({mb->dname, "bottom_top", "south_north", "west_east", mb->desc, mb->units, "", array});
    state("HT_SHAD", "ht_shad", nullptr, "south_north", "west_east");
    state("PC", "pc_2", nullptr, "south_north", "west_east");
    const char ft = sizeof(T) == 8 ? 'd' : 'f';
    const int fieldtype = sizeof(T) == 8 ? 105 : 104;
    // write order: a state variable's 8 arrays together; for a 4-D array all members' values, then
    // all members' tendencies
    for (std::size_t k = 0; k < specs_.size();) {
      if (specs_[k].state()) {
        for (int sd = 0; sd < 8; ++sd) order_.push_back({k, sd});
        ++k;
      } else {
        std::size_t e = k;
        while (e < specs_.size() && specs_[e].array == specs_[k].array) ++e;
        for (int t = 0; t < 2; ++t)
          for (std::size_t q = k; q < e; ++q)
            for (int sd = 0; sd < 4; ++sd) order_.push_back({q, t * 4 + sd});
        k = e;
      }
    }
    static const char* sides[8] = {"BXS", "BXE", "BYS", "BYE", "BTXS", "BTXE", "BTYS", "BTYE"};
    for (auto [k, sdi] : order_) {
      const Spec& s = specs_[k];
      {
        const char* side = sides[sdi];
        const bool tend = side[1] == 'T';
        const char* sd = side + (tend ? 2 : 1);  // XS, XE, YS, YE
        std::vector<std::string> dims = {"Time", "bdy_width"};
        if (s.kdim) dims.push_back(s.kdim);
        dims.push_back(sd[0] == 'X' ? s.xdim : s.ydim);
        std::string mo = std::string(sd) + (s.kdim ? "Z" : " ");
        std::string desc = s.state() ? (tend ? "bdy tend " : "bdy ") + s.desc : s.desc;
        std::string units = s.state() && tend ? "(" + s.units + ")/dt" : s.units;
        nc_.var(s.name + "_" + side, ft, dims,
                {{"MemoryOrder", mo}, {"description", desc}, {"units", units}, {"stagger", s.stagger}}, fieldtype);
      }
    }
    if (first) first(nc_);
    wrf_io::write_global_atts(nc_, c, atts, wrf_io::Stream::boundary);
    nc_.enddef();
  }

  void write(std::size_t rec, const std::string& this_date, const std::string& next_date,
             const std::map<std::string, Vars>& v) {
    nc_.put_text("Times", this_date, rec);
    nc_.put_text("md___thisbdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_", this_date, rec);
    nc_.put_text("md___nextbdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_", next_date, rec);
    const int nx = d_.ide - 1, ny = d_.jde - 1, nz = d_.kde - 1;
    for (auto [k, sdi] : order_) {
      const Spec& s = specs_[k];
      const int nk = s.kdim == nullptr ? 1 : (std::string(s.kdim) == "bottom_top_stag" ? nz + 1 : nz);
      const int nxs = std::string(s.xdim) == "south_north_stag" ? ny + 1 : ny;  // length along a west/east side
      const int nys = std::string(s.ydim) == "west_east_stag" ? nx + 1 : nx;
      auto it = v.find(s.name);
      {
        const int t = sdi / 4, sd = sdi % 4;
        {
          static const char* names[2][4] = {{"BXS", "BXE", "BYS", "BYE"}, {"BTXS", "BTXE", "BTYS", "BTYE"}};
          const int n = sd < 2 ? nxs : nys;
          std::vector<double> out(static_cast<std::size_t>(w_) * nk * n, 0.0);
          if (it != v.end()) {
            const BdyVar<T>* b = t == 0 ? it->second.val : it->second.tend;
            const F3<T>& a = sd == 0 ? b->xs : sd == 1 ? b->xe : sd == 2 ? b->ys : b->ye;
            const int k0 = a.klo();
            for (int ww = 1; ww <= w_; ++ww)
              for (int kk = 0; kk < nk; ++kk)
                for (int p = 1; p <= n; ++p)
                  out[(std::size_t(ww - 1) * nk + kk) * n + (p - 1)] = double(a(p, k0 + kk, ww));
          }
          nc_.put(s.name + "_" + names[t][sd], out, rec);
        }
      }
    }
  }

 private:
  struct Spec {
    std::string name;
    const char* kdim;  // nullptr: 2-D
    const char* xdim;  // dimension along the west/east sides
    const char* ydim;  // dimension along the south/north sides
    std::string desc, units, stagger;
    std::string array;  // 4-D array of a member; empty for a state variable (bdy/bdy tend descriptions)
    bool state() const { return array.empty(); }
  };
  std::vector<Spec> specs_;
  std::vector<std::pair<std::size_t, int>> order_;  // (spec, side 0..7)
  NcOut nc_;
  Dims d_;
  int w_;
};

}  // namespace cppwrf::init_real
