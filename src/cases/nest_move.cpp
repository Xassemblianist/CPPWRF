// SPDX-License-Identifier: GPL-3.0-or-later
#include "cases/nest_move.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <cstring>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <type_traits>

#include "cases/nest_from_parent.hpp"
#include "core/backend.hpp"
#include "core/data_dir.hpp"
#include "core/strings.hpp"
#include "core/tiles.hpp"
#include "dyn/state.hpp"
#include "nest/nest_move.hpp"
#include "nest/vortex_center.hpp"
#include "wrf_io/global_atts.hpp"
#include "phys/driver/suite.hpp"

#ifdef CPPWRF_HAVE_NETCDF
#include <netcdf.h>

#include "cases/wrf_history.hpp"
#endif

namespace cppwrf::cases::nestmove {

namespace {

// ---------------------------------------------------------------- the field tracker (tile::track)
thread_local FieldRegistry* g_cur = nullptr;
thread_local const tile::Track* g_prev = nullptr;

std::vector<FieldRegistry*>& registries() {
  static std::vector<FieldRegistry*> r;
  return r;
}

// the registries are shared by the domains' threads (fields made, freed and swapped concurrently)
std::mutex& reg_mutex() {
  static std::mutex m;
  return m;
}

void track_add(const void* base, const Layout& L, int esz, const std::string& name) {
  if (g_cur) {
    std::lock_guard<std::mutex> lk(reg_mutex());
    g_cur->fields.push_back(Tracked{const_cast<void*>(base), L, esz, name});
  }
  if (g_prev) g_prev->add(base, L, esz, name);
}

void track_remove(const void* base) {
  {
    std::lock_guard<std::mutex> lk(reg_mutex());
    for (FieldRegistry* r : registries()) {
      auto& f = r->fields;
      f.erase(std::remove_if(f.begin(), f.end(), [&](const Tracked& t) { return t.base == base; }), f.end());
    }
  }
  if (g_prev) g_prev->remove(base);
}

// two fields exchanged their allocations (a scalar's time levels: ScalarTransport swaps q_2 with its work array):
// each name stays with its field object, so the tracked addresses are exchanged
void track_swapped(const void* a, const void* b) {
  if (a != b) {
    std::lock_guard<std::mutex> lk(reg_mutex());
    for (FieldRegistry* r : registries())
      for (Tracked& t : r->fields) {
        if (t.base == a) t.base = const_cast<void*>(b);
        else if (t.base == b) t.base = const_cast<void*>(a);
      }
  }
  if (g_prev && g_prev->swapped) g_prev->swapped(a, b);
}

const tile::Track kTrack{&track_add, &track_remove, &track_swapped};

bool debug() {
  static const bool d = [] {
    const char* e = std::getenv("CPPWRF_MOVE_DEBUG");
    return e && *e && std::string(e) != "0";
  }();
  return d;
}

std::vector<int> int_list(const std::string& s, const std::string& key) {
  std::vector<int> r;
  std::stringstream ss(s);
  std::string t;
  while (std::getline(ss, t, ',')) {
    t = trim(t);
    if (t.empty()) continue;
    try {
      std::size_t pos = 0;
      r.push_back(std::stoi(t, &pos));
      if (pos != t.size()) throw std::invalid_argument(t);
    } catch (const std::exception&) {
      throw std::runtime_error(key + " = " + s + ": a comma-separated list of integers");
    }
  }
  return r;
}

}  // namespace

FieldRegistry::FieldRegistry() {
  std::lock_guard<std::mutex> lk(reg_mutex());
  registries().push_back(this);
}
FieldRegistry::~FieldRegistry() {
  std::lock_guard<std::mutex> lk(reg_mutex());
  auto& r = registries();
  r.erase(std::remove(r.begin(), r.end(), this), r.end());
}

Install::Install() : saved_(tile::track) {
  if (tile::track == &kTrack) throw std::logic_error("nestmove::Install: installed twice");
  g_prev = tile::track;
  tile::track = &kTrack;
}
Install::~Install() {
  tile::track = static_cast<const tile::Track*>(saved_);
  g_prev = nullptr;
}

Scope::Scope(FieldRegistry* reg) : saved_(g_cur) { g_cur = reg; }
Scope::~Scope() { g_cur = saved_; }

// ---------------------------------------------------------------- the namelist's moves
Moves parse_moves(const io::Config& root, int max_dom) {
  Moves mv;
  constexpr int max_moves = 50;  // frame/module_driver_constants.F
  mv.num_moves = int(root.get_int("domains.num_moves", 0));
  mv.corral_dist.assign(std::size_t(std::max(1, max_dom)), 8);  // Registry default
  for (int id = 1; id <= max_dom; ++id) {
    char tag[16];
    std::snprintf(tag, sizeof tag, "d%02d", id);
    for (const std::string k : {std::string(tag) + ".corral_dist", "domains." + std::string(tag) + "_corral_dist"})
      if (root.has(k)) {
        const long long c = root.get_int(k);
        // a nest nearer domain 1's edge than 2 parent cells reads WRF's intermediate grid beyond the parent (not
        // verified; tools/wrf2cppwrf.py: i_parent_start >= 3); an INTEGER in WRF
        if (c < 1) throw std::runtime_error(k + " < 1 is not supported");
        if (c > 2147483647LL) throw std::runtime_error(k + " = " + std::to_string(c) + " is not an INTEGER");
        mv.corral_dist[std::size_t(id - 1)] = int(c);
      }
  }
  // vortex following (configure nesting 3): the per-domain keys as corral_dist. The values are range-checked as
  // 64-bit integers before they become WRF's INTEGERs.
  mv.vortex = root.get_bool("domains.vortex_following", false);
  if (!mv.vortex && root.has("domains.track_level"))
    throw std::runtime_error("domains.track_level: vortex following (domains.vortex_following = true) only");
  {
    const long long tl = root.get_int("domains.track_level", 50000);
    // float(track_level) is exact below 2^24 (the real*4 build)
    if (tl <= 0 || tl >= 16777216)
      throw std::runtime_error("domains.track_level = " + std::to_string(tl) + " Pa is not supported (0 < "
                               "track_level < 2^24)");
    mv.track_level = int(tl);
  }
  mv.vortex_interval.assign(std::size_t(std::max(1, max_dom)), 15);
  mv.max_vortex_speed.assign(std::size_t(std::max(1, max_dom)), 40);
  mv.time_to_move.assign(std::size_t(std::max(1, max_dom)), real(0.));
  mv.vx.assign(std::size_t(std::max(1, max_dom)), Moves::VortexState{});
  for (int id = 1; id <= max_dom; ++id) {
    char tag[16];
    std::snprintf(tag, sizeof tag, "d%02d", id);
    const std::size_t d = std::size_t(id - 1);
    for (const char* name : {"vortex_interval", "max_vortex_speed", "time_to_move"})
      for (const std::string k : {std::string(tag) + "." + name, "domains." + std::string(tag) + "_" + name})
        if (root.has(k)) {
          if (!mv.vortex)
            throw std::runtime_error(k + ": vortex following (domains.vortex_following = true) only; time_to_move "
                                     "with prescribed moves is not verified");
          if (std::string(name) == "time_to_move") {
            // a REAL namelist value: one rounding from the decimal (gfortran's list-directed READ)
            const std::string t = trim(root.get_string(k));
            char* end = nullptr;
            const real v = sizeof(real) == sizeof(float) ? real(std::strtof(t.c_str(), &end))
                                                          : real(std::strtod(t.c_str(), &end));
            if (t.empty() || !end || *end != 0 || !std::isfinite(double(v)))
              throw std::runtime_error(k + " = " + t + ": a number of minutes");
            mv.time_to_move[d] = v;
            continue;
          }
          // 60 * vortex_interval and 60 * vortex_interval * max_vortex_speed are WRF INTEGER products (time_for_move2's
          // search radius): each factor in 0 .. (2^31 - 1) / 60
          const long long v = root.get_int(k);
          if (v < 0 || v > 2147483647LL / 60)
            throw std::runtime_error(k + " = " + std::to_string(v) + " is not supported (0 .. 35791394)");
          (std::string(name) == "vortex_interval" ? mv.vortex_interval : mv.max_vortex_speed)[d] = int(v);
        }
    if (mv.vortex && std::int64_t(60) * mv.vortex_interval[d] * mv.max_vortex_speed[d] > 2147483647LL)
      throw std::runtime_error(std::string(tag) + ": vortex_interval (" + std::to_string(mv.vortex_interval[d]) +
                               ") and max_vortex_speed (" + std::to_string(mv.max_vortex_speed[d]) +
                               ") must give 60 * vortex_interval * max_vortex_speed < 2^31");
  }
  if (mv.vortex) {
    // the vortex build compiles time_for_move2's vortex branch instead of the prescribed moves: num_moves and the
    // move lists are not read; every nest asks for a move after each of its parent's steps
    mv.num_moves = 0;
    mv.active = max_dom > 1;
    return mv;
  }
  if (mv.num_moves <= 0) {
    mv.num_moves = 0;
    return mv;
  }
  // time_for_move2: num_moves > max_moves stops the run when a nest asks for a move
  if (mv.num_moves > max_moves)
    throw std::runtime_error("domains.num_moves = " + std::to_string(mv.num_moves) + " > max_moves (50)");
  auto list = [&](const char* name, int def) {
    const std::string key = std::string("domains.") + name;
    std::vector<int> v = root.has(key) ? int_list(root.get_string(key), key) : std::vector<int>{};
    // Registry defaults of the entries the namelist does not give
    if (int(v.size()) < mv.num_moves) v.resize(std::size_t(mv.num_moves), def);
    v.resize(std::size_t(mv.num_moves));
    return v;
  };
  mv.move_id = list("move_id", 0);
  mv.move_interval = list("move_interval", 999999999);
  mv.move_cd_x = list("move_cd_x", 0);
  mv.move_cd_y = list("move_cd_y", 0);
  for (int i = 0; i < mv.num_moves; ++i) {
    const int iv = mv.move_interval[std::size_t(i)], id = mv.move_id[std::size_t(i)];
    if (iv < 0)
      throw std::runtime_error("domains.move_interval = " + std::to_string(iv) + " < 0 (minutes from the start) is not "
                               "supported");
    if (iv < 999999999 && id >= 2 && id <= max_dom) mv.active = true;
  }
  return mv;
}

// ---------------------------------------------------------------- time_for_move
namespace {
// time_for_move2 of a wrf.exe built with vortex following (below)
bool time_for_move2_vortex(Moves& mv, const Domain& parent, const Domain& nest, const wrf_time::Interval& now, int& dx,
                           int& dy);
}  // namespace

bool time_for_move(Moves& mv, const Domain& parent, const Domain& nest, const wrf_time::Interval& dt_clock,
                   long nsteps, int& dx, int& dy) {
  dx = dy = 0;
  if (nsteps > 2147483647L) throw std::runtime_error("moving nests: more than 2^31 - 1 steps of a nest");
  const wrf_time::Interval now = dt_clock * int(nsteps);
  if (debug()) std::fprintf(stderr, "moving nests: time_for_move d%02d at %lld s (moves %d)\n", nest.id, (long long)now.S, mv.num_moves);
  // the vortex alarm of the nest (ESMF_ClockAdvance at each of its steps since the last call)
  if (mv.vortex) {
    Moves::VortexState& vs = mv.vx[std::size_t(nest.id - 1)];
    const wrf_time::Interval iv = wrf_time::make(std::int64_t(mv.vortex_interval[std::size_t(nest.id - 1)]) * 60);
    for (long k = vs.steps + 1; k <= nsteps; ++k)
      if (vs.prev_ring + iv <= dt_clock * int(k)) {
        vs.ringing = true;
        vs.prev_ring = vs.prev_ring + iv;
      }
    vs.steps = std::max(vs.steps, nsteps);
  }
  // xtime = grid%xtime (domain_clockadvance: minutesSinceSimulationStart after the step) .lt. time_to_move: no move
  {
    const real xtime = wrf_time::minutes<real>(now);
    const real time_to_move = mv.time_to_move.empty() ? real(0.) : mv.time_to_move[std::size_t(nest.id - 1)];
    if (xtime < time_to_move) return false;
  }
  bool t2 = false;
  if (mv.vortex) {
    t2 = time_for_move2_vortex(mv, parent, nest, now, dx, dy);
  } else {
    // time_for_move2 (prescribed moves): the first move of this nest whose time has come, used once
    // (nl_set_move_interval( i, 999999999 ))
    for (int i = 0; i < mv.num_moves; ++i) {
      if (mv.move_id[std::size_t(i)] != nest.id) continue;
      const int iv = mv.move_interval[std::size_t(i)];
      if (iv >= 999999999) continue;
      if (now >= wrf_time::make(std::int64_t(iv) * 60)) {  // ct .GE. st + ti (WRFU_TimeIntervalSet( ti, M=... ))
        dx = mv.move_cd_x[std::size_t(i)];
        dy = mv.move_cd_y[std::size_t(i)];
        mv.move_interval[std::size_t(i)] = 999999999;
        t2 = true;
        break;
      }
    }
  }
  if (!t2) return false;
  // the innermost nest: would the parent (domain 1, which cannot move) have to move? (corral_dist)
  const int corral = mv.corral_dist[std::size_t(nest.id - 1)];
  const Grid& ng = nest.m->g;
  const Grid& cg = parent.m->g;
  const int nwe = ng.nx + 1, nsn = ng.ny + 1;  // nide - nids + 1
  const int cids = 1, cide = cg.nx + 1, cjds = 1, cjde = cg.ny + 1;
  const int pgr = nest.ratio;
  const int dw = nest.i_parent_start + dx - cids;
  const int ds = nest.j_parent_start + dy - cjds;
  const int de = cide - (nest.i_parent_start + nwe / pgr + dx);
  const int dn = cjde - (nest.j_parent_start + nsn / pgr + dy);
  int wx = 0, wy = 0;
  if (dw <= corral) wx -= 1;
  if (de <= corral) wx += 1;
  if (ds <= corral) wy -= 1;
  if (dn <= corral) wy += 1;
  Moves::VortexState* vs = mv.vortex ? &mv.vx[std::size_t(nest.id - 1)] : nullptr;
  if (wx != 0 && dx != 0) {
    std::fprintf(stderr, "MOAD can not move. Cancelling nest move in X\n");
    if (vs) vs->vc_i = vs->vc_i + real(dx * pgr);  // cancel effect of move
    dx = 0;
  }
  if (wy != 0 && dy != 0) {
    std::fprintf(stderr, "MOAD can not move. Cancelling nest move in Y\n");
    if (vs) vs->vc_j = vs->vc_j + real(dy * pgr);  // cancel effect of move
    dy = 0;
  }
  return dx != 0 || dy != 0;
}

// ---------------------------------------------------------------- the window the interpolation reads
// med_interp_domain's intermediate domain (external/RSL_LITE/module_dm.F:480-483, 625-660; one task; shw = 2): c_ids =
// i_parent_start - 2, c_ide = c_ids + e_we / ratio + 5, its patch and tile 2 more points each way; interp_mask_water_field
// searches up to that tile (cits = i_parent_start - 4 .. cite = i_parent_start + e_we / ratio + 5), SINT reads 2
// parent points beyond the nest. CPPWRF serves domain 1's mass points 1 .. e_we - 1 only (no halo of the parent's
// history fields), so the nest must keep the tile inside them.
void check_window(const Grid& cg, const Grid& ng, int ratio, int ipos, int jpos, const std::string& what) {
  const int cide = cg.nx + 1, cjde = cg.ny + 1, nide = ng.nx + 1, njde = ng.ny + 1;
  const bool ok = ipos - 4 >= 1 && jpos - 4 >= 1 && ipos + nide / ratio + 5 <= cide - 1 &&
                  jpos + njde / ratio + 5 <= cjde - 1;
  if (!ok)
    throw std::runtime_error("moving nests: " + what + " at i_parent_start " + std::to_string(ipos) +
                             ", j_parent_start " + std::to_string(jpos) + " is too near domain 1's edge: i_parent_start, "
                             "j_parent_start >= 5 and i_parent_start + e_we / parent_grid_ratio + 5 <= e_we - 1 of "
                             "domain 1 (and in y) are supported (corral_dist keeps a moving nest there)");
}

// ---------------------------------------------------------------- the move
#ifndef CPPWRF_HAVE_NETCDF
void move_nest(Domain&, Domain&, int, int) { throw std::runtime_error("moving nests need NetCDF support"); }
void write_parent_input(Domain&, const ParentInputSpec&) { throw std::runtime_error("nests need NetCDF support"); }
namespace {
bool time_for_move2_vortex(Moves&, const Domain&, const Domain&, const wrf_time::Interval&, int&, int&) {
  throw std::runtime_error("moving nests need NetCDF support");
}
}  // namespace
#else
namespace {

using nest::move::HView;
using nest::move::Masks;

// one table line of data/wrf_schema/nest_interpdown-4.8.0.tsv
struct InterpRow {
  std::string fn, field, mask;
  bool xstag = false, ystag = false;
  std::vector<std::string> extra;
};

const std::vector<InterpRow>& interp_table() {
  static const std::vector<InterpRow> t = [] {
    const std::string path = data_dir() + "/wrf_schema/nest_interpdown-4.8.0.tsv";
    std::ifstream in(path);
    if (!in) throw std::runtime_error("moving nests: cannot read " + path);
    std::vector<InterpRow> r;
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#') continue;
      std::vector<std::string> f;
      std::stringstream ss(line);
      std::string c;
      while (std::getline(ss, c, '\t')) f.push_back(c);
      if (f.size() != 6) throw std::runtime_error(path + ": a line without 6 fields: " + line);
      InterpRow row;
      row.fn = f[0];
      row.field = f[1];
      row.xstag = f[2] == "T";
      row.ystag = f[3] == "T";
      row.mask = f[4];
      if (f[5] != "-") {
        std::stringstream es(f[5]);
        while (std::getline(es, c, ',')) row.extra.push_back(c);
      }
      r.push_back(std::move(row));
    }
    return r;
  }();
  return t;
}

int mask_index(const std::string& m) {
  if (m == "imask_nostag") return Masks::NOSTAG;
  if (m == "imask_xstag") return Masks::XSTAG;
  if (m == "imask_ystag") return Masks::YSTAG;
  if (m == "imask_xystag") return Masks::XYSTAG;
  throw std::runtime_error("moving nests: unknown interpolation mask " + m);
}

bool on_grid(const Layout& L, const Grid& g) {
  return L.si == 1 && L.dom < 0 && (L.nx == g.nx || L.nx == g.nx + 1) && (L.ny == g.ny || L.ny == g.ny + 1) &&
         L.wi0 == -Grid::halo && L.wj0 == -g.hy() && L.total > 0;
}

// a host copy of one array of a domain: a model field (registry), a history move array (in place) or the model's
// host latitudes / longitudes (Model::xlat, xlong)
struct Arr {
  Layout L;
  int esz = 0;
  std::vector<unsigned char> h;
  void* dev = nullptr;                          // the registry field to upload
  WrfHistory::MoveArray* hist = nullptr;        // in place
  std::vector<double>* vec = nullptr;           // Model::xlat / xlong (the domain's points, no halo)
  bool registry = false;                        // a model field
  bool integer = false;                         // an IntField2 (int elements)
  unsigned char* data() { return hist ? reinterpret_cast<unsigned char*>(hist->v.data()) : h.data(); }
  template <class T>
  HView<T> view() {
    if (sizeof(T) != std::size_t(esz)) throw std::logic_error("moving nests: an array viewed with another type");
    return HView<T>{reinterpret_cast<T*>(data()), &L};
  }
  void commit() {
    if (dev) copy_to_dev(dev, h.data(), h.size());
    if (vec) {
      const real* p = reinterpret_cast<const real*>(h.data());
      for (int j = 0; j < L.ny; ++j)
        for (int i = 0; i < L.nx; ++i) (*vec)[std::size_t(j) * std::size_t(L.nx) + std::size_t(i)] = double(p[L.index(i, j, 0)]);
    }
  }
};

Arr from_tracked(const Tracked& t) {
  Arr a;
  a.L = t.L;
  a.esz = t.esz;
  a.h.resize(t.L.total * std::size_t(t.esz));
  copy_to_host(a.h.data(), t.base, a.h.size());
  a.dev = t.base;
  a.registry = true;
  a.integer = phys::driver::is_int_field2(t.base);
  return a;
}

Arr from_vec(std::vector<double>& v, const Grid& g) {
  Arr a;
  a.L = Layout::make(g, Stagger::M, 2);
  a.esz = int(sizeof(real));
  a.h.assign(a.L.total * sizeof(real), 0);
  real* p = reinterpret_cast<real*>(a.h.data());
  for (int j = 0; j < g.ny; ++j)
    for (int i = 0; i < g.nx; ++i) p[a.L.index(i, j, 0)] = real(v[std::size_t(j) * std::size_t(g.nx) + std::size_t(i)]);
  a.vec = &v;
  return a;
}

// the file a domain was started from: domain 1's, a nest's wrfinput_d0N or the one interpolated from its parent
std::string input_name(const Domain& d) {
  return d.cfg->get_string("real.wrfinput", "wrfinput_d0" + std::to_string(std::max(1, d.id)));
}

// the wrfinput attribute of a domain (ISWATER, ISICE, ISLAKE), read at the first move (WRF reads them at the input)
int input_att(const Domain& d, const char* att, int def) {
  if (d.m && d.m->bdy_landuse.on) {  // domain 1 after its first boundary input: wrfbdy_d01's
    const auto& b = d.m->bdy_landuse;
    const std::string a = att;
    if (a == "ISWATER") return b.iswater;
    if (a == "ISICE") return b.isice;
    if (a == "ISLAKE") return b.islake;
    if (a == "ISURBAN") return b.isurban;
    if (a == "ISOILWATER") return b.isoilwater;
  }
  const std::string path = d.cfg->get_string("real.dir") + "/" + input_name(d);
  static std::mutex mu;
  static std::map<std::string, int> cache;
  const std::lock_guard<std::mutex> lk(mu);
  const std::string key = path + '\n' + att + '\n' + std::to_string(def);
  auto it = cache.find(key);
  if (it != cache.end()) return it->second;
  int nc = 0, v = def;
  if (nc_open(path.c_str(), NC_NOWRITE, &nc) != NC_NOERR) throw std::runtime_error("moving nests: cannot open " + path);
  if (nc_get_att_int(nc, NC_GLOBAL, att, &v) != NC_NOERR) v = def;
  nc_close(nc);
  cache.emplace(key, v);
  return v;
}

// ISWATER / ISICE of a domain's input; without the attribute WRF's value for its MMINLU (share/input_wrf.F:825-862)
int landuse_att(const Domain& d, const char* att) {
  const std::string path = d.cfg->get_string("real.dir") + "/" + input_name(d);
  int nc = 0;
  std::size_t n = 0;
  std::string lu;
  if (nc_open(path.c_str(), NC_NOWRITE, &nc) == NC_NOERR) {
    if (nc_inq_attlen(nc, NC_GLOBAL, "MMINLU", &n) == NC_NOERR) {
      lu.resize(n);
      if (nc_get_att_text(nc, NC_GLOBAL, "MMINLU", lu.data()) != NC_NOERR) lu.clear();
    }
    nc_close(nc);
  }
  return input_att(d, att, phys::driver::landuse_default(lu, att));
}

// a 2-D variable of a domain's wrfinput (the first time) as an Arr of the domain's mass layout, the halo 0
Arr input_mass2d(const Domain& d, const char* var) {
  const std::string path = d.cfg->get_string("real.dir") + "/" + input_name(d);
  const Grid& g = d.m->g;
  Arr a;
  a.L = Layout::make(g, Stagger::M, 2);
  a.esz = int(sizeof(real));
  a.h.assign(a.L.total * sizeof(real), 0);
  std::vector<double> v(std::size_t(g.nx) * std::size_t(g.ny));
  int nc = 0, id = 0;
  if (nc_open(path.c_str(), NC_NOWRITE, &nc) != NC_NOERR) throw std::runtime_error("moving nests: cannot open " + path);
  const std::size_t start[3] = {0, 0, 0}, count[3] = {1, std::size_t(g.ny), std::size_t(g.nx)};
  const bool ok = nc_inq_varid(nc, var, &id) == NC_NOERR && nc_get_vara_double(nc, id, start, count, v.data()) == NC_NOERR;
  nc_close(nc);
  if (!ok) throw std::runtime_error(std::string("moving nests: cannot read ") + var + " of " + path);
  real* p = reinterpret_cast<real*>(a.h.data());
  for (int j = 0; j < g.ny; ++j)
    for (int i = 0; i < g.nx; ++i) p[a.L.index(i, j, 0)] = real(v[std::size_t(j) * std::size_t(g.nx) + std::size_t(i)]);
  return a;
}

// a move array as an Arr (a copy)
Arr from_move_array(const WrfHistory::MoveArray& a) {
  Arr out;
  out.L = a.L;
  out.esz = int(sizeof(real));
  out.h.resize(a.v.size() * sizeof(real));
  std::memcpy(out.h.data(), a.v.data(), out.h.size());
  return out;
}

// the arrays of a domain named `name` (every registry field of that name on the grid, else the history's move
// array; the model's host latitudes / longitudes as well for xlat / xlong): the nest's destinations
std::vector<Arr> nest_arrays(Domain& d, const std::string& name) {
  std::vector<Arr> r;
  // grid%th_phy_m_t0 of moist_physics_finish_em (WRF's T): the history's array of the last solve (move_t_begin); the
  // suite's phy_prep field of that name is recomputed at every step's start
  if (name == "th_phy_m_t0" && d.hist)
    if (WrfHistory::MoveArray* a = d.hist->move_array(name)) {
      Arr x;
      x.L = a->L;
      x.esz = int(sizeof(real));
      x.hist = a;
      r.push_back(std::move(x));
      return r;
    }
  for (const Tracked& t : d.reg->fields)
    if (t.name == name && on_grid(t.L, d.m->g)) r.push_back(from_tracked(t));
  // the history's own copy of a field the model also carries (e.g. F, E, SINALPHA, COSALPHA of a real input, which
  // the history reads from wrfinput): WRF has one grid%NAME, so both get the interpolated values
  if (d.hist)
    if (WrfHistory::MoveArray* a = d.hist->move_array(name)) {
      Arr x;
      x.L = a->L;
      x.esz = int(sizeof(real));
      x.hist = a;
      r.push_back(std::move(x));
    }
  if ((name == "xlat" && !d.m->xlat.empty()) || (name == "xlong" && !d.m->xlong.empty()))
    r.push_back(from_vec(name == "xlat" ? d.m->xlat : d.m->xlong, d.m->g));
  return r;
}

// the parent's array named `name` (the occurrence-th registry field of that name, else its first, else the history's
// current values, else the model's host latitudes / longitudes); false: the parent has none
bool parent_array(Domain& p, const std::string& name, std::size_t occurrence, Arr& out) {
  if (name == "th_phy_m_t0" && p.hist) {  // the parent's grid%th_phy_m_t0 of its last solve (before the feedback)
    WrfHistory::MoveArray a;
    if (!p.hist->move_t_source(a)) throw std::runtime_error("moving nests: the parent has no th_phy_m_t0 of its last step");
    out = from_move_array(a);
    return true;
  }
  std::vector<const Tracked*> ts;
  for (const Tracked& t : p.reg->fields)
    if (t.name == name && on_grid(t.L, p.m->g)) ts.push_back(&t);
  if (!ts.empty()) {
    out = from_tracked(*ts[occurrence < ts.size() ? occurrence : 0]);
    out.dev = nullptr;  // read only
    out.registry = true;
    return true;
  }
  if (p.hist) {
    auto a = std::make_unique<WrfHistory::MoveArray>();
    if (p.hist->move_source(name, *a)) {
      out = from_move_array(*a);
      return true;
    }
  }
  if ((name == "xlat" && !p.m->xlat.empty()) || (name == "xlong" && !p.m->xlong.empty())) {
    out = from_vec(name == "xlat" ? p.m->xlat : p.m->xlong, p.m->g);
    out.vec = nullptr;
    return true;
  }
  return false;
}

// time_for_move2 with -DVORTEX_CENTER (share/mediation_nest_move.F:349-700) for a nest of one patch: when the nest's
// COMPUTE_VORTEX_CENTER_ALARM rings, the vortex centre from the nest's current ph_2, phb, p, pb (the end of its last
// step), psfc, ht (nest/vortex_center.hpp); then the move toward it
bool time_for_move2_vortex(Moves& mv, const Domain& parent, const Domain& nest, const wrf_time::Interval& now,
                           int& move_cd_x, int& move_cd_y) {
  namespace vx = nest::vortex;
  Domain& N = const_cast<Domain&>(nest);
  const Grid& g = N.m->g;
  if (g.patched()) throw std::runtime_error("moving nests in a decomposed run are not supported");
  const std::size_t d = std::size_t(N.id - 1);
  Moves::VortexState& vs = mv.vx[d];
  const int pgr = N.ratio;
  const int nx = g.nx, ny = g.ny, nz = g.nz;  // ide - 1, jde - 1, kde - 1
  // nl_get_dx of the nest: check_a_mundo's model_config_rec%dx(i) = dx(1) / REAL(factor) (module_check_a_mundo.F:274)
  // in REAL, with domain 1's namelist dx (its grid spacing: real.dx, which input_wrf compares with the file) and the
  // nest's parent_grid_ratio (the parent is domain 1); not the nest's wrfinput DX attribute
  if (parent.id != 1) throw std::logic_error("vortex following: the parent must be domain 1");
  const real dx = real(parent.m->g.dx) / real(N.ratio);
  const std::string timestr = wrf_io::add_seconds(N.m->start_date, long(now.S)).substr(0, 19);
  vx::Centre c{vs.xi, vs.xj, vs.vc_i, vs.vc_j};
  if (vs.ringing) {
    vs.ringing = false;  // WRFU_AlarmRingerOff
    // the whole domain on the host (wrf_patch_to_global_real: the domain's mass points): the model's ph_2, p and
    // base state, psfc / u10 / v10 / xlat / xlong by name (a field the configuration does not allocate: WRF's 0)
    auto host = [&](const void* base, const Layout& L) {
      Arr a;
      a.L = L;
      a.esz = int(sizeof(real));
      a.h.resize(L.total * sizeof(real));
      copy_to_host(a.h.data(), base, a.h.size());
      return a;
    };
    const dyn::BaseState& b = *N.m->base;
    const dyn::State& st = *N.m->st;
    if (b.phb.uniform() || b.pb.uniform() || b.ht.uniform())
      throw std::runtime_error("moving nests (vortex following): a horizontally uniform base state is not supported");
    auto named = [&](const char* name) {
      Arr a;
      if (!parent_array(N, name, 0, a)) {
        a.L = Layout::make(g, Stagger::M, 2);
        a.esz = int(sizeof(real));
        a.h.assign(a.L.total * sizeof(real), 0);
      }
      if (a.esz != int(sizeof(real)) || a.L.nx < nx || a.L.ny < ny)
        throw std::runtime_error(std::string("moving nests (vortex following): unexpected layout of ") + name);
      return a;
    };
    Arr ph = host(st.ph_2.base(), st.ph_2.layout()), p = host(st.p.base(), st.p.layout());
    Arr phb = host(b.phb.base(), b.phb.layout()), pb = host(b.pb.base(), b.pb.layout());
    Arr ht = host(b.ht.base(), b.ht.layout());
    Arr psfc_a = named("psfc"), u10 = named("u10"), v10 = named("v10"), xlat = named("xlat"), xlong = named("xlong");
    auto at = [](Arr& a, int i, int j, int k) { return reinterpret_cast<const real*>(a.data())[a.L.index(i, j, k)]; };
    const std::size_t n2 = std::size_t(nx) * std::size_t(ny);
    std::vector<real> height(n2), psfc(n2), terrain(n2);
    // compute_500mb_height over its, min(ide-1, ite) x jts, min(jde-1, jte): every mass column
    const std::size_t nk = std::size_t(nz);
    std::vector<real> cph(nk + 1), cphb(nk + 1), cp(nk), cpb(nk), pressure(nk), geopotential(nk);
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        for (int k = 0; k <= nz; ++k) {
          cph[std::size_t(k)] = at(ph, i, j, k);
          cphb[std::size_t(k)] = at(phb, i, j, k);
        }
        for (int k = 0; k < nz; ++k) {
          cp[std::size_t(k)] = at(p, i, j, k);
          cpb[std::size_t(k)] = at(pb, i, j, k);
        }
        const std::size_t ij = std::size_t(j) * std::size_t(nx) + std::size_t(i);
        if (!vx::height_column(cph.data(), cphb.data(), cp.data(), cpb.data(), nz, mv.track_level, pressure.data(),
                               geopotential.data(), height[ij])) {
          std::fprintf(stderr, " interp too high: pressure, p(ke), i, j = %g %g %d %d\n", double(mv.track_level),
                       double(pressure[std::size_t(nz) - 1]), i + 1, j + 1);
          throw std::runtime_error(" interp too high (compute_500mb_height, track_level " +
                                   std::to_string(mv.track_level) + " Pa)");
        }
        psfc[ij] = at(psfc_a, i, j, 0);
        terrain[ij] = at(ht, i, j, 0);
      }
    // calculate max wind speed (the ATCF line only): u10 ** 2 + v10 ** 2 over the patch's mass points
    real maxws = real(0.);
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const real ws = at(u10, i, j, 0) * at(u10, i, j, 0) + at(v10, i, j, 0) * at(v10, i, j, 0);
        if (ws > maxws) maxws = ws;
      }
    maxws = std::sqrt(maxws);
    const vx::Found f = vx::search(height, psfc, terrain, nx, ny, dx, mv.vortex_interval[d], mv.max_vortex_speed[d], c);
    const int ia = std::min(std::max(f.i_atcf, 1), nx), ja = std::min(std::max(f.j_atcf, 1), ny);
    std::fprintf(stderr, "ATCF %s %8.2f %8.2f %6.1f %6.1f\n", timestr.c_str(), double(at(xlat, ia - 1, ja - 1, 0)),
                 double(at(xlong, ia - 1, ja - 1, 0)), double(real(0.01) * f.pmin), double(maxws * real(1.94)));
  }
  const real vc_i_found = c.vc_i, vc_j_found = c.vc_j;  // WRF prints vc before the move shifts it
  const vx::Decision dcs = vx::decide(nx + 1, ny + 1, pgr, c);
  std::fprintf(stderr, " %s vortex center (in nest x and y): %.10g %.10g\n", timestr.c_str(), double(vc_i_found),
               double(vc_j_found));
  std::fprintf(stderr, " %s grid   center (in nest x and y): %.10g %.10g\n", timestr.c_str(), double(dcs.dc_i),
               double(dcs.dc_j));
  std::fprintf(stderr, " %s disp          : %.10g %.10g\n", timestr.c_str(), double(dcs.disp_x), double(dcs.disp_y));
  std::fprintf(stderr, " %s move (rel cd) : %d %d\n", timestr.c_str(), dcs.move_cd_x, dcs.move_cd_y);
  vs.xi = c.xi;
  vs.xj = c.xj;
  vs.vc_i = c.vc_i;
  vs.vc_j = c.vc_j;
  move_cd_x = dcs.move_cd_x;
  move_cd_y = dcs.move_cd_y;
  return move_cd_x != 0 || move_cd_y != 0;
}

// grid%nest_pos of a nest over its whole memory, as WRF's MOVE build has it when the nest first moves (no feedback
// changes a nest without children): share/mediation_wrfmain.F:115-116 set nest_pos = ht; nest_pos + 500 where > 0
// over the whole array at the nest's input (med_initialdata_input, called by med_nest_initial). Then grid%ht holds
// the wrfinput HGT on the domain's points, and in the row jde and the column ide (the memory beyond the last mass
// point) the SINT interpolation of the parent's terrain (interp_fcn writes nfld up to ide / jde: med_interp_domain
// of med_nest_initial, every imask 1, the nest at its initial position); the rest of the halo is 0. The shift of
// a move brings that row / column into the domain (the new strip's NEST_POS). The history's array holds the domain's
// points; this adds the row jde and the column ide (the nest at its initial position: called at the first move).
void nest_pos_memory(Domain& P, Domain& N, WrfHistory::MoveArray& np) {
  using namespace nest::move;
  const Grid& g = N.m->g;
  const Layout& L = np.L;
  if (L.nx != g.nx || L.ny != g.ny || L.wi1 < g.nx + 1 || L.wj1 < g.ny + 1)
    throw std::logic_error("moving nests: the layout of NEST_POS");
  Arr c = input_mass2d(P, "HGT");  // the parent's terrain when the nest started (its wrfinput)
  Arr n;
  n.L = L;
  n.esz = int(sizeof(real));
  n.h.assign(L.total * sizeof(real), 0);
  Masks M;
  M.reset(g.nx, g.ny);
  for (auto& v : M.m) std::fill(v.begin(), v.end(), 1);
  Geo G;
  G.nide = g.nx + 1;
  G.njde = g.ny + 1;
  G.ipos = N.i_parent_start;
  G.jpos = N.j_parent_start;
  G.nri = G.nrj = N.ratio;
  interp_fcn_sint(c.view<real>(), n.view<real>(), 1, M, Masks::NOSTAG, false, false, G);
  const real* s = reinterpret_cast<const real*>(n.h.data());
  auto pos = [](real h) { return h > real(0) ? h + real(500.) : h; };
  for (int i = 0; i <= g.nx; ++i) np.v[L.index(i, g.ny, 0)] = pos(s[L.index(i, g.ny, 0)]);
  for (int j = 0; j < g.ny; ++j) np.v[L.index(g.nx, j, 0)] = pos(s[L.index(g.nx, j, 0)]);
}

}  // namespace

void move_nest(Domain& P, Domain& N, int dx, int dy) {
  using namespace nest::move;
  const Grid& g = N.m->g;
  if (g.patched() || P.m->g.patched()) throw std::runtime_error("moving nests in a decomposed run are not supported");
  if (dx < -1 || dx > 1 || dy < -1 || dy > 1) {  // med_nest_move (EM_CORE): wrf_error_fatal
    std::ostringstream os;
    os << " invalid move: dx, dy " << dx << " " << dy;
    throw std::runtime_error(os.str());
  }
  // shift_domain_em moves the arrays by parent_grid_ratio points, which come from the halo (WRF's halo is at least
  // that wide; CPPWRF's Grid::halo)
  if (N.ratio > Grid::halo)
    throw std::runtime_error("moving nests: parent_grid_ratio " + std::to_string(N.ratio) + " > " +
                             std::to_string(Grid::halo) + " is not supported");
  std::fprintf(stderr, " moving %d %d %d\n", N.id, dx, dy);
  dev_sync();
  // the parent's queued history feedback reads this nest's fields as they are now
  if (P.hist) P.hist->move_flush();
  if (N.hist) {
    N.hist->move_flush();
    const bool first = N.hist->move_array("nest_pos") == nullptr;
    N.hist->move_begin();
    N.hist->move_t_begin();
    if (WrfHistory::MoveArray* np = first ? N.hist->move_array("nest_pos") : nullptr)
      nest_pos_memory(P, N, *np);
  }
  const int r = N.ratio;
  // shift_domain_em: px = isign(parent_grid_ratio, disp_x); one shift (|disp| <= 1)
  const int px = dx > 0 ? r : dx < 0 ? -r : 0, py = dy > 0 ? r : dy < 0 ? -r : 0;

  // 1. the masks (shift_domain_em.F:64-72), shifted with the fields
  Masks M;
  M.reset(g.nx, g.ny);
  if (px != 0) M.shift_x(px);
  if (py != 0) M.shift_y(py);

  // 2. every state array of the nest: x, then y (the model's fields, the history's arrays). Model::xlat / xlong
  // (host copies without a halo) are interpolated in step 4 over the whole strip the shift brings in.
  int nshift = 0;
  for (const Tracked& t : N.reg->fields) {
    if (!on_grid(t.L, g)) continue;
    Arr a = from_tracked(t);
    if (px != 0) shift_x(a.h.data(), a.L, a.esz, px);
    if (py != 0) shift_y(a.h.data(), a.L, a.esz, py);
    a.commit();
    ++nshift;
  }
  if (N.hist) N.hist->move_shift(px, py);
  for (std::vector<double>* v : {&N.m->xlat, &N.m->xlong}) {
    if (v->empty()) continue;
    Arr a = from_vec(*v, g);
    if (px != 0) shift_x(a.h.data(), a.L, a.esz, px);
    if (py != 0) shift_y(a.h.data(), a.L, a.esz, py);
    a.commit();
  }

  // 3. grid%i_parent_start / j_parent_start (med_nest_move: + px / parent_grid_ratio)
  N.i_parent_start += px / r;
  N.j_parent_start += py / r;
  check_window(P.m->g, g, r, N.i_parent_start, N.j_parent_start, "d" + std::string(N.id < 10 ? "0" : "") +
               std::to_string(N.id) + " after its move");

  // 4. med_interp_domain: every "d" field in WRF's order, where imask = 1
  Geo G;
  G.nide = g.nx + 1;
  G.njde = g.ny + 1;
  G.ipos = N.i_parent_start;
  G.jpos = N.j_parent_start;
  G.nri = G.nrj = r;
  const int iswater_n = landuse_att(N, "ISWATER"), isice_n = landuse_att(N, "ISICE"),
            islake_n = input_att(N, "ISLAKE", -1), iswater_1 = landuse_att(P, "ISWATER");  // P: domain 1
  // the intermediate domain (external/RSL_LITE/module_dm.F:480-483, 625-660; one task): c_ids = i_parent_start - shw,
  // c_ide = c_ids + e_we / ratio + 1 + 2 shw, patch c_ids - shw .. c_ide + shw (shw = 2)
  constexpr int shw = 2;
  const int c_ids = G.ipos - shw, c_ide = c_ids + G.nide / r + 1 + 2 * shw, c_jds = G.jpos - shw,
            c_jde = c_jds + G.njde / r + 1 + 2 * shw;
  const int cits = c_ids - shw, cite = c_ide + shw, cjts = c_jds - shw, cjte = c_jde + shw;
  int ninterp = 0;
  std::vector<std::string> missing;
  for (const InterpRow& row : interp_table()) {
    std::vector<std::string> names;
    if (N.hist && !N.hist->schema_members(row.field).empty()) {
      names = N.hist->schema_members(row.field);  // a 4-D array: its members in use
    } else {
      if (N.hist && !N.hist->schema_in_use(row.field)) continue;  // not allocated in this configuration
      names = {row.field};
    }
    const int mw = mask_index(row.mask);
    auto has_extra = [&](const char* e) { return std::find(row.extra.begin(), row.extra.end(), e) != row.extra.end(); };
    // an extra array argument: c.NAME the parent's, n.NAME the nest's current values (an earlier line of the list
    // interpolated them); an integer array as REAL values (a read-only copy)
    auto extra_arr = [&](const std::string& e, Arr& out) {
      const std::string nm = e.substr(2);
      bool ok = false;
      if (e.compare(0, 2, "c.") == 0) {
        ok = parent_array(P, nm, 0, out);
      } else {
        std::vector<Arr> a = nest_arrays(N, nm);
        if (!a.empty()) {
          out = std::move(a[0]);
          ok = true;
        }
      }
      if (!ok) throw std::runtime_error("moving nests: the interpolation of " + row.field + " needs " + e);
      out.dev = nullptr;
      out.vec = nullptr;
      if (out.hist) {  // a copy: the extra is read only
        out.h.resize(out.hist->v.size() * sizeof(real));
        std::memcpy(out.h.data(), out.hist->v.data(), out.h.size());
        out.hist = nullptr;
      }
      if (out.integer) {
        std::vector<unsigned char> r(out.L.total * sizeof(real));
        const int* src = reinterpret_cast<const int*>(out.h.data());
        real* dst = reinterpret_cast<real*>(r.data());
        for (std::size_t q = 0; q < out.L.total; ++q) dst[q] = real(src[q]);
        out.h = std::move(r);
        out.esz = int(sizeof(real));
        out.integer = false;
      }
    };
    for (const std::string& name : names) {
      std::vector<Arr> dst = nest_arrays(N, name);
      if (dst.empty()) {
        missing.push_back(name);
        continue;
      }
      // an INTEGER Registry field the model holds as an IntField2 on both domains; else REAL values (the
      // history's arrays hold the integers as reals)
      const bool integer = !N.hist || N.hist->schema_type(name) == 'i';
      auto int_path = [&](const Arr& c, const Arr& d) {
        if (c.integer != d.integer)
          throw std::runtime_error("moving nests: " + name + " is an integer field on one domain only");
        if (d.integer && !integer)
          throw std::runtime_error("moving nests: " + name + " is an IntField2 but a REAL Registry field");
        return d.integer;
      };
      for (std::size_t o = 0; o < dst.size(); ++o) {
        Arr& d = dst[o];
        Arr c;
        if (!parent_array(P, name, o, c))
          throw std::runtime_error("moving nests: the nest has " + name + ", its parent does not");
        const int nk = std::max(1, d.L.nz);
        const std::string& fn = row.fn;
        if (d.integer && fn != "interp_fcni" && fn != "interp_fcnm" && fn != "interp_mask_soil")
          throw std::runtime_error("moving nests: " + fn + " of the integer field " + name);
        if (fn == "interp_fcn") {
          interp_fcn_sint(c.view<real>(), d.view<real>(), nk, M, mw, row.xstag, row.ystag, G);
        } else if (fn == "interp_fcnm" || fn == "interp_fcni" || fn == "interp_fcnm_imask" || fn == "interp_fcnm_lu") {
          const bool masked = fn != "interp_fcnm";
          if (int_path(c, d)) interp_nearest(c.view<int>(), d.view<int>(), nk, M, mw, G, masked);
          else interp_nearest(c.view<real>(), d.view<real>(), nk, M, mw, G, masked);
        } else if (fn == "interp_mask_field") {
          Arr clu, nlu;
          extra_arr("c.lu_index", clu);
          extra_arr("n.lu_index", nlu);
          const int flag = has_extra("n.isice") ? isice_n : iswater_n;
          interp_mask_field(c.view<real>(), d.view<real>(), nk, M, mw, clu.view<real>(), nlu.view<real>(), flag, G);
        } else if (fn == "interp_mask_soil") {
          Arr clu, nlu;
          extra_arr("c.lu_index", clu);
          extra_arr("n.lu_index", nlu);
          if (int_path(c, d))
            interp_mask_soil(c.view<int>(), d.view<int>(), nk, M, mw, clu.view<real>(), nlu.view<real>(), iswater_1, G);
          else
            interp_mask_soil(c.view<real>(), d.view<real>(), nk, M, mw, clu.view<real>(), nlu.view<real>(), iswater_1, G);
        } else if (fn == "interp_mask_water_field") {
          Arr clu, nlu;
          extra_arr("c.lu_index", clu);
          extra_arr("n.lu_index", nlu);
          const int flag = has_extra("n.islake") ? islake_n : iswater_n;
          interp_mask_water_field(c.view<real>(), d.view<real>(), nk, clu.view<real>(), nlu.view<real>(), flag, G, cits,
                                  cite, c_ide, cjts, cjte, c_jde);
        } else if (fn == "interp_fcn_blint_ll") {
          // the nest's latitudes of the same stagger (n.xlat, n.xlat_u, n.xlat_v), interpolated before
          std::string lat = "n.xlat";
          for (const std::string& e : row.extra)
            if (e.compare(0, 6, "n.xlat") == 0) lat = e;
          Arr nlat;
          extra_arr(lat, nlat);
          interp_fcn_blint_ll(c.view<real>(), d.view<real>(), M, mw, row.xstag, row.ystag, nlat.view<real>(), true, G);
        } else {
          throw std::runtime_error("moving nests: the nest interpolation " + fn + " of " + name + " is not ported");
        }
        d.commit();
        ++ninterp;
      }
    }
  }

  // 4b. start_domain(nest, .FALSE.) with nest%moved = .TRUE. (WRF dmpar; mediation_nest_move.F:264-271): the
  // dynamics (start_domain_moved), the terrain slopes, T and P_HYD of the frame written after the move, phy_init on
  // the new points (phy_init_moved)
  {
    std::vector<unsigned char> strip(std::size_t(g.nx) * std::size_t(g.ny), 0);
    for (int j = 0; j < g.ny; ++j)
      for (int i = 0; i < g.nx; ++i) strip[std::size_t(j) * std::size_t(g.nx) + std::size_t(i)] = M.at(Masks::NOSTAG, i, j) == 1;
    StartMoved sm = start_domain_moved(*N.cfg, *N.m, strip);
    for (const char* nm : {"p_hyd", "p_hyd_w"}) {
      const std::vector<double>& v = nm[5] == '_' ? sm.p_hyd_w : sm.p_hyd;
      for (const Tracked& t : N.reg->fields) {
        if (t.name != nm || !on_grid(t.L, g) || t.L.nx != g.nx || t.L.ny != g.ny) continue;
        Arr a = from_tracked(t);
        real* q = reinterpret_cast<real*>(a.h.data());
        const int nk = std::max(1, a.L.nz);
        if (std::size_t(nk) * std::size_t(g.nx) * std::size_t(g.ny) != v.size())
          throw std::logic_error(std::string("moving nests: the levels of ") + nm);
        for (int k = 0; k < nk; ++k)
          for (int j = 0; j < g.ny; ++j)
            for (int i = 0; i < g.nx; ++i)
              q[a.L.index(i, j, k)] = real(v[(std::size_t(k) * std::size_t(g.ny) + std::size_t(j)) * std::size_t(g.nx) + std::size_t(i)]);
        a.commit();
      }
    }
    if (N.hist) {
      N.hist->move_set_p_hyd(std::move(sm.p_hyd));
      N.hist->move_start_em();
      N.hist->move_t_end();
    }
    {
      // phy_init runs for any physics; check_phy_init_moved (at the run's start) admits the suite's options only
      std::vector<Arr> lu = nest_arrays(N, "lu_index");
      if (lu.empty()) throw std::runtime_error("moving nests: phy_init of the moved nest needs its LU_INDEX");
      std::vector<double> luv(strip.size(), 0.0);
      const real* q = reinterpret_cast<const real*>(lu[0].data());
      for (int j = 0; j < g.ny; ++j)
        for (int i = 0; i < g.nx; ++i) luv[std::size_t(j) * std::size_t(g.nx) + std::size_t(i)] = double(q[lu[0].L.index(i, j, 0)]);
      const std::vector<double> thc = phy_init_moved(*N.cfg, *N.m, strip, luv);
      // landuse_init's THC (module_physics_init.F:2093, 2119): a Registry "r" field (restart, or a history field
      // through iofields) the model does not carry
      if (N.hist)
        if (WrfHistory::MoveArray* a = N.hist->move_array("thc"))
          if (a->L.nx == g.nx && a->L.ny == g.ny && thc.size() == strip.size())
            for (int j = 0; j < g.ny; ++j)
              for (int i = 0; i < g.nx; ++i) {
                const std::size_t p = std::size_t(j) * std::size_t(g.nx) + std::size_t(i);
                if (strip[p]) a->v[a->L.index(i, j, 0)] = real(thc[p]);
              }
    }
    // start_em.F:1620-1621 (not a restart; topo_wind = 0, the only value a move admits): grid%ctopo = 1.,
    // grid%ctopo2 = 1. over the whole array (the strip's SINT values from the parent's fed-back 1 + 1 ulp go)
    if (N.m->suite) {
      for (Field2* f : {&N.m->suite->ctopo, &N.m->suite->ctopo2}) {
        if (f->layout().total == 0) continue;
        std::vector<real> h(f->layout().total, real(1));
        copy_to_dev(const_cast<void*>(f->base()), h.data(), f->bytes());
      }
    }
    if (N.hist)
      for (const char* nm : {"ctopo", "ctopo2"})
        if (WrfHistory::MoveArray* a = N.hist->move_array(nm)) std::fill(a->v.begin(), a->v.end(), real(1));
  }

  // 5. time level 2 to time level 1 in the new points (med_nest_move: where ( imask .EQ. 1 ) over the memory)
  {
    dyn::State& s = *N.m->st;
    auto copy_level = [&](Field3* f1, const Field3* f2, int mw) {
      if (!f1 || !f2 || f1->layout().total == 0) return;
      std::vector<real> a, b;
      f1->download(a);
      f2->download(b);
      const Layout& L = f1->layout();
      for (int k = 0; k < std::max(1, L.nz); ++k)
        for (int j = L.wj0; j < L.wj1; ++j)
          for (int i = L.wi0; i < L.wi1; ++i)
            if (M.at(mw, i, j) == 1) a[L.index(i, j, k)] = b[L.index(i, j, k)];
      copy_to_dev(const_cast<void*>(f1->base()), a.data(), a.size() * sizeof(real));
    };
    copy_level(&s.u_1, &s.u_2, Masks::XSTAG);
    copy_level(&s.v_1, &s.v_2, Masks::YSTAG);
    copy_level(&s.t_1, &s.t_2, Masks::NOSTAG);
    copy_level(&s.w_1, &s.w_2, Masks::NOSTAG);
    copy_level(&s.ph_1, &s.ph_2, Masks::NOSTAG);
    if (s.P_TKE >= 0) copy_level(&s.q_1[std::size_t(s.P_TKE)], &s.q_2[std::size_t(s.P_TKE)], Masks::NOSTAG);
    {
      std::vector<real> a, b;
      s.mu_1.download(a);
      s.mu_2.download(b);
      const Layout& L = s.mu_1.layout();
      for (int j = L.wj0; j < L.wj1; ++j)
        for (int i = L.wi0; i < L.wi1; ++i)
          if (M.at(Masks::NOSTAG, i, j) == 1) a[L.index(i, j, 0)] = b[L.index(i, j, 0)];
      copy_to_dev(const_cast<void*>(s.mu_1.base()), a.data(), a.size() * sizeof(real));
    }
  }

  // the suite's copy of grid%t_1 for first_rk_step_part2 (conv_t_tendf_to_moist) is grid%t_1 as the move left it
  if (N.m->suite && N.m->suite->t1_lag_set_) N.m->suite->t1_lag_.copy_from(N.m->st->t_1);

  // 6. the radiation driver's copies of the latitudes and longitudes
  if (N.m->suite) N.m->suite->move_latlon(N.m->xlat, N.m->xlong);
  // the output's I_PARENT_START / J_PARENT_START (WRF dmpar: nl_set_i/j_parent_start)
  if (N.hist) N.hist->set_parent_start(N.i_parent_start, N.j_parent_start);
  dev_sync();

  std::fprintf(stderr, " Grid %d New SW corner (in parent x and y): %d %d\n", N.id, N.i_parent_start, N.j_parent_start);
  if (debug()) {
    std::fprintf(stderr, "cppwrf move: %d arrays shifted, %d interpolated\n", nshift, ninterp);
    std::sort(missing.begin(), missing.end());
    missing.erase(std::unique(missing.begin(), missing.end()), missing.end());
    for (const std::string& m : missing) std::fprintf(stderr, "cppwrf move: \"d\" field without an array: %s\n", m.c_str());
    std::map<std::string, int> names;
    for (const Tracked& t : N.reg->fields)
      if (on_grid(t.L, g)) ++names[t.name];
    for (const auto& [n, c] : names)
      std::fprintf(stderr, "cppwrf move: field %s%s%s\n", n.c_str(), c > 1 ? " x" : "", c > 1 ? std::to_string(c).c_str() : "");
  }
}
// ---------------------------------------------------------------- a nest without an input file
namespace {
struct NcFile {  // closes on every path
  int id = -1;
  ~NcFile() { if (id >= 0) nc_close(id); }
};
void nc_ok(int rc, const std::string& what) {
  if (rc != NC_NOERR) throw std::runtime_error("input_from_file = .false.: " + what + ": " + nc_strerror(rc));
}
// Registry DataName -> the names of the variables with it (data/wrf_schema/wrf-4.8.0.tsv, VAR lines)
std::map<std::string, std::vector<std::string>> registry_names() {
  const std::string path = data_dir() + "/wrf_schema/wrf-4.8.0.tsv";
  std::ifstream in(path);
  if (!in) throw std::runtime_error("input_from_file = .false.: cannot read " + path);
  std::map<std::string, std::vector<std::string>> r;
  std::string line, tag, var, dname;
  while (std::getline(in, line)) {
    std::stringstream ss(line);
    if (std::getline(ss, tag, '\t') && tag == "VAR" && std::getline(ss, var, '\t') && std::getline(ss, dname, '\t'))
      r[dname].push_back(var);
  }
  return r;
}
}  // namespace

// share/mediation_integrate.F:662-685 for a nest without an input file, on one task:
//  - init_domain_constants (dyn_em/nest_init_utils.F:4-133): the parent's constants and vertical coordinate,
//    rdx = 1. / dx, rdy = 1. / dy;
//  - med_interp_domain: every Registry "d" field in WRF's order (data/wrf_schema/nest_interpdown-4.8.0.tsv), every
//    mask 1, from the parent as its own start_domain left it;
//  - start_em.F:373-519: CEN_LAT, CEN_LON from the interpolated XLAT, XLONG;
//  - an input variable WRF neither interpolates nor inherits stays at the allocation's 0 (LAI, CLDFRA, SR, ...).
// The species with no variable in the parent's input are 0 on the parent at its start, so on the nest too.
void write_parent_input(Domain& P, const Domain& D1, const ParentInputSpec& S) {
  using namespace nest::move;
  const Grid& pg = P.m->g;
  if (pg.patched()) throw std::runtime_error("input_from_file = .false. in a decomposed run is not supported");
  // the geometry before its first use (the driver checks it for every nest after the domains' build)
  if (S.ratio < 2 || S.nx % S.ratio != 0 || S.ny % S.ratio != 0)
    throw std::runtime_error("input_from_file = .false.: parent_grid_ratio (" + std::to_string(S.ratio) + ") must be >= 2 "
                             "and divide e_we - s_we (" + std::to_string(S.nx) + ") and e_sn - s_sn (" + std::to_string(S.ny) + ")");
  // a hold: ratios 2 to 13 and 15 are compared with WRF in real*8, 2 to 12 in real*4. The references that lift it: QR13 and
  // QR15 of tests/verify/refs/restart_noinput_refs.txt with the r4 build (N3's real*4 files), the same run at another ratio
  const bool f32 = std::is_same_v<real, float>;
  if (S.ratio == 14 || S.ratio > 15 || (f32 && S.ratio > 12))
    throw std::runtime_error("input_from_file = .false. with parent_grid_ratio = " + std::to_string(S.ratio) + " is not supported (" +
                             (f32 ? "FP32: 2 to 12" : "2 to 13 and 15") + " are compared with WRF)");
  Grid g = pg;  // the nest's grid, for the layouts
  g.nx = S.nx;
  g.ny = S.ny;
  // SINT reads 2 parent points beyond the nest's points, the staggered one on the east and north side included: 2 parent
  // cells on the west and south, 3 on the east and north. Whether wrf.exe can do with 2 there is not known: the reference
  // that tells, QEH of tests/verify/refs/parent_input6_refs.txt
  if (S.i_parent_start < 3 || S.j_parent_start < 3 || S.i_parent_start + g.nx / S.ratio + 2 > pg.nx ||
      S.j_parent_start + g.ny / S.ratio + 2 > pg.ny)
    throw std::runtime_error("input_from_file = .false.: the nest needs 2 parent cells between it and its parent's west and "
                             "south edges (i_parent_start, j_parent_start >= 3) and 3 to the east and north edges");
  Geo G;
  G.nide = g.nx + 1;
  G.njde = g.ny + 1;
  G.ipos = S.i_parent_start;
  G.jpos = S.j_parent_start;
  G.nri = G.nrj = S.ratio;
  Masks M;
  M.reset(g.nx, g.ny);
  for (auto& v : M.m) std::fill(v.begin(), v.end(), 1);
  // nl_get_iswater(1), and the nest's grid%iswater, isice, islake: domain 1's (nest_init_utils.F:51-95)
  const int iswater = landuse_att(D1, "ISWATER"), isice = landuse_att(D1, "ISICE"), islake = input_att(D1, "ISLAKE", -1);
  constexpr int shw = 2;  // the intermediate domain, as in move_nest
  const int c_ids = G.ipos - shw, c_ide = c_ids + G.nide / S.ratio + 1 + 2 * shw, c_jds = G.jpos - shw,
            c_jde = c_jds + G.njde / S.ratio + 1 + 2 * shw;
  // interp_mask_water_field's search (up to 5 cells) stops at the parent's edge: beyond it the intermediate domain gets no
  // point of the parent, its land use is 0 there and never the flag
  const int cits = std::max(c_ids - shw, 1), cite = std::min(c_ide + shw, pg.nx), cjts = std::max(c_jds - shw, 1),
            cjte = std::min(c_jde + shw, pg.ny);

  const std::string ppath = P.cfg->get_string("real.dir") + "/" + input_name(P);
  NcFile in, out;
  nc_ok(nc_open(ppath.c_str(), NC_NOWRITE, &in.id), "open " + ppath);

  // ---- the variables of the parent's input
  struct Var {
    std::string name;
    int id = 0;
    nc_type type = 0;
    std::vector<int> dims;
    std::vector<std::size_t> len;  // the parent's
    bool grid = false, xstag = false, ystag = false;
    std::vector<double> v;  // the nest's values
  };
  int ndims = 0, nvars = 0, natts = 0, unlim = -1;
  nc_ok(nc_inq(in.id, &ndims, &nvars, &natts, &unlim), "inquire " + ppath);
  std::vector<std::string> dname(static_cast<std::size_t>(ndims));
  std::vector<std::size_t> dlen(static_cast<std::size_t>(ndims)), nlen;
  char buf[NC_MAX_NAME + 1];
  for (int d = 0; d < ndims; ++d) {
    nc_ok(nc_inq_dim(in.id, d, buf, &dlen[std::size_t(d)]), "dimension");
    dname[std::size_t(d)] = buf;
  }
  nlen = dlen;
  for (int d = 0; d < ndims; ++d) {
    const std::string& n = dname[std::size_t(d)];
    if (n == "west_east") nlen[std::size_t(d)] = std::size_t(g.nx);
    if (n == "west_east_stag") nlen[std::size_t(d)] = std::size_t(g.nx + 1);
    if (n == "south_north") nlen[std::size_t(d)] = std::size_t(g.ny);
    if (n == "south_north_stag") nlen[std::size_t(d)] = std::size_t(g.ny + 1);
  }
  std::vector<Var> vars(static_cast<std::size_t>(nvars));
  std::map<std::string, Var*> by_name;
  for (int i = 0; i < nvars; ++i) {
    Var& v = vars[std::size_t(i)];
    int nd = 0;
    nc_ok(nc_inq_varndims(in.id, i, &nd), "variable");
    v.id = i;
    v.dims.resize(std::size_t(nd));
    nc_ok(nc_inq_var(in.id, i, buf, &v.type, nullptr, v.dims.data(), nullptr), "variable");
    v.name = buf;
    std::size_t n = 1;
    for (int d : v.dims) {
      v.len.push_back(dlen[std::size_t(d)]);
      n *= nlen[std::size_t(d)];
    }
    if (nd >= 2) {
      const std::string &x = dname[std::size_t(v.dims[std::size_t(nd - 1)])], &y = dname[std::size_t(v.dims[std::size_t(nd - 2)])];
      v.grid = x.rfind("west_east", 0) == 0 && y.rfind("south_north", 0) == 0;
      v.xstag = x == "west_east_stag";
      v.ystag = y == "south_north_stag";
    }
    if (v.type != NC_CHAR) v.v.assign(n, 0.0);
    by_name[v.name] = &v;
  }

  // ---- arrays on the parent's and the nest's grid
  auto make = [&](const Grid& q, const Var& v, int nk) {
    Arr a;
    a.L = Layout::make(q, v.xstag ? Stagger::U : v.ystag ? Stagger::V : Stagger::M, 2);
    a.L.nz = nk;
    a.L.sk = std::ptrdiff_t(a.L.total);  // a 2-D layout has no level stride (sk = 0)
    a.L.total *= std::size_t(nk);
    a.esz = int(sizeof(real));
    a.h.assign(a.L.total * sizeof(real), 0);
    return a;
  };
  auto levels = [](const Var& v) {
    std::size_t n = 1;
    for (std::size_t d = 0; d + 2 < v.len.size(); ++d) n *= v.len[d];
    return int(n);
  };
  auto from_file = [&](const Var& v) {
    Arr a = make(pg, v, levels(v));
    std::size_t n = 1;
    for (std::size_t l : v.len) n *= l;
    std::vector<double> x(n);
    nc_ok(nc_get_var_double(in.id, v.id, x.data()), "read " + v.name + " of " + ppath);
    real* p = reinterpret_cast<real*>(a.h.data());
    const std::size_t ni = v.len.back(), nj = v.len[v.len.size() - 2];
    if (int(ni) != a.L.nx || int(nj) != a.L.ny)
      throw std::runtime_error("input_from_file = .false.: " + v.name + " of " + ppath + " is not on its domain's grid");
    for (std::size_t k = 0; k < std::size_t(a.L.nz); ++k)
      for (std::size_t j = 0; j < nj; ++j)
        for (std::size_t i = 0; i < ni; ++i) p[a.L.index(int(i), int(j), int(k))] = real(x[(k * nj + j) * ni + i]);
    return a;
  };
  // a hold in real*4: sea ice under the nest is compared in real*8 (QI of tests/verify/refs/parent_input4_refs.txt); the
  // same run with WRF's default real lifts it
  if (const auto it = by_name.find("SEAICE"); std::is_same_v<real, float> && it != by_name.end()) {
    Arr ice = from_file(*it->second);
    const real* p = reinterpret_cast<const real*>(ice.data());
    for (int j = cjts; j <= cjte; ++j)
      for (int i = cits; i <= cite; ++i)
        if (p[ice.L.index(i - 1, j - 1, 0)] != real(0))
          throw std::runtime_error("input_from_file = .false.: sea ice (SEAICE) of the parent under or next to the nest is not "
                                   "supported in the FP32 build (no comparison with WRF)");
  }
  // a hold: interp_fcn_blint_ll's branches for a parent across 180 degrees and beyond 85 degrees latitude have no WRF run.
  // The references that lift it: QDL, QPO of tests/verify/refs/parent_input5_refs.txt
  if (by_name.count("XLONG") && by_name.count("XLAT")) {
    const Arr lon = from_file(*by_name.at("XLONG")), lat = from_file(*by_name.at("XLAT"));
    const real *lo = reinterpret_cast<const real*>(lon.h.data()), *la = reinterpret_cast<const real*>(lat.h.data());
    double lon0 = 1e30, lon1 = -1e30, lat1 = 0;
    for (int j = cjts; j <= cjte; ++j)
      for (int i = cits; i <= cite; ++i) {
        const double x = double(lo[lon.L.index(i - 1, j - 1, 0)]);
        lon0 = std::min(lon0, x);
        lon1 = std::max(lon1, x);
        lat1 = std::max(lat1, std::fabs(double(la[lat.L.index(i - 1, j - 1, 0)])));
      }
    if (lon1 - lon0 > 180 || lat1 >= 85)
      throw std::runtime_error("input_from_file = .false.: a nest across 180 degrees longitude or beyond 85 degrees latitude is "
                               "not supported (no comparison with WRF)");
  }
  auto from_field = [](const auto& f) {
    Arr a;
    std::vector<real> h;
    f.download(h);
    a.L = f.layout();
    a.esz = int(sizeof(real));
    a.h.resize(h.size() * sizeof(real));
    std::memcpy(a.h.data(), h.data(), a.h.size());
    return a;
  };
  auto as_real = [](Arr& a) {  // an IntField2's values as REAL
    if (!a.integer) return;
    std::vector<unsigned char> r(a.L.total * sizeof(real));
    const int* s = reinterpret_cast<const int*>(a.h.data());
    for (std::size_t q = 0; q < a.L.total; ++q) reinterpret_cast<real*>(r.data())[q] = real(s[q]);
    a.h = std::move(r);
    a.esz = int(sizeof(real));
    a.integer = false;
  };
  // the input fields the parent's own start_domain changes (start_em.F:569-737 and phy_init with Noah: landuse_init's
  // XLAND, IVGTYP from LU_INDEX, LSMINIT's SNOWH, SH2O, CANWAT) and, on a nest, blended (HT, blend_terrain): the model's current values. Every other field is the
  // input's; the model's copy, when it differs, must be one of a field it does not fill (below), or the run stops
  static const std::set<std::string> started = {"phb", "mub", "pb", "alb", "t_init", "xland", "ivgtyp", "snowh", "sh2o",
                                                "canwat", "ht"};
  // table rows without an input variable of their name that need none: the prognostic fields are interpolated by name
  // below (U .. MU), and the nest's own start_domain sets the others at every point, whatever the interpolation gave:
  // ctopo, ctopo2 = 1 (start_em.F:1620-1621; topo_wind is refused), xicem = XICE (landuse_init,
  // module_physics_init.F:2105), W without a W in the input (set_w_surface, start_em.F:1512-1573);
  // o3rad: med_nest_force interpolates the whole field (Registry p2c) before each of the nest's steps, nothing reads it earlier
  static const std::set<std::string> nest_start_sets = {"u_2", "v_2", "w_2", "ph_2", "t_2", "mu_2",
                                                        "ctopo", "ctopo2", "xicem", "o3rad"};
  std::string differing;
  auto parent_field = [&](const std::string& reg, const Var& v) {
    Arr f = from_file(v);
    if (reg == "th_phy_m_t0") return f;  // grid%th_phy_m_t0 is the input's T until the first solve
    Arr m;
    if (!parent_array(P, reg, 0, m)) return f;
    as_real(m);
    const bool same_shape = m.L.nx == f.L.nx && m.L.ny == f.L.ny && std::max(1, m.L.nz) == f.L.nz;
    if (started.count(reg)) {
      if (!same_shape) throw std::runtime_error("input_from_file = .false.: the model's " + reg + " and " + v.name + " differ in shape");
      return m;
    }
    bool differ = !same_shape, zero = true;
    const real *pm = reinterpret_cast<const real*>(m.data()), *pf = reinterpret_cast<const real*>(f.data());
    for (int k = 0; same_shape && k < f.L.nz; ++k)
      for (int j = 0; j < f.L.ny; ++j)
        for (int i = 0; i < f.L.nx; ++i) {
          const real a = pm[m.L.index(i, j, k)];
          zero = zero && a == real(0);
          differ = differ || a != pf[f.L.index(i, j, k)];
        }
    if (differ && !(same_shape && zero)) differing += (differing.empty() ? "" : ", ") + v.name;
    if (differ && debug()) std::fprintf(stderr, "cppwrf parent input: %s: the model's copy differs%s\n", v.name.c_str(), zero ? " (all 0)" : "");
    return f;
  };
  std::map<std::string, Arr> cx, nx;  // the arrays later rows read: LU_INDEX, XLAT, XLAT_U, XLAT_V
  auto store = [&](Var& v, Arr& a) {
    const real* p = reinterpret_cast<const real*>(a.data());
    const std::size_t ni = std::size_t(a.L.nx), nj = std::size_t(a.L.ny);
    if (v.v.size() != ni * nj * std::size_t(a.L.nz)) throw std::logic_error("write_parent_input: the size of " + v.name);
    for (std::size_t k = 0; k < std::size_t(a.L.nz); ++k)
      for (std::size_t j = 0; j < nj; ++j)
        for (std::size_t i = 0; i < ni; ++i) v.v[(k * nj + j) * ni + i] = double(p[a.L.index(int(i), int(j), int(k))]);
  };

  // ---- med_interp_domain
  std::set<std::string> done;
  auto sint = [&](Var& v, Arr c) {
    const int nk = levels(v);
    if (c.L.nx != int(v.len.back()) || c.L.ny != int(v.len[v.len.size() - 2]) || std::max(1, c.L.nz) != nk)
      throw std::runtime_error("input_from_file = .false.: the model's " + v.name + " and the input's differ in shape");
    Arr n = make(g, v, nk);
    interp_fcn_sint(c.view<real>(), n.view<real>(), nk, M, v.xstag ? Masks::XSTAG : v.ystag ? Masks::YSTAG : Masks::NOSTAG,
                    v.xstag, v.ystag, G);
    store(v, n);
    done.insert(v.name);
  };
  auto need = [&](const char* n) -> Var& {
    auto it = by_name.find(n);
    if (it == by_name.end()) throw std::runtime_error("input_from_file = .false.: " + ppath + " lacks " + n);
    return *it->second;
  };
  const dyn::State& st = *P.m->st;
  sint(need("U"), from_field(st.u_2));
  sint(need("V"), from_field(st.v_2));
  if (by_name.count("W")) sint(need("W"), from_field(st.w_2));  // without it the nest's start sets W, as the parent's did
  sint(need("PH"), from_field(st.ph_2));
  sint(need("THM"), from_field(st.t_2));
  sint(need("MU"), from_field(st.mu_2));
  for (int q = 0; q < st.n_scalars(); ++q) {
    const std::string n = wrfinput_scalar_name(st.q_names[std::size_t(q)]);
    auto it = by_name.find(n);
    if (!n.empty() && it != by_name.end()) sint(*it->second, from_field(st.q_2[std::size_t(q)]));
  }
  std::map<std::string, std::string> file_name;  // Registry name -> the input's variable
  for (const auto& [dn, regs] : registry_names())
    if (by_name.count(dn))
      for (const std::string& r : regs) file_name.emplace(r, dn);
  std::string not_in_file;  // interpolated by WRF, no variable of the input, not 0 on the started parent
  for (const InterpRow& row : interp_table()) {
    auto fit = file_name.find(row.field);
    if (fit == file_name.end()) {
      Arr m;
      if (!nest_start_sets.count(row.field) && parent_array(P, row.field, 0, m)) {
        as_real(m);
        const real* pm = reinterpret_cast<const real*>(m.data());
        bool zero = true;
        for (int k = 0; k < std::max(1, m.L.nz); ++k)
          for (int j = 0; j < m.L.ny; ++j)
            for (int i = 0; i < m.L.nx; ++i) zero = zero && pm[m.L.index(i, j, k)] == real(0);
        if (!zero) not_in_file += (not_in_file.empty() ? "" : ", ") + row.field;
      }
      continue;
    }
    Var& v = *by_name.at(fit->second);
    if (!v.grid || done.count(v.name)) continue;
    if (row.xstag != v.xstag || row.ystag != v.ystag)
      throw std::runtime_error("input_from_file = .false.: the staggering of " + v.name);
    Arr c = parent_field(row.field, v);
    const int nk = levels(v), mw = mask_index(row.mask);
    Arr n = make(g, v, nk);
    auto extra = [&](std::map<std::string, Arr>& of, const std::string& name) {
      auto it = of.find(name);
      if (it == of.end())
        throw std::runtime_error("input_from_file = .false.: the interpolation of " + v.name + " needs " + name);
      return it->second.view<real>();
    };
    auto has_extra = [&](const char* e) { return std::find(row.extra.begin(), row.extra.end(), e) != row.extra.end(); };
    const std::string& fn = row.fn;
    if (fn == "interp_fcn") {
      interp_fcn_sint(c.view<real>(), n.view<real>(), nk, M, mw, row.xstag, row.ystag, G);
    } else if (fn == "interp_fcnm" || fn == "interp_fcni" || fn == "interp_fcnm_imask" || fn == "interp_fcnm_lu") {
      interp_nearest(c.view<real>(), n.view<real>(), nk, M, mw, G, fn != "interp_fcnm");
    } else if (fn == "interp_mask_field") {
      interp_mask_field(c.view<real>(), n.view<real>(), nk, M, mw, extra(cx, "lu_index"), extra(nx, "lu_index"),
                        has_extra("n.isice") ? isice : iswater, G);
    } else if (fn == "interp_mask_soil") {
      interp_mask_soil(c.view<real>(), n.view<real>(), nk, M, mw, extra(cx, "lu_index"), extra(nx, "lu_index"), iswater, G);
    } else if (fn == "interp_mask_water_field") {
      interp_mask_water_field(c.view<real>(), n.view<real>(), nk, extra(cx, "lu_index"), extra(nx, "lu_index"),
                              has_extra("n.islake") ? islake : iswater, G, cits, cite, c_ide, cjts, cjte, c_jde);
    } else if (fn == "interp_fcn_blint_ll") {
      std::string lat = "xlat";
      for (const std::string& e : row.extra)
        if (e.compare(0, 6, "n.xlat") == 0) lat = e.substr(2);
      interp_fcn_blint_ll(c.view<real>(), n.view<real>(), M, mw, row.xstag, row.ystag, extra(nx, lat), false, G);
    } else {
      throw std::runtime_error("input_from_file = .false.: the nest interpolation " + fn + " of " + v.name + " is not ported");
    }
    store(v, n);
    done.insert(v.name);
    if (row.field == "lu_index" || row.field == "xlat" || row.field == "xlat_u" || row.field == "xlat_v") {
      cx[row.field] = std::move(c);
      nx[row.field] = std::move(n);
    }
  }
  if (!not_in_file.empty())
    throw std::runtime_error("input_from_file = .false.: fields WRF interpolates from the started parent that the input "
                             "file does not have: " + not_in_file);
  if (!differing.empty())
    throw std::runtime_error("input_from_file = .false.: the parent's start changed input fields whose value for the nest "
                             "is not established: " + differing);

  // ---- init_domain_constants; every variable left keeps the allocation's 0
  static const std::set<std::string> constants = {
      "ZNU", "ZNW", "ZS", "DZS", "FNM", "FNP", "RDNW", "RDN", "DNW", "DN", "T_BASE", "U_BASE", "V_BASE", "QV_BASE",
      "Z_BASE", "CFN", "CFN1", "CF1", "CF2", "CF3", "P_TOP", "DTSEPS", "RESM", "ZETATOP", "T00", "P00", "TLP", "TISO",
      "TLP_STRAT", "P_STRAT", "SAVE_TOPO_FROM_REAL", "THIS_IS_AN_IDEAL_RUN", "LAKE_DEPTH_FLAG", "BATHYMETRY_FLAG",
      "STEP_NUMBER", "C1H", "C2H", "C3H", "C4H", "C1F", "C2F", "C3F", "C4F"};
  std::map<std::string, std::vector<char>> text;  // Times, and variables WRF does not know: the parent's
  for (Var& v : vars) {
    if (v.type == NC_CHAR) {
      std::size_t n = 1;
      for (int d : v.dims) {
        if (nlen[std::size_t(d)] != dlen[std::size_t(d)])
          throw std::runtime_error("input_from_file = .false.: the character variable " + v.name + " on the horizontal grid");
        n *= dlen[std::size_t(d)];
      }
      std::vector<char>& t = text[v.name];
      t.resize(n);
      nc_ok(nc_get_var_text(in.id, v.id, t.data()), "read " + v.name);
    } else if (constants.count(v.name)) {
      nc_ok(nc_get_var_double(in.id, v.id, v.v.data()), "read " + v.name);
    } else if (v.name == "RDX") {
      v.v.assign(v.v.size(), double(real(1.) / S.dx));
    } else if (v.name == "RDY") {
      v.v.assign(v.v.size(), double(real(1.) / S.dy));
    }
  }

  // ---- the file
  std::filesystem::create_directories(std::filesystem::path(S.path).parent_path());
  nc_ok(nc_create(S.path.c_str(), NC_CLOBBER | NC_64BIT_OFFSET, &out.id), "create " + S.path);
  int old = 0;
  nc_set_fill(out.id, NC_NOFILL, &old);
  for (int d = 0; d < ndims; ++d) {
    int id = 0;
    nc_ok(nc_def_dim(out.id, dname[std::size_t(d)].c_str(), d == unlim ? NC_UNLIMITED : nlen[std::size_t(d)], &id), "define a dimension");
  }
  constexpr nc_type rtype = sizeof(real) == 8 ? NC_DOUBLE : NC_FLOAT;
  for (const Var& v : vars) {
    int id = 0, na = 0;
    const nc_type t = v.type == NC_FLOAT || v.type == NC_DOUBLE ? rtype : v.type;
    nc_ok(nc_def_var(out.id, v.name.c_str(), t, int(v.dims.size()), v.dims.data(), &id), "define " + v.name);
    nc_ok(nc_inq_varnatts(in.id, v.id, &na), "attributes");
    for (int a = 0; a < na; ++a) {
      nc_ok(nc_inq_attname(in.id, v.id, a, buf), "attribute");
      nc_ok(nc_copy_att(in.id, v.id, buf, out.id, id), "attribute");
    }
  }
  for (int a = 0; a < natts; ++a) {
    nc_ok(nc_inq_attname(in.id, NC_GLOBAL, a, buf), "attribute");
    nc_ok(nc_copy_att(in.id, NC_GLOBAL, buf, out.id, NC_GLOBAL), "attribute");
  }
  auto att_i = [&](const char* n, int v) { nc_ok(nc_put_att_int(out.id, NC_GLOBAL, n, NC_INT, 1, &v), n); };
  auto att_r = [&](const char* n, double v) { nc_ok(nc_put_att_double(out.id, NC_GLOBAL, n, rtype, 1, &v), n); };
  {  // domain 1's, not the parent's (nest_init_utils.F:51-99)
    const std::string rpath = D1.cfg->get_string("real.dir") + "/" + input_name(D1);
    NcFile root;
    nc_ok(nc_open(rpath.c_str(), NC_NOWRITE, &root.id), "open " + rpath);
    for (const char* n : {"TRUELAT1", "TRUELAT2", "MOAD_CEN_LAT", "STAND_LON", "POLE_LAT", "POLE_LON", "MAP_PROJ", "GMT",
                          "JULYR", "JULDAY", "MMINLU", "NUM_LAND_CAT"}) {
      int at = 0;
      if (nc_inq_attid(root.id, NC_GLOBAL, n, &at) == NC_NOERR)
        nc_ok(nc_copy_att(root.id, NC_GLOBAL, n, out.id, NC_GLOBAL), n);
      else if (nc_inq_attid(out.id, NC_GLOBAL, n, &at) == NC_NOERR)
        nc_ok(nc_del_att(out.id, NC_GLOBAL, n), n);
    }
    if (D1.m && D1.m->bdy_landuse.on) {
      const std::string& lu = D1.m->bdy_landuse.mminlu;
      nc_ok(nc_put_att_text(out.id, NC_GLOBAL, "MMINLU", lu.size(), lu.data()), "MMINLU");
    }
    att_i("ISWATER", iswater);
    att_i("ISICE", isice);
    att_i("ISLAKE", islake);
    att_i("ISURBAN", landuse_att(D1, "ISURBAN"));
    att_i("ISOILWATER", input_att(D1, "ISOILWATER", 14));
  }
  att_i("WEST-EAST_GRID_DIMENSION", g.nx + 1);
  att_i("SOUTH-NORTH_GRID_DIMENSION", g.ny + 1);
  att_i("WEST-EAST_PATCH_END_UNSTAG", g.nx);
  att_i("WEST-EAST_PATCH_END_STAG", g.nx + 1);
  att_i("SOUTH-NORTH_PATCH_END_UNSTAG", g.ny);
  att_i("SOUTH-NORTH_PATCH_END_STAG", g.ny + 1);
  att_i("GRID_ID", S.id);
  att_i("PARENT_ID", S.parent_id);
  att_i("I_PARENT_START", S.i_parent_start);
  att_i("J_PARENT_START", S.j_parent_start);
  att_i("PARENT_GRID_RATIO", S.ratio);
  att_r("DX", double(S.dx));
  att_r("DY", double(S.dy));
  att_r("DT", S.dt);
  auto centre = [&](const char* n) {
    const std::vector<double>& d = need(n).v;
    return double(from_parent::centre(std::vector<real>(d.begin(), d.end()), g.nx, g.ny));
  };
  att_r("CEN_LAT", centre("XLAT"));
  att_r("CEN_LON", centre("XLONG"));
  nc_ok(nc_enddef(out.id), "write " + S.path);
  for (const Var& v : vars) {
    int id = 0;
    nc_ok(nc_inq_varid(out.id, v.name.c_str(), &id), v.name);
    std::vector<std::size_t> st0(v.dims.size(), 0), ct;
    for (int d : v.dims) ct.push_back(nlen[std::size_t(d)]);
    nc_ok(v.type == NC_CHAR ? nc_put_vara_text(out.id, id, st0.data(), ct.data(), text.at(v.name).data())
                            : nc_put_vara_double(out.id, id, st0.data(), ct.data(), v.v.data()), "write " + v.name);
  }
  const int id = out.id;
  out.id = -1;
  nc_ok(nc_close(id), "close " + S.path);
}
#endif

}  // namespace cppwrf::cases::nestmove
