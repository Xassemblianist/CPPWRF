// SPDX-License-Identifier: GPL-3.0-or-later
#include "core/halo.hpp"

#include <algorithm>
#include <cstdlib>
#include <initializer_list>
#include <type_traits>
#include <stdexcept>
#include <vector>

namespace cppwrf {

Layout Layout::make(const Grid& g, Stagger s, int rank, bool uniform) {
  Layout L;
  L.nx = g.nxs(s);
  L.ny = g.nys(s);
  L.nz = rank == 3 ? g.nzs(s) : 1;
  if (uniform) {  // horizontally uniform base-state storage: one value per level
    L.si = 0; L.sj = 0; L.sk = rank == 3 ? 1 : 0; L.offset = 0;
    L.total = std::size_t(L.nz);
    return L;
  }
  L.hy = g.hy();
  // the indices held: the whole domain, or the worker's patch (its points, the last face and the lateral halo at
  // the domain's edges) and Grid::halo points around it
  L.wi0 = -Grid::halo;
  L.wi1 = L.nx + Grid::halo;
  L.wj0 = -L.hy;
  L.wj1 = L.ny + L.hy;
  if (g.patched()) {
    L.dom = g.dom;
    L.wi0 = g.pi0 - Grid::halo;
    L.wi1 = (g.pi1 == g.nx ? L.nx : g.pi1) + Grid::halo;
    if (!g.two_d()) {
      L.wj0 = g.pj0 - L.hy;
      L.wj1 = (g.pj1 == g.ny ? L.ny : g.pj1) + L.hy;
    }
  }
  // a row: lpad elements, the points, the halo; the first point after the west halo is aligned (element lpad)
  std::ptrdiff_t pitch = (lpad + (L.wi1 - L.wi0 - Grid::halo) + 31) / 32 * 32;
  L.si = 1;
  L.sj = g.two_d() ? 0 : pitch;
  std::ptrdiff_t plane = pitch * (L.wj1 - L.wj0);
  L.sk = rank == 3 ? plane : 0;
  L.offset = lpad - (L.wi0 + Grid::halo) - L.wj0 * L.sj;
  L.total = std::size_t(plane) * (rank == 3 ? L.nz : 1);
  if (L.total >= (std::size_t(1) << 31)) throw std::runtime_error("field too large for 32-bit view indexing");
  return L;
}

namespace {
// Fills the halo along one direction. a = halo slot (0..nl+nr-1), b = tangential index.
struct HaloLine {
  real* p;
  std::ptrdiff_t sn, st, sk;
  int n;        // number of mass points in this direction
  bool face;    // field staggered on faces in this direction
  bool periodic;
  bool odd;
  bool flat = false;  // specified: copy the outermost row outward (WRF set_physical_bc*)
  bool odd_face = false;  // symmetric: the wall face itself changes sign too (Parity::OddFace)
  int lo = -(1 << 30), hi = 1 << 30;  // the halo points lo <= i < hi only (a patch: those its allocation holds)
  CPPWRF_HD void operator()(int a, int b, int k) const {
    const int nl = face ? 4 : 3;
    int i = a < nl ? (face ? -a : -1 - a) : n + (a - nl);
    if (i < lo || i >= hi) return;
    int src;
    if (flat) {
      const int last = face ? n : n - 1;
      src = i < 0 ? 0 : (i > last ? last : i);
    } else if (periodic) {
      src = ((i % n) + n) % n;  // modular: also for n < halo width (WRF's sequential copy wraps the same way)
    } else if (face) {
      src = i <= 0 ? -i : 2 * n - i;
    } else {
      src = i < 0 ? -1 - i : 2 * n - 1 - i;
    }
    real* base = p + b * st + k * sk;
    real v = base[src * sn];
    // symmetric: the wall face itself (src == i) keeps its value (WRF set_physical_bc3d fills only
    // ids-1.. / ide+1..: u(ids-i) = -u(ids+i)); odd fields change sign in the mirror
    if (!periodic && !flat && src == i) {
      if (odd_face) base[i * sn] = -v;
      return;
    }
    if (!periodic && !flat && odd) v = -v;
    base[i * sn] = v;
  }
};

struct HaloLineT {  // HaloLine with (tangential, slot) thread order
  HaloLine h;
  CPPWRF_HD void operator()(int b, int a, int k) const { h(a, b, k); }
};

// The halo slots a0 <= a < a1 of one direction that hold a point lo <= i < hi (HaloLine's mapping a -> i): the
// other slots' threads return at once. A patch inside the domain along a direction (a decomposed run) holds none of
// them there, except face slot 0 (i = 0) of a patch whose allocation reaches index 0 (a patch 3 points from the
// edge: a face field's i = 0 is in its halo); otherwise its pass does nothing. Empty: a0 >= a1.
struct SlotRange {
  int a0 = 8, a1 = 0;
  void add(bool face, int n, int lo, int hi) {
    const int nl = face ? 4 : 3, na = face ? 8 : 6;
    for (int a = 0; a < na; ++a) {
      const int i = a < nl ? (face ? -a : -1 - a) : n + (a - nl);
      if (i < lo || i >= hi) continue;
      a0 = std::min(a0, a);
      a1 = std::max(a1, a + 1);
    }
  }
};
// Passes and slots without work skipped (SlotRange): on unless CPPWRF_HALO_SKIP=0 (every launch over all 8 slots,
// as before; an A/B in one binary). A CPPWRF_TILE_CHECK run launches all (the check counts each launch). The
// launched threads compute the same points with the same operations either way.
static bool halo_skip_on() {
  static const bool env = [] {
    const char* e = std::getenv("CPPWRF_HALO_SKIP");
    return !(e && *e == '0');
  }();
  return env && tile::ctx.patch && !tile::hooks.check;
}

// Several fields in one launch per direction; field f and level k are folded into the third
// index (kk = f * nkmax + k). In the y pass the x index is the fastest thread index (coalesced).
// Up to 12 fields per launch; CPPWRF_HALO_MERGE=0: 8, the launches (and their arguments) of the rounds before the merge
constexpr int kMaxFields = 12, kMaxFieldsOld = 8;
template <int N> struct HaloMulti {
  int nf, nkmax;
  real* p[N];
  std::ptrdiff_t st[N], sk[N];
  int nk[N];
  int t0[N], t1[N];  // tangential range of field f
  int lo[N], hi[N];  // the halo points along the filled direction (HaloLine::lo, hi)
  bool face[N], odd[N], odd_face[N];
  std::ptrdiff_t sn;  // stride along the filled direction (1 for x, pitch for y): per field below
  std::ptrdiff_t snf[N];
  int n; bool periodic, ydir, flat;
  // Both passes are launched with the tangential index as the fastest thread index and the
  // halo slot (8) as the second one: all lanes of a warp busy (the slot range is only 8 wide).
  CPPWRF_HD void operator()(int x, int y, int kk) const {
    const int f = kk / nkmax, k = kk - f * nkmax;
    if (f >= nf || k >= nk[f]) return;
    const int a = y, b = x;  // a = halo slot, b = tangential index
    const int na = face[f] ? 8 : 6;
    if (a >= na) return;
    if (b < t0[f] || b >= t1[f]) return;
    HaloLine h{p[f], snf[f], st[f], sk[f], n, face[f], periodic, odd[f], flat, odd_face[f], lo[f], hi[f]};
    h(a, b, k);
  }
};

// A decomposed run (core/tiles.hpp). First the exchange: the points the other patches own inside this patch's
// allocation. Then, x before y: the boundary fill of the direction on the halo points the allocation holds (their
// sources are inside it too), over its tangential range; a periodic direction with several patches along it takes
// the halo from the patch that owns the wrapped point instead (tile::hooks.wrap). The halo lines' index space is not
// (i, j): the launches are not clipped to the patch (tile::Whole). No decomposition: the fill of the whole halo.
void exchange_bases(const void* const* b, int n) {
  if (tile::ctx.patch && tile::hooks.exchange) tile::hooks.exchange(b, n, false);
}
bool wraps(const Layout& L, int axis) { return tile::ctx.patch && tile::hooks.wraps && tile::hooks.wraps(L.dom, axis); }

void fill_impl(real* p, const Layout& L, const Grid& g, bool ux, bool vy, Parity px, Parity py) {
  const void* const base = p - L.offset;
  exchange_bases(&base, 1);
  const tile::Whole whole;
  const int nk = L.nz;
  if (wraps(L, 0)) {
    tile::hooks.wrap(&base, 1, 0);
    tile::after_launch("halo wrap x");  // the check counts the launch of a run with one patch
  } else {  // x direction over interior rows
    HaloLine h{p, 1, L.sj, L.sk, g.nx, ux, g.bc_x == BC::Periodic, px != Parity::Even, g.flat_x(), px == Parity::OddFace,
               L.wi0, L.wi1};
    int a0 = 0, a1 = ux ? 8 : 6;
    if (halo_skip_on()) {
      SlotRange sr;
      sr.add(ux, g.nx, L.wi0, L.wi1);
      a0 = sr.a0; a1 = sr.a1;
    }
    if (a0 < a1) parallel_for(Range3D{L.j0(), L.j1(), a0, a1, 0, nk}, HaloLineT{h});  // rows as the fastest thread index
  }
  if (g.two_d()) return;
  if (wraps(L, 1)) {
    tile::hooks.wrap(&base, 1, 1);
    tile::after_launch("halo wrap y");
  } else {  // y direction over full x extent incl. halos -> corners
    HaloLine h{p, L.sj, 1, L.sk, g.ny, vy, g.bc_y == BC::Periodic, py != Parity::Even, g.flat_y(), py == Parity::OddFace,
               L.wj0, L.wj1};
    int a0 = 0, a1 = vy ? 8 : 6;
    if (halo_skip_on()) {
      SlotRange sr;
      sr.add(vy, g.ny, L.wj0, L.wj1);
      a0 = sr.a0; a1 = sr.a1;
    }
    if (a0 < a1) parallel_for(Range3D{a0, a1, L.wi0, L.wi1, 0, nk}, h);
  }
}
}  // namespace

template <int N>
static void fill_batches(const std::vector<HaloField>& v, std::vector<const void*>& b, const Grid& g);

// exchanged: the exchange was made already (FillAsync)
static void fill_many(const std::vector<HaloField>& all, const Grid& g, bool exchanged = false) {
  if (all.empty()) return;
  std::vector<const void*> b;
  if (tile::ctx.patch) {
    b.reserve(all.size());
    for (const HaloField& f : all) b.push_back(f.p - f.L.offset);
    if (!exchanged) exchange_bases(b.data(), int(b.size()));
  }
  // the boundary fill: the fields that are not exchanged only (in their order)
  std::vector<HaloField> filled;
  const std::vector<HaloField>* vp = &all;
  if (std::any_of(all.begin(), all.end(), [](const HaloField& f) { return !f.fill; })) {
    filled.reserve(all.size());
    b.clear();
    for (const HaloField& f : all)
      if (f.fill) {
        filled.push_back(f);
        if (tile::ctx.patch) b.push_back(f.p - f.L.offset);
      }
    vp = &filled;
  }
  const std::vector<HaloField>& v = *vp;
  if (v.empty()) return;
  if (halo_merge_on()) fill_batches<kMaxFields>(v, b, g);
  else fill_batches<kMaxFieldsOld>(v, b, g);
}

template <int N>
static void fill_batches(const std::vector<HaloField>& v, std::vector<const void*>& b, const Grid& g) {
  const tile::Whole whole;
  const bool wrap_x = wraps(v[0].L, 0), wrap_y = !g.two_d() && wraps(v[0].L, 1);
  // each field's x pass before its y pass: every x pass, then every y pass (the fields are distinct)
  for (int pass = 0; pass < (g.two_d() ? 1 : 2); ++pass) {
    if (pass == 0 ? wrap_x : wrap_y) {
      if (!tile::hooks.check) {
        tile::hooks.wrap(b.data(), int(b.size()), pass);
        for (std::size_t s0 = 0; s0 < v.size(); s0 += N) tile::after_launch("halo wrap");  // as the launches below
      } else {  // CPPWRF_TILE_CHECK compares after each launch below: the fields of that launch, then the check
        for (std::size_t s0 = 0; s0 < v.size(); s0 += N) {
          tile::hooks.wrap(b.data() + s0, int(std::min<std::size_t>(N, v.size() - s0)), pass);
          tile::after_launch("halo wrap");
        }
      }
      continue;
    }
    for (std::size_t s0 = 0; s0 < v.size(); s0 += N) {
      const int nf = int(std::min<std::size_t>(N, v.size() - s0));
      HaloMulti<N> h{};
      int nkmax = 1, ta = 1 << 30, tb = -(1 << 30);
      for (int f = 0; f < nf; ++f) {
        const HaloField& fld = v[s0 + f];
        const Layout& L = fld.L;
        const bool ux = fld.st == Stagger::U, vy = fld.st == Stagger::V;
        nkmax = std::max(nkmax, L.nz);
        h.p[f] = fld.p;
        h.sk[f] = L.sk;
        h.nk[f] = L.nz;
        if (pass == 0) {  // x pass: along i (stride 1), tangential j over interior rows (as fill_impl)
          h.snf[f] = 1; h.st[f] = L.sj; h.t0[f] = L.j0(); h.t1[f] = L.j1(); h.face[f] = ux;
          h.lo[f] = L.wi0; h.hi[f] = L.wi1;
          h.odd[f] = fld.px != Parity::Even; h.odd_face[f] = fld.px == Parity::OddFace;
        } else {  // y pass: along j (stride sj), tangential i over the full x extent incl. halos
          h.snf[f] = L.sj; h.st[f] = 1; h.t0[f] = L.wi0; h.t1[f] = L.wi1; h.face[f] = vy;
          h.lo[f] = L.wj0; h.hi[f] = L.wj1;
          h.odd[f] = fld.py != Parity::Even; h.odd_face[f] = fld.py == Parity::OddFace;
        }
        ta = std::min(ta, h.t0[f]);
        tb = std::max(tb, h.t1[f]);
      }
      h.nf = nf;
      h.nkmax = nkmax;
      if (pass == 0) { h.n = g.nx; h.periodic = g.bc_x == BC::Periodic; h.ydir = false; h.flat = g.flat_x(); }
      else { h.n = g.ny; h.periodic = g.bc_y == BC::Periodic; h.ydir = true; h.flat = g.flat_y(); }
      int a0 = 0, a1 = 8;
      if (halo_skip_on()) {
        SlotRange sr;
        for (int f = 0; f < nf; ++f) sr.add(h.face[f], h.n, h.lo[f], h.hi[f]);
        a0 = sr.a0; a1 = sr.a1;
      }
      if (a0 < a1) parallel_for(Range3D{ta, tb, a0, a1, 0, nf * nkmax}, h);
    }
  }
}

template <class F> static void fill_ptrs(const std::vector<F*>& fs, const Grid& g) {
  std::vector<HaloField> v;
  v.reserve(fs.size());
  for (F* f : fs) v.emplace_back(*f);
  fill_many(v, g);
}

void fill_halos(std::initializer_list<Field3*> fs, const Grid& g) { fill_ptrs(std::vector<Field3*>(fs), g); }
void fill_halos(const std::vector<Field3*>& fs, const Grid& g) { fill_ptrs(fs, g); }
void fill_halos(std::initializer_list<Field2*> fs, const Grid& g) { fill_ptrs(std::vector<Field2*>(fs), g); }
void fill_halos(std::initializer_list<HaloField> fs, const Grid& g) { fill_many(std::vector<HaloField>(fs), g); }
void fill_halos(const std::vector<HaloField>& fs, const Grid& g) { fill_many(fs, g); }

bool halo_merge_on() {
  static const bool on = [] {
    const char* e = std::getenv("CPPWRF_HALO_MERGE");
    return !(e && *e == '0') && !std::getenv("CPPWRF_VM_DUMP");  // set at all: vm_dump::open dumps
  }();
  return on;
}

bool halo_overlap_on() {
  static const bool env = [] {
    const char* e = std::getenv("CPPWRF_HALO_OVERLAP");
    return !(e && *e == '0');
  }();
  return env && tile::ctx.on && tile::hooks.exchange_begin && !tile::hooks.check;
}

FillAsync::~FillAsync() {
  // an exception between begin and finish: the run is stopping (the exchange's state is the worker's, freed with it)
}
void FillAsync::begin(std::vector<HaloField> fs, const Grid& g) {
  if (open_) throw std::logic_error("FillAsync: begun twice");
  fs_ = std::move(fs);
  g_ = &g;
  open_ = true;
  exchanged_ = halo_overlap_on();
  if (!exchanged_) return;
  std::vector<const void*> b;
  b.reserve(fs_.size());
  for (const HaloField& f : fs_) b.push_back(f.p - f.L.offset);
  tile::hooks.exchange_begin(b.data(), int(b.size()));
}
void FillAsync::finish() {
  if (!open_) throw std::logic_error("FillAsync: finish without begin");
  open_ = false;
  if (exchanged_) tile::hooks.exchange_finish();
  fill_many(fs_, *g_, exchanged_);
}

InteriorBox interior_box(const Grid& g, int w) {
  if (!halo_overlap_on()) return InteriorBox{false, 0, 0, 0, 0};
  constexpr int lo = -(1 << 30), hi = 1 << 30;
  const int i0 = g.pi0 + w, i1 = g.pi1 - w;
  const int j0 = g.two_d() ? lo : g.pj0 + w, j1 = g.two_d() ? hi : g.pj1 - w;
  if (i1 <= i0 || j1 <= j0) return InteriorBox{false, 0, 0, 0, 0};
  return InteriorBox{true, i0, i1, j0, j1};
}

void fill_halo(Field3& f, const Grid& g, Parity px, Parity py) {
  fill_impl(f.data(), f.layout(), g, f.stagger() == Stagger::U, f.stagger() == Stagger::V, px, py);
}
void fill_halo(Field2& f, const Grid& g, Parity px, Parity py) {
  fill_impl(f.data(), f.layout(), g, f.stagger() == Stagger::U, f.stagger() == Stagger::V, px, py);
}
void fill_halo(Field3& f, const Grid& g) {
  fill_halo(f, g, f.stagger() == Stagger::U ? Parity::Odd : Parity::Even,
            f.stagger() == Stagger::V ? Parity::Odd : Parity::Even);
}
void fill_halo(Field2& f, const Grid& g) { fill_halo(f, g, Parity::Even, Parity::Even); }

}  // namespace cppwrf
