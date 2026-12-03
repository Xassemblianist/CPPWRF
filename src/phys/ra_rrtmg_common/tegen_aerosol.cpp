// SPDX-License-Identifier: GPL-3.0-or-later
#include "phys/ra_rrtmg_common/tegen_aerosol.hpp"

#include <fstream>
#include <stdexcept>

#include "phys/ra_rrtmg_common/fortran_read.hpp"

namespace cppwrf::phys {

namespace {
// aerosol_in's READ (unit,*) x per value (as oznini's): the first value of the next non-blank record, rounded once
// to WRF's REAL
std::vector<rb> read_list(const std::string& path, std::size_t n) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("aer_opt = 1: cannot open " + path);
  std::vector<rb> v(n);
  std::string line;
  for (std::size_t i = 0; i < n; ++i) {
    int st = 0;
    rb x = 0;
    while (st == 0 && std::getline(f, line))
      if ((st = fortran_list_real(line, x)) < 0)
        throw std::runtime_error("aer_opt = 1: bad value in " + path + ": '" + line + "'");
    if (st == 0) throw std::runtime_error("aer_opt = 1: short file " + path);
    v[i] = x;
  }
  return v;
}

// interp_vec (module_physics_init.F) with periodic = .true.: the bracketing indices (0-based) and weights
void interp_vec(const std::vector<rb>& v, rb want, int& l1, int& l2, rb& w1, rb& w2) {
  const int n = int(v.size());
  rb v1 = 0, v2 = 0;
  l1 = -1;
  for (int i = 0; i < n - 1; ++i)
    if (v[i] <= want && v[i + 1] > want) {
      l1 = i; l2 = i + 1; v1 = v[i]; v2 = v[i + 1];
      break;
    }
  if (l1 < 0) {
    l1 = n - 1;
    l2 = 0;
    if (want < v[0]) {
      v1 = v[n - 1] - rb(360.0);
      v2 = v[0];
    } else {
      v1 = v[n - 1];
      v2 = v[0] + rb(360.0);
    }
  }
  w2 = (want - v1) / (v2 - v1);
  w1 = rb(1.0) - w2;
}
}  // namespace

void TegenAerosol::load(const std::string& dir) {
  pin = read_list(dir + "/aerosol_plev.formatted", levsiz);  // hPa
  lat = read_list(dir + "/aerosol_lat.formatted", latsiz);
  lon = read_list(dir + "/aerosol_lon.formatted", lonsiz);
  // aer_p_int brackets each model pressure between increasing levels (WRF: "non-monotonicity suspected")
  for (int k = 1; k < levsiz; ++k)
    if (!(pin[k - 1] < pin[k])) throw std::runtime_error("aer_opt = 1: aerosol_plev.formatted is not increasing");
  // READ order: do ks; do m; do j (lat); do k (level); do i (lon)
  aerodin = read_list(dir + "/aerosol.formatted", std::size_t(nsrc) * nmon * latsiz * levsiz * lonsiz);
}

void TegenAerosol::column(rb xlat, rb xlon, rb* aerodm) const {
  int j1, j2, i1, i2;
  rb wlat1, wlat2, wlon1, wlon2;
  interp_vec(lat, xlat, j1, j2, wlat1, wlat2);
  interp_vec(lon, xlon, i1, i2, wlon1, wlon2);
  auto in = [&](int s, int m, int j, int k, int i) {
    return aerodin[(((std::size_t(s) * nmon + m) * latsiz + j) * levsiz + k) * lonsiz + i];
  };
  for (int s = 0; s < nsrc; ++s)
    for (int m = 0; m < nmon; ++m)
      for (int k = 0; k < levsiz; ++k)
        aerodm[(std::size_t(s) * nmon + m) * levsiz + k] =
            wlon1 * (wlat1 * in(s, m, j1, k, i1) + wlat2 * in(s, m, j2, k, i1)) +
            wlon2 * (wlat1 * in(s, m, j1, k, i2) + wlat2 * in(s, m, j2, k, i2));
}

}  // namespace cppwrf::phys
