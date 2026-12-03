// SPDX-License-Identifier: GPL-3.0-or-later
// The C++ GSL drag (phys/bl_gwdo/gwdo_gsl.hpp) for the columns of generate_inputs.py, in double, or in float with
// --fp32 (the CPU FP32 build's kernel); writes the outputs in driver_gsl.f90's order.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "phys/bl_gwdo/gwdo_gsl.hpp"

using namespace cppwrf;
using namespace cppwrf::phys::bl_gwdo_gsl;

template <typename T>
int run(FILE* f, const char* out) {
  int32_t dims[2];
  T sc[8];
  if (std::fread(dims, 4, 2, f) != 2 || std::fread(sc, sizeof(T), 8, f) != 8) return 1;
  const int n = dims[0], nz = dims[1];
  if (nz > kMaxLevels) return 3;
  auto rd = [&](std::size_t m) {
    std::vector<T> v(m);
    if (std::fread(v.data(), sizeof(T), m, f) != m) std::fprintf(stderr, "short read\n");
    return v;
  };
  const std::size_t n3 = std::size_t(n) * nz, n3w = std::size_t(n) * (nz + 1);
  const std::vector<T> znu = rd(nz);
  std::vector<T> u = rd(n3), v = rd(n3), t = rd(n3), qv = rd(n3), p = rd(n3), pi3d = rd(n3), z = rd(n3), dz = rd(n3),
                 p8w = rd(n3w), rub = rd(n3), rvb = rd(n3), rthb = rd(n3);
  std::vector<std::vector<T>> s2(25);
  for (auto& s : s2) s = rd(n);
  std::vector<int32_t> kpbl(n);
  if (std::fread(kpbl.data(), 4, n, f) != std::size_t(n)) return 1;
  // gwdo_gsl: kpblmax from znu
  int kpblmax = 0;
  for (int k = 1; k <= nz; ++k)
    if (znu[k - 1] > T(0.6)) kpblmax = k + 1;
  const T dx = sc[0], dt = sc[1], cp = sc[2], g = sc[3], rdg = sc[4], ep1 = sc[6], pi = sc[7];
  std::vector<T> d3(8 * n3, T(0)), d2(8 * std::size_t(n), T(0));
  for (int i = 0; i < n; ++i) {
    GslColumn<T> c{};
    for (int k = 0; k <= nz; ++k) c.prsi[k + 1] = p8w[std::size_t(k) * n + i];
    for (int k = 0; k < nz; ++k) {
      const std::size_t x = std::size_t(k) * n + i;
      c.uproj[k + 1] = u[x]; c.vproj[k + 1] = v[x]; c.t1[k + 1] = t[x]; c.q1[k + 1] = qv[x];
      c.prsl[k + 1] = p[x]; c.prslk[k + 1] = pi3d[x]; c.zl[k + 1] = z[x]; c.dz2[k + 1] = dz[x];
      c.rublten[k + 1] = rub[x]; c.rvblten[k + 1] = rvb[x];
    }
    c.xland = s2[0][i]; c.br = s2[1][i]; c.hpbl = s2[2][i]; c.sina = s2[3][i]; c.cosa = s2[4][i];
    c.var = s2[5][i]; c.oc1 = s2[6][i];
    c.oa2d1 = s2[7][i]; c.oa2d2 = s2[8][i]; c.oa2d3 = s2[9][i]; c.oa2d4 = s2[10][i];
    c.ol2d1 = s2[11][i]; c.ol2d2 = s2[12][i]; c.ol2d3 = s2[13][i]; c.ol2d4 = s2[14][i];
    c.varss = s2[15][i];
    c.oa2d1ss = s2[17][i]; c.oa2d2ss = s2[18][i]; c.oa2d3ss = s2[19][i]; c.oa2d4ss = s2[20][i];
    c.ol2d1ss = s2[21][i]; c.ol2d2ss = s2[22][i]; c.ol2d3ss = s2[23][i]; c.ol2d4ss = s2[24][i];
    c.kpbl = kpbl[i];
    gwdo_gsl_run<T>(c, nz, kpblmax, dx, dt, g, cp, rdg, ep1, pi, true, ColumnSlots{});
    for (int k = 0; k < nz; ++k) {
      const std::size_t x = std::size_t(k) * n + i;
      rub[x] = c.rublten[k + 1];
      rvb[x] = c.rvblten[k + 1];
      const T* parts[8] = {c.dtaux3d_ls, c.dtauy3d_ls, c.dtaux3d_bl, c.dtauy3d_bl,
                           c.dtaux3d_ss, c.dtauy3d_ss, c.dtaux3d_fd, c.dtauy3d_fd};
      for (int m = 0; m < 8; ++m) d3[m * n3 + x] = parts[m][k + 1];
    }
    const T sf[8] = {c.dusfcg_ls, c.dvsfcg_ls, c.dusfcg_bl, c.dvsfcg_bl,
                     c.dusfcg_ss, c.dvsfcg_ss, c.dusfcg_fd, c.dvsfcg_fd};
    for (int m = 0; m < 8; ++m) d2[std::size_t(m) * n + i] = sf[m];
  }
  FILE* o = std::fopen(out, "wb");
  if (!o) return 1;
  std::fwrite(rub.data(), sizeof(T), n3, o);
  std::fwrite(rvb.data(), sizeof(T), n3, o);
  std::fwrite(rthb.data(), sizeof(T), n3, o);
  std::fwrite(d3.data(), sizeof(T), d3.size(), o);
  std::fwrite(d2.data(), sizeof(T), d2.size(), o);
  std::fclose(o);
  return 0;
}

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: driver_gsl_cpu IN OUT [--fp32]\n");
    return 2;
  }
  FILE* f = std::fopen(argv[1], "rb");
  if (!f) return 1;
  const bool fp32 = argc > 3 && std::strcmp(argv[3], "--fp32") == 0;
  const int rc = fp32 ? run<float>(f, argv[2]) : run<double>(f, argv[2]);
  std::fclose(f);
  return rc;
}
