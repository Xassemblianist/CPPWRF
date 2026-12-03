// SPDX-License-Identifier: GPL-3.0-or-later
// The C++ Shin-Hong PBL (phys/bl_shinhong/shinhong.hpp) for the columns of generate_inputs.py, in double, or in float
// with --fp32 (the CPU FP32 build's kernel); writes the outputs in driver_shinhong.f90's order.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "phys/bl_shinhong/shinhong.hpp"

using namespace cppwrf;
using namespace cppwrf::phys::bl_shinhong;

template <typename T>
int run(FILE* f, const char* out) {
  int32_t dims[2], flags[5];
  T dt, cst[10];
  if (std::fread(dims, 4, 2, f) != 2 || std::fread(&dt, sizeof(T), 1, f) != 1 || std::fread(flags, 4, 5, f) != 5 ||
      std::fread(cst, sizeof(T), 10, f) != 10)
    return 1;
  const int n = dims[0], nz = dims[1];
  if (nz > kMaxLevels || nz < 3) return 3;
  auto rd = [&](std::size_t m) {
    std::vector<T> v(m);
    if (std::fread(v.data(), sizeof(T), m, f) != m) std::fprintf(stderr, "short read\n");
    return v;
  };
  const std::size_t n3 = std::size_t(n) * nz, n3w = std::size_t(n) * (nz + 1);
  const std::vector<T> u = rd(n3), v = rd(n3), t = rd(n3), qv = rd(n3), qc = rd(n3), qi = rd(n3), p = rd(n3),
                       p8w = rd(n3w), pi3d = rd(n3), dz = rd(n3), rthr = rd(n3), tke_in = rd(n3);
  std::vector<std::vector<T>> s2(18);
  for (auto& s : s2) s = rd(n);
  std::fclose(f);
  ShinHongParams<T> prm{};
  prm.dt = dt; prm.cp = cst[0]; prm.g = cst[1]; prm.rovcp = cst[2]; prm.rd = cst[3]; prm.ep1 = cst[5];
  prm.ep2 = cst[6]; prm.karman = cst[7]; prm.xlv = cst[8]; prm.rv = cst[9];
  prm.f_qc = flags[0] == 1; prm.f_qi = flags[1] == 1; prm.nonlocal_flux = flags[2] == 1;
  prm.scu_mixing = flags[3] == 1; prm.dissipative_heating = flags[4] == 1;
  std::vector<T> o3(10 * n3, T(0)), o2(6 * std::size_t(n), T(0));
  for (int i = 0; i < n; ++i) {
    ShinHongColumn<T> c{};
    for (int k = 0; k <= nz; ++k) c.p2di[k + 1] = p8w[std::size_t(k) * n + i];
    for (int k = 0; k < nz; ++k) {
      const std::size_t x = std::size_t(k) * n + i;
      c.ux[k + 1] = u[x]; c.vx[k + 1] = v[x]; c.tx[k + 1] = t[x]; c.qvx[k + 1] = qv[x]; c.qcx[k + 1] = qc[x];
      c.qix[k + 1] = qi[x]; c.p2d[k + 1] = p[x]; c.pi2d[k + 1] = pi3d[x]; c.dz8w2d[k + 1] = dz[x];
      c.rthraten[k + 1] = rthr[x]; c.tke[k + 1] = tke_in[x];
    }
    c.psfcpa = s2[0][i]; c.znt = s2[1][i]; c.ust = s2[2][i]; c.psim = s2[3][i]; c.psih = s2[4][i];
    c.xland = s2[5][i]; c.hfx = s2[6][i]; c.qfx = s2[7][i]; c.wspd = s2[8][i]; c.br = s2[9][i]; c.u10 = s2[10][i];
    c.v10 = s2[11][i]; c.uox = s2[12][i]; c.vox = s2[13][i]; c.corf = s2[14][i]; c.dxmeter = s2[15][i];
    c.ctopo = s2[16][i]; c.ctopo2 = s2[17][i];
    shinhong_run<T>(c, nz, prm, ColumnSlots{});
    for (int k = 0; k < nz; ++k) {
      const std::size_t x = std::size_t(k) * n + i;
      const T* outs[10] = {c.utnp, c.vtnp, c.ttnp, c.qvtnp, c.qctnp, c.qitnp, c.exch_hx, c.exch_mx, c.tke, c.el_pbl};
      for (int m = 0; m < 10; ++m) o3[m * n3 + x] = outs[m][k + 1];
    }
    const T sf[6] = {c.hpbl, c.wstar, c.delta, T(c.kpbl), c.u10, c.v10};
    for (int m = 0; m < 6; ++m) o2[std::size_t(m) * n + i] = sf[m];
  }
  FILE* o = std::fopen(out, "wb");
  if (!o) return 1;
  std::fwrite(o3.data(), sizeof(T), o3.size(), o);
  std::fwrite(o2.data(), sizeof(T), o2.size(), o);
  std::fclose(o);
  return 0;
}

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: driver_shinhong_cpu IN OUT [--fp32]\n");
    return 2;
  }
  FILE* f = std::fopen(argv[1], "rb");
  if (!f) return 1;
  const bool fp32 = argc > 3 && std::strcmp(argv[3], "--fp32") == 0;
  return fp32 ? run<float>(f, argv[2]) : run<double>(f, argv[2]);
}
