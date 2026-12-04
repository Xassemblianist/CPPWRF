// SPDX-License-Identifier: GPL-3.0-or-later
// The C++ side of the WSM5 / WSM3 column test: wsm5_params (wsm5init) and Wsm5Kernel + WSM6's Wsm6EffRadKernel, or
// Wsm3Kernel (its effective radii included), on the slab of generate_inputs.py with the lanes i0 = 0, ni as
// src/dyn/physics_coupling.cpp passes them, in the build's real (driver_wsm_cpu: double, against WRF -r8;
// driver_wsm_cpu_sp: float, against WRF real*4, the inputs rounded to real as driver_wsm5.f90 does); the output
// layout of driver_wsm5.f90 (every value widened to double).
#include <cstdint>
#include <cstdio>
#include <vector>

#include "core/backend.hpp"
#include "core/field.hpp"
#include "phys/mp_wsm3/wsm3.hpp"
#include "phys/mp_wsm5/wsm5.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;

int main(int argc, char** argv) {
  if (argc < 3) { std::fprintf(stderr, "usage: driver_wsm_cpu IN OUT\n"); return 2; }
  FILE* f = std::fopen(argv[1], "rb");
  if (!f) return 1;
  int32_t hdr[5];
  double dt;
  if (std::fread(hdr, 4, 5, f) != 5 || std::fread(&dt, 8, 1, f) != 1) return 1;
  const int ni = hdr[0], nj = hdr[1], nz = hdr[2], nsteps = hdr[3], scheme = hdr[4];
  const std::size_t m = std::size_t(ni) * nz * nj, m2 = std::size_t(ni) * nj;
  std::vector<real> th(m), q(m), qc(m), qr(m), qi(m), qs(m), den(m), pii(m), p(m), delz(m), w(m), rec(m, real(0)),
      rei(m, real(0)), res(m, real(0)), rain(m2), rainncv(m2, real(0)), snow(m2), snowncv(m2, real(0)),
      sr(m2, real(0));
  std::vector<double> b(m);
  auto rd = [&](std::vector<real>& v, std::size_t n) {
    if (std::fread(b.data(), 8, n, f) != n) return false;
    for (std::size_t i = 0; i < n; ++i) v[i] = real(b[i]);
    return true;
  };
  for (auto* v : {&th, &q, &qc, &qr, &qi, &qs, &den, &pii, &p, &delz, &w})
    if (!rd(*v, m)) return 1;
  for (auto* v : {&rain, &snow})
    if (!rd(*v, m2)) return 1;
  std::fclose(f);
  auto wr = [&](const std::vector<real>& v, FILE* o) {
    for (std::size_t i = 0; i < v.size(); ++i) b[i] = double(v[i]);
    std::fwrite(b.data(), 8, v.size(), o);
  };
  // Fortran (i, k, j) order: index i + k * ni + j * ni * nz
  const int sj = ni * nz, sk = ni;
  auto V = [&](std::vector<real>& a) { return View3<real>{a.data(), sj, sk}; };
  auto CV = [&](std::vector<real>& a) { return View3<const real>{a.data(), sj, sk}; };
  auto V2 = [&](std::vector<real>& a) { return View2<real>{a.data(), ni}; };
  const wsm5::Wsm5Params<real> c = wsm5::wsm5_params<real>();
  const real rdt = real(dt);
  FILE* o = std::fopen(argv[2], "wb");
  const double cv[33] = {c.qc0, c.qck1, c.pidnc, c.g1pbr, c.g3pbr, c.g4pbr, c.g5pbro2, c.pvtr, c.pacrr, c.precr1,
                         c.precr2, c.roqimax, c.g1pbs, c.g3pbs, c.g4pbs, c.g5pbso2, c.pvts, c.pacrs, c.precs1,
                         c.precs2, c.pidn0r, c.pidn0s, c.xlv1, scheme == 5 ? c.pacrc : 0., c.pi, c.rslopermax,
                         c.rslopesmax, c.rsloperbmax, c.rslopesbmax, c.rsloper2max, c.rslopes2max, c.rsloper3max,
                         c.rslopes3max};
  std::fwrite(cv, 8, 33, o);
  const Range2D r{0, ni, 0, nj};
  for (int s = 0; s < nsteps; ++s) {
    if (scheme == 5) {
      column_for(r, wsm5::Wsm5Kernel<real, 128>{c, rdt, nz, V(th), V(q), V(qc), V(qr), V(qi), V(qs), CV(den), CV(pii),
                                                  CV(p), CV(delz), V2(rain), V2(rainncv), V2(snow), V2(snowncv),
                                                  V2(sr), 0, ni});
      parallel_for(Range3D{0, ni, 0, nj, 0, nz},
                   wsm6::Wsm6EffRadKernel<real>{c.pidnc, c.pidn0s, real(c.alpha), real(c.n0s), real(c.n0smax), c.t0c,
                                                c.qmin, real(2.49E-6), real(4.99E-6), real(9.99E-6), real(50.E-6),
                                                real(125.E-6), real(999.E-6), CV(th), CV(pii), CV(qc),
                                                  CV(qi), CV(qs), CV(den), V(rec), V(rei), V(res)});
    } else {
      column_for(r, wsm3::Wsm3Kernel<real, 128>{c, rdt, nz, V(th), V(q), V(qc), V(qr), CV(w), CV(den), CV(pii), CV(p),
                                                  CV(delz), V2(rain), V2(rainncv), V2(snow), V2(snowncv), V2(sr),
                                                  V(rec), V(rei), V(res), 0, ni});
    }
    for (auto* v : {&th, &q, &qc, &qr, &qi, &qs, &rec, &rei, &res}) wr(*v, o);
    for (auto* v : {&rain, &rainncv, &snow, &snowncv, &sr}) wr(*v, o);
  }
  std::fclose(o);
  return 0;
}
