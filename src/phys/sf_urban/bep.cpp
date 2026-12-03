// SPDX-License-Identifier: GPL-3.0-or-later
#include "phys/sf_urban/bep.hpp"

#include <stdexcept>
#include <string>

#include "core/libm.hpp"

namespace cppwrf::phys::bep {
namespace {

// fprls (module_sf_bep.F:2939-2964)
real fprls(real a, real b, real c) {
  constexpr real pi = C::pi;
  const real x = a / c, y = b / c;
  if (a == real(0) || b == real(0.)) return real(0.);
  const real sx = libm::pow(real(1.) + x * x, real(.5)), sy = libm::pow(real(1.) + y * y, real(.5));
  real f = libm::log(libm::pow((real(1.) + x * x) * (real(1.) + y * y) / (real(1.) + x * x + y * y), real(.5))) +
           y * sx * libm::atan(y / sx) + x * sy * libm::atan(x / sy) - y * libm::atan(y) - x * libm::atan(x);
  return f * real(2.) / (pi * x * y);
}

// fnrms (2969-2997)
real fnrms(real a, real b, real c) {
  constexpr real pi = C::pi;
  const real x = a / b, y = c / b;
  const real z = x * x + y * y;
  if (y == real(0) || x == real(0)) return real(0.);
  const real a1 = libm::log((real(1.) + x * x) * (real(1.) + y * y) / (real(1.) + z));
  const real a2 = y * y * libm::log(y * y * (real(1.) + z) / z / (real(1.) + y * y));
  const real a3 = x * x * libm::log(x * x * (real(1.) + z) / z / (real(1.) + x * x));
  const real a4 = y * libm::atan(real(1.) / y);
  const real a5 = x * libm::atan(real(1.) / x);
  const real sz = std::sqrt(z);
  const real a6 = sz * libm::atan(real(1.) / sz);
  real f = real(0.25) * (a1 + a2 + a3) + a4 + a5 - a6;
  return f / (pi * y);
}

// view_factors (2775-2934) for street direction id of class c (dxy the street length, ws its width)
void view_factors(BepClass& c, int nzu, int id, real dxy, real ws) {
  const real* z = c.z_u;
  const real hut = z[nzu];
  for (int jz = 0; jz < nzu; ++jz) {
    for (int iz = 0; iz < nzu; ++iz) {
      const real f123 = fprls(dxy, std::abs(z[jz + 1] - z[iz]), ws);
      const real f23 = fprls(dxy, std::abs(z[jz + 1] - z[iz + 1]), ws);
      const real f12 = fprls(dxy, std::abs(z[jz] - z[iz]), ws);
      const real f2 = fprls(dxy, std::abs(z[jz] - z[iz + 1]), ws);
      const real a123 = dxy * (std::abs(z[jz + 1] - z[iz]));
      const real a12 = dxy * (std::abs(z[jz] - z[iz]));
      const real a23 = dxy * (std::abs(z[jz + 1] - z[iz + 1]));
      const real a1 = dxy * (std::abs(z[iz + 1] - z[iz]));
      const real a2 = dxy * (std::abs(z[jz] - z[iz + 1]));
      const real a3 = dxy * (std::abs(z[jz + 1] - z[jz]));
      const real ftot = real(0.5) * (a123 * f123 - a23 * f23 - a12 * f12 + a2 * f2) / a1;
      c.fww[id][iz][jz] = ftot * a1 / a3;
    }
    {  // ground to wall
      const real f12 = fnrms(z[jz + 1], dxy, ws);
      const real f1 = fnrms(z[jz], dxy, ws);
      const real a1 = ws * dxy, a12 = ws * dxy;
      const real a4 = (z[jz + 1] - z[jz]) * dxy;
      const real ftot = (a12 * f12 - a12 * f1) / a1;
      c.fgw[id][jz] = ftot * a1 / a4;
    }
    {  // sky to wall
      const real f12 = fnrms(hut - z[jz], dxy, ws);
      const real f1 = fnrms(hut - z[jz + 1], dxy, ws);
      const real a1 = ws * dxy, a12 = ws * dxy;
      const real a4 = (z[jz + 1] - z[jz]) * dxy;
      const real ftot = (a12 * f12 - a12 * f1) / a1;
      c.fsw[id][jz] = ftot * a1 / a4;
    }
  }
  for (int iz = 0; iz < nzu; ++iz) {  // wall to sky
    const real f12 = fnrms(ws, dxy, hut - z[iz]);
    const real f1 = fnrms(ws, dxy, hut - z[iz + 1]);
    const real a1 = (z[iz + 1] - z[iz]) * dxy;
    const real a2 = (hut - z[iz + 1]) * dxy;
    const real a12 = (hut - z[iz]) * dxy;
    const real a4 = ws * dxy;
    const real ftot = (a12 * f12 - a2 * f1) / a1;
    c.fws[id][iz] = ftot * a1 / a4;
  }
  for (int iz = 0; iz < nzu; ++iz) {  // wall to ground
    const real f12 = fnrms(ws, dxy, z[iz + 1]);
    const real f1 = fnrms(ws, dxy, z[iz]);
    const real a1 = (z[iz + 1] - z[iz]) * dxy;
    const real a2 = z[iz] * dxy;
    const real a12 = z[iz + 1] * dxy;
    const real a4 = ws * dxy;
    const real ftot = (a12 * f12 - a2 * f1) / a1;
    c.fwg[id][iz] = ftot * a1 / a4;
  }
  c.fsg[id] = fprls(dxy, ws, hut);  // sky to ground
}

}  // namespace

std::vector<BepClass> bep_classes(const urban::UrbanTables& t, const BepTable& bt, int nurbm) {
  if (t.icate != nurbm)
    throw std::runtime_error("BEP: the URBPARM table has " + std::to_string(t.icate) + " urban categories, the model " +
                             std::to_string(nurbm) + " (use_wudapt_lcz): not supported");
  // init_para (3000-3108): the table values back in SI units (the UCM converted CAP* / AKS* when it read them)
  constexpr real k6 = (real(1.0) / real(4.1868)) * real(1.E-6), k2 = (real(1.0) / real(4.1868)) * real(1.E-2);
  std::vector<BepClass> out(static_cast<std::size_t>(nurbm));
  real h_b[kNurbMax][kNz] = {}, d_b[kNurbMax][kNz] = {};
  for (int iu = 0; iu < nurbm; ++iu) {
    BepClass& c = out[static_cast<std::size_t>(iu)];
    c = BepClass{};
    c.csw = t.capb[iu] / k6;
    c.csr = t.capr[iu] / k6;
    c.csg = t.capg[iu] / k6;
    c.alaw = t.aksb[iu] / c.csw / k2;
    c.alar = t.aksr[iu] / c.csr / k2;
    c.alag = t.aksg[iu] / c.csg / k2;
    c.albw = t.albb[iu];
    c.albr = t.albr[iu];
    c.albg = t.albg[iu];
    c.emw = t.epsb[iu];
    c.emr = t.epsr[iu];
    c.emg = t.epsg[iu];
    c.nd = bt.numdir[iu];
    if (kNdm < c.nd)
      throw std::runtime_error("ndm too small in module_sf_bep, please increase to at least " + std::to_string(c.nd) +
                               " (WRF stops)");
    if (kNz < bt.numhgt[iu] + 3)
      throw std::runtime_error("nz_um too small in module_sf_bep, please increase to at least " +
                               std::to_string(bt.numhgt[iu] + 3) + " (WRF stops)");
    for (int i = 0; i < bt.numhgt[iu]; ++i) {
      h_b[iu][i] = bt.height_bin[iu][i];
      d_b[iu][i] = bt.hpercent_bin[iu][i];
    }
  }
  // icBEP (2668-2770): the urban levels and the probabilities of the building heights
  real z_u[kNz];
  z_u[0] = real(0.);
  for (int iz = 0; iz < kNz - 1; ++iz) z_u[iz + 1] = z_u[iz] + C::dz_u;
  for (int iu = 0; iu < nurbm; ++iu) {
    real dtot = real(0.);
    for (int l = 0; l < kNz; ++l) dtot = dtot + d_b[iu][l];
    for (int l = 0; l < kNz; ++l) d_b[iu][l] = d_b[iu][l] / dtot;
  }
  for (int iu = 0; iu < nurbm; ++iu) {
    BepClass& c = out[static_cast<std::size_t>(iu)];
    for (int iz = 0; iz < kNz; ++iz) {
      c.z_u[iz] = z_u[iz];
      c.ss[iz] = real(0.);
      c.pb[iz] = real(0.);
    }
    real hbmax = real(0.);
    for (int l = 0; l < kNz; ++l)
      if (h_b[iu][l] > hbmax) hbmax = h_b[iu][l];
    int iz = 1;  // WRF's 1-based loop index after DO iz_u = 1, nz_um-1 (exit at GO TO 10)
    for (; iz <= kNz - 1; ++iz)
      if (z_u[iz] > hbmax) break;  // z_u(iz_u+1) > hbmax
    const int nz_u = iz + 1;
    if (nz_u + 1 > kNz)
      throw std::runtime_error("BEP: buildings of urban class " + std::to_string(iu + 1) +
                               " reach the top of the urban grid (nz_um = 18; WRF writes past its arrays)");
    real ss_u[kNz] = {}, pb_u[kNz] = {};
    for (int id = 0; id < c.nd; ++id) {
      for (int k = 0; k < nz_u; ++k) {
        ss_u[k] = real(0.);
        for (int l = 0; l < kNz; ++l)
          if (z_u[k] <= h_b[iu][l] && z_u[k + 1] > h_b[iu][l]) ss_u[k] = ss_u[k] + d_b[iu][l];
      }
      pb_u[0] = real(1.);
      for (int k = 0; k < nz_u; ++k) pb_u[k + 1] = c_max(pb_u[k] - ss_u[k], real(0.));
    }
    // param (910-1075) without NUDAPT morphology (icBEPHI_XY: ss_urb = 0, so ihu = 0)
    for (int k = 0; k <= nz_u; ++k) {
      c.ss[k] = ss_u[k];
      c.pb[k] = pb_u[k];
    }
    c.nzu = nz_u;
    for (int id = 0; id < c.nd; ++id) {
      c.z0[id][0] = t.z0g[iu];
      for (int k = 1; k <= c.nzu; ++k) c.z0[id][k] = t.z0r[iu];
    }
    for (int id = 0; id < c.nd; ++id) {
      c.strd[id] = real(100000.);
      c.drst[id] = bt.street_direction[iu][id] * C::pi / real(180.);
      c.ws[id] = bt.street_width[iu][id];
      c.bs[id] = bt.building_width[iu][id];
      // (bs <= 1 or bs >= 150 and the same for ws: the table values again)
    }
    // icBEP_XY (3321-3377)
    for (int id = 0; id < c.nd; ++id) view_factors(c, c.nzu, id, c.strd[id], c.ws[id]);
  }
  return out;
}

}  // namespace cppwrf::phys::bep
