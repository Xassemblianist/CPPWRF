// SPDX-License-Identifier: GPL-3.0-or-later
#include "phys/sf_urban/bep.hpp"

#include <cmath>
#include <cstdio>

#include <stdexcept>
#include <string>

#include "core/libm.hpp"
#include "phys/sf_urban/bep_bem.hpp"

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

std::string verified_class2_difference(const BepTable& bt) {
  const int iu = 1;  // class 2
  auto num = [](double v) {
    char b[32];
    std::snprintf(b, sizeof b, "%g", v);
    return std::string(b);
  };
  if (bt.numdir[iu] != 2) return "street directions " + std::to_string(bt.numdir[iu]) + " (verified: 2)";
  const double dir[2] = {0.0, 90.0};
  for (int i = 0; i < 2; ++i) {
    if (double(bt.street_direction[iu][i]) != dir[i])
      return "street direction " + num(double(bt.street_direction[iu][i])) + " (verified: " + num(dir[i]) + ")";
    if (double(bt.street_width[iu][i]) != 25.0)
      return "street width " + num(double(bt.street_width[iu][i])) + " (verified: 25)";
    if (double(bt.building_width[iu][i]) != 17.0)
      return "building width " + num(double(bt.building_width[iu][i])) + " (verified: 17)";
  }
  if (bt.numhgt[iu] != 4) return "building height bins " + std::to_string(bt.numhgt[iu]) + " (verified: 4)";
  const double h[4] = {5.0, 10.0, 15.0, 20.0}, pc[4] = {0.0, 20.0, 60.0, 20.0};
  for (int i = 0; i < 4; ++i)
    if (double(bt.height_bin[iu][i]) != h[i] || double(bt.hpercent_bin[iu][i]) != pc[i])
      return "building height " + num(double(bt.height_bin[iu][i])) + " m at " +
             num(double(bt.hpercent_bin[iu][i])) + " % (verified: " + num(h[i]) + " m at " + num(pc[i]) + " %)";
  return "";
}

}  // namespace cppwrf::phys::bep

// ---- BEP+BEM (sf_urban_physics = 3, module_sf_bep_bem.F) ----
namespace cppwrf::phys::bepbem {
namespace {

// foncs (module_sf_bep_bem.F:5441-5453)
real foncs(real x, real aa, real bb, real cc, real alf, real delt, real gam) {
  constexpr real pi = C::pi;
  return (((aa * (libm::pow(x, alf))) / (libm::pow(pi, alf))) + ((bb * (libm::pow(x, delt))) / (libm::pow(pi, delt))) +
          ((cc * (libm::pow(x, gam))) / (libm::pow(pi, gam)))) *
         libm::sin(x);
}

// albwindow (5361-5436): the albedo of the windows (p_num = 2 panes, q_num = 4 standard glass)
real albwindow() {
  constexpr int p_num = 2, q_num = 4;
  constexpr real pi = C::pi, epsilon = real(1.e-07), n1 = real(1.), n2 = real(1.5);
  const real g0 = real(4.) * n1 * n2 / ((n1 + n2) * (n1 + n2));
  const real a = real(8.);
  const real b = real(0.25) / real(q_num);
  const real c = real(1.) - a - b;
  const real alfa = real(5.2) + (real(0.7) * real(q_num));
  const real delta = real(2.);
  const real gama = (real(5.26) + real(0.06) * real(p_num)) + (real(0.73) + real(0.04) * real(p_num)) * real(q_num);
  int intg = 1;
  for (;;) {
    real asup = real(0.), ainf = real(0.);
    for (int k = 1; k <= intg; ++k)
      asup = asup + (pi / real(intg)) * foncs((pi * real(k) / real(intg)), a, b, c, alfa, delta, gama);
    intg = intg + 1;
    for (int k = 1; k <= intg; ++k)
      ainf = ainf + (pi / real(intg)) * foncs((pi * real(k) / real(intg)), a, b, c, alfa, delta, gama);
    if (std::abs(asup - ainf) < epsilon) return real(1) - g0 + (g0 / real(2.)) * asup;
    if (intg > 100000000) throw std::runtime_error("BEP+BEM: albwindow does not converge");
  }
}

}  // namespace

std::vector<BemClass> bem_classes(const urban::UrbanTables& t, const bep::BepTable& bt, int nurbm) {
  if (!bt.has_bem)
    throw std::runtime_error("BEP+BEM: the URBPARM table lacks BEM's entries (COP, BLDAC_FRC, COOLED_FRC, PWIN, BETA, "
                             "SW_COND, TIME_ON, TIME_OFF, TARGTEMP, GAPTEMP, TARGHUM, GAPHUM, PERFLO, HSEQUIP, "
                             "HSEQUIP_SCALE_FACTOR, IRHO, PV_FRAC_ROOF, GR_FRAC_ROOF, GR_FLAG, GR_TYPE)");
  if (bt.gr_flag == 1)
    throw std::runtime_error("BEP+BEM: green roofs (GR_FLAG = 1 in URBPARM.TBL) are not supported");
  for (int iu = 0; iu < nurbm; ++iu)
    if (bt.pv_frac_roof[iu] != real(0.))  // WRF's BEM takes the panel radiation for every nonzero fraction
      throw std::runtime_error("BEP+BEM: roof photovoltaic panels (PV_FRAC_ROOF not 0 in URBPARM.TBL) are not supported");
  const std::vector<bep::BepClass> base = bep::bep_classes(t, bt, nurbm);
  const real albwin = albwindow();  // init_para: albwin_u(iu) for every class
  // param's layer sizes (dzgb, dzr, dzw, dzf)
  const real dzgb[kNgb] = {real(0.2),  real(0.12), real(0.08), real(0.05),  real(0.03),
                           real(0.02), real(0.02), real(0.01), real(0.005), real(0.0025)};
  const real dzr[kNwr] = {real(0.02), real(0.02), real(0.02), real(0.02),  real(0.02),
                          real(0.02), real(0.02), real(0.01), real(0.005), real(0.0025)};
  std::vector<BemClass> out(base.size());
  for (std::size_t iu = 0; iu < base.size(); ++iu) {
    BemClass& k = out[iu];
    k = BemClass{};
    k.c = base[iu];
    const bep::BepClass& c = k.c;
    if (c.nd != kNdm)
      throw std::runtime_error("BEP+BEM: urban class " + std::to_string(iu + 1) + " has " + std::to_string(c.nd) +
                               " street directions; BEP_BEM needs 2 (its BEM takes the building widths of both)");
    bem::BemParams& p = k.p;
    p.bw = c.bs[0];
    p.bl = c.bs[1];
    p.albwal = c.albw;
    p.albwin = albwin;
    p.albrof = c.albr;
    p.emrof = c.emr;
    p.emwal = c.emw;
    p.emwin = real(0.9);
    p.pwin = bt.pwin[iu];
    p.cop = bt.cop[iu];
    p.beta = bt.beta[iu];
    p.sw_cond = bt.sw_cond[iu];
    p.timeon = bt.time_on[iu];
    p.timeoff = bt.time_off[iu];
    p.targtemp = bt.targtemp[iu];
    p.gaptemp = bt.gaptemp[iu];
    p.targhum = bt.targhum[iu];
    p.gaphum = bt.gaphum[iu];
    p.perflo = bt.perflo[iu];
    p.hsesf = bt.hsesf[iu];
    for (int h = 0; h < 24; ++h) p.hsequip[h] = bt.hsequip[h];
    // param: csgb / alagb (ground below the building), csf / alaf (floors), csr / alar (roofs), csw / alaw (walls):
    // the heat capacities and the conductivities (capacity x diffusivity) at the layers and their faces
    for (int l = 0; l < bem::kNLayer; ++l) {
      p.dzgrd[l] = dzgb[l];
      p.dzrof[l] = dzr[l];
      p.dzwal[l] = dzr[l];
      p.dzflo[l] = real(0.02);
      p.csgrd[l] = c.csg;
      p.csflo[l] = c.csw;
      p.csrof[l] = c.csr;
      p.cswal[l] = c.csw;
    }
    for (int l = 0; l <= bem::kNLayer; ++l) {
      p.kgrd[l] = c.csg * c.alag;
      p.kflo[l] = c.csw * c.alaw;
      p.krof[l] = c.csr * c.alar;
      p.kwal[l] = c.csw * c.alaw;
    }
    k.gr_frac_roof = bt.gr_frac_roof[iu];
    k.pv_frac_roof = bt.pv_frac_roof[iu];
    k.bldac_frc = bt.bldac_frc[iu];
    k.cooled_frc = bt.cooled_frc[iu];
  }
  return out;
}

}  // namespace cppwrf::phys::bepbem
