// SPDX-License-Identifier: GPL-3.0-or-later
// The C++ side of the RRTM longwave column test: rrtm_lw_column per column, as src/phys/driver/radiation.cpp calls it,
// on the inputs of generate_inputs.py, in the build's real (driver_rrtm_cpu: double, against WRF -r8 with
// RRTM_DATA_DBL; driver_rrtm_cpu_sp: float, against WRF real*4 with RRTM_DATA: the inputs rounded to real as
// harness.f90 does), with R = 287, G = 9.81. The trace gases: ghg_input = 0, RRTMLWRAD's REAL expressions;
// ghg_input = 1, read_CAMgases on CAMTR (CamGases). Writes the file again with the outputs (RTHRATEN, RTHRATENC, GLW,
// OLR) filled in, for harness.f90 to compare with WRF's.
//   driver_rrtm_cpu IN OUT RRTM_DATA [CAMTR]
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "core/libm.hpp"
#include "core/precision.hpp"
#include "phys/ra_rrtm_lw/rrtm_lw.hpp"
#include "phys/ra_rrtm_lw/rrtm_lw_tables.hpp"
#include "phys/ra_rrtmg_common/cam_gases.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;

namespace {
std::vector<real> rd(std::FILE* f, std::size_t n) {
  std::vector<double> b(n);
  if (std::fread(b.data(), 8, n, f) != n) {
    std::fprintf(stderr, "short input\n");
    std::exit(1);
  }
  return std::vector<real>(b.begin(), b.end());
}
void wr(std::FILE* f, const std::vector<real>& v) {
  std::vector<double> b(v.begin(), v.end());
  std::fwrite(b.data(), 8, b.size(), f);
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: %s IN OUT RRTM_DATA [CAMTR]\n", argv[0]);
    return 2;
  }
  std::FILE* f = std::fopen(argv[1], "rb");
  if (!f) return 1;
  std::int32_t h[8];
  double hd[2];
  if (std::fread(h, 4, 8, f) != 8 || std::fread(hd, 8, 2, f) != 2) return 1;
  const int n = h[0], nz = h[1], yr = h[2], icloud = h[3], ghg = h[7];
  const bool warm_rain = h[4] != 0, has_qi = h[5] != 0, has_qs = h[6] != 0;
  const real p_top = real(hd[0]), julian = real(hd[1]);
  const std::size_t s3 = std::size_t(nz) * n, s3w = std::size_t(nz + 1) * n, s2 = std::size_t(n);
  std::vector<std::vector<real>> in3w, in3, in2;
  for (int m = 0; m < 2; ++m) in3w.push_back(rd(f, s3w));
  for (int m = 0; m < 10; ++m) in3.push_back(rd(f, s3));
  for (int m = 0; m < 2; ++m) in2.push_back(rd(f, s2));
  std::fclose(f);

  auto tables = std::make_unique<RrtmLwTablesT<real>>();
  std::string err;
  if (!load_rrtm_lw_tables(argv[3], *tables, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 1;
  }
  const int nlayers = rrtm_lw_nlayers(nz, p_top);
  double co2, n2o, ch4;
  if (ghg == 1) {
    if (argc < 5) {
      std::fprintf(stderr, "ghg_input = 1 needs CAMTR\n");
      return 2;
    }
    CamGases gases;
    gases.load(argv[4]);
    double c11, c12;
    gases.interpolate(yr, julian, co2, n2o, ch4, c11, c12);
  } else {  // RRTMLWRAD: co2vmr = (280. + 90.*exp(0.02*(yr-2000)))*1.e-6, n2ovmr = 319.e-9, ch4vmr = 1774.e-9
    co2 = (real(280.) + real(90.) * libm::exp(real(0.02) * real(yr - 2000))) * real(1.e-6);
    n2o = real(319.e-9);
    ch4 = real(1774.e-9);
  }
  RrtmLwWorkspaceT<real> ws(nz, nlayers);
  std::vector<real> rth(s3), rthc(s3), glw(s2), olr(s2);
  std::vector<std::vector<real>> c3w(2, std::vector<real>(nz + 1)), c3(10, std::vector<real>(nz));
  std::vector<real> r(nz), rc(nz);
  std::string msg;
  for (int i = 0; i < n; ++i) {
    for (int m = 0; m < 2; ++m)
      for (int k = 0; k <= nz; ++k) c3w[m][k] = in3w[m][std::size_t(k) * n + i];
    for (int m = 0; m < 10; ++m)
      for (int k = 0; k < nz; ++k) c3[m][k] = in3[m][std::size_t(k) * n + i];
    // radiation.cpp: qc, qr always (F_QC, F_QR), qi when F_QI, qs when F_QS
    const RrtmLwColumnT<real> c{c3w[0].data(), c3w[1].data(), c3[0].data(), c3[1].data(), c3[2].data(),
                                c3[3].data(),  c3[4].data(),  c3[5].data(), c3[6].data(),
                                has_qi ? c3[7].data() : nullptr, has_qs ? c3[8].data() : nullptr, c3[9].data(),
                                has_qi, in2[0][i], in2[1][i], co2, n2o, ch4, real(287.), real(9.81), icloud,
                                warm_rain};
    rrtm_lw_column(*tables, c, ws, glw[i], olr[i], r.data(), rc.data(), msg);
    if (!msg.empty()) std::printf("%s\n", msg.c_str());
    for (int k = 0; k < nz; ++k) {
      rth[std::size_t(k) * n + i] = r[k];
      rthc[std::size_t(k) * n + i] = rc[k];
    }
  }
  std::FILE* o = std::fopen(argv[2], "wb");
  if (!o) return 1;
  std::fwrite(h, 4, 8, o);
  std::fwrite(hd, 8, 2, o);
  for (auto& v : in3w) wr(o, v);
  for (auto& v : in3) wr(o, v);
  for (auto& v : in2) wr(o, v);
  wr(o, rth);
  wr(o, rthc);
  wr(o, glw);
  wr(o, olr);
  std::fclose(o);
  std::printf("driver_rrtm: %d columns, %d levels, %d RRTM layers\n", n, nz, nlayers);
  return 0;
}
