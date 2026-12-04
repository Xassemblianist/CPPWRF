// SPDX-License-Identifier: GPL-3.0-or-later
// The C++ side of the Grell-Freitas-Li column test: cu_grell_freitas_li per column (cu_gfl::Tier, as
// src/phys/driver/cumulus_driver.cpp's KGrellFreitas calls it) on the inputs of a CPPWRF_GFL_DUMP file (or of
// generate_inputs.py), in the build's real (driver_gfl_cpu: double; driver_gfl_cpu_sp: float, against WRF real*4: the
// inputs rounded to real as harness.f90 does), with the model constants xlv = 2.5e6, cp = 1004.5, g = 9.81,
// r_v = 461.6. Writes the file again with the outputs (RTHCUTEN ... RVCUTEN, RAINCV, PRATEC, HTOP, HBOT) filled in, for
// harness.f90 to compare with WRF's.
//   driver_gfl_cpu IN OUT [ishallow=1] [ichoice=0] [dt=60] [dx=15000]
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <vector>

#include "core/backend.hpp"
#include "core/column_work.hpp"
#include "phys/cu_gfl/gfl.hpp"

using namespace cppwrf;
using namespace cppwrf::phys;

namespace {
int nx, ny, nz;
// a (j, k, i) or (j, i) block of n values
std::vector<real> rd(std::FILE* f, std::size_t n) {
  std::vector<double> b(n);
  if (std::fread(b.data(), 8, n, f) != n) { std::fprintf(stderr, "short input\n"); std::exit(1); }
  return std::vector<real>(b.begin(), b.end());
}
void wr(std::FILE* f, const std::vector<real>& v) {
  std::vector<double> b(v.begin(), v.end());
  std::fwrite(b.data(), 8, b.size(), f);
}

template <int L>
void run_tier(const std::vector<std::vector<real>>& in3, const std::vector<std::vector<real>>& in2, int ishallow,
              int ichoice, real dt, real dx, std::vector<std::vector<real>>& out3, std::vector<std::vector<real>>& out2) {
  using T = cu_gfl::Tier<L, real>;
  constexpr int KM = T::KM;
  const std::size_t s3 = std::size_t(nz) * nx, s3w = std::size_t(nz + 1) * nx;
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i) {
      ColumnWork work{};
      CPPWRF_COLUMN_SLOTS(work, i, j)
      auto c = std::make_unique<typename T::Column>();
      auto o = std::make_unique<typename T::Out>();
      c->nz = nz; c->dt = dt; c->dx = dx;
      const std::size_t n2 = std::size_t(j) * nx + i;
      c->ht = in2[0][n2]; c->hfx = in2[1][n2]; c->qfx = in2[2][n2]; c->xland = in2[3][n2];
      c->kpbl = int(in2[4][n2]);
      c->xlv = real(2.5e6); c->cp = real(1004.5); c->g = real(9.81); c->r_v = real(461.6);
      real* lv[] = {c->u, c->v, c->t, c->q, c->p, c->pi, c->rho, c->dz8w};
      real* lf[] = {c->rthften, c->rthraten, c->rthblten, c->rqvften, c->rqvblten};
      for (int k = 0; k < KM; ++k) {
        for (real* a : lv) a[k] = 0;
        for (real* a : lf) a[k] = 0;
        c->w[k] = 0; c->p8w[k] = 0;
      }
      for (int k = 0; k < nz; ++k) {
        const std::size_t n = j * s3 + std::size_t(k) * nx + i;
        for (int m = 0; m < 8; ++m) lv[m][k] = in3[m][n];
        for (int m = 0; m < 5; ++m) lf[m][k] = in3[10 + m][n];
      }
      for (int k = 0; k <= nz; ++k) {
        const std::size_t n = j * s3w + std::size_t(k) * nx + i;
        c->w[k] = in3[8][n];
        c->p8w[k] = in3[9][n];
      }
      T::run(*c, ishallow, ichoice, *o, cppwrf_cw_);
      const real* ov[] = {o->rthcuten, o->rqvcuten, o->rqccuten, o->rqicuten, o->rucuten, o->rvcuten};
      for (int k = 0; k < nz; ++k)
        for (int m = 0; m < 6; ++m) out3[m][j * s3 + std::size_t(k) * nx + i] = ov[m][k];
      out2[0][n2] = o->raincv; out2[1][n2] = o->pratec; out2[2][n2] = o->htop; out2[3][n2] = o->hbot;
    }
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) { std::fprintf(stderr, "usage: driver_gfl_cpu IN OUT [ishallow] [ichoice] [dt] [dx]\n"); return 2; }
  const int ishallow = argc > 3 ? std::atoi(argv[3]) : 1, ichoice = argc > 4 ? std::atoi(argv[4]) : 0;
  const real dt = real(argc > 5 ? std::atof(argv[5]) : 60.), dx = real(argc > 6 ? std::atof(argv[6]) : 15000.);
  std::FILE* f = std::fopen(argv[1], "rb");
  if (!f) return 1;
  int32_t hdr[3];
  if (std::fread(hdr, 4, 3, f) != 3) return 1;
  nx = hdr[0]; ny = hdr[1]; nz = hdr[2];
  if (nz > cu_gfl::kMaxLevels) { std::fprintf(stderr, "nz > %d\n", cu_gfl::kMaxLevels); return 2; }
  const std::size_t n3 = std::size_t(ny) * nz * nx, n3w = std::size_t(ny) * (nz + 1) * nx, n2 = std::size_t(ny) * nx;
  // u v t q p pi rho dz8w, w p8w, rthften rthraten rthblten rqvften rqvblten; ht hfx qfx xland kpbl
  std::vector<std::vector<real>> in3, in2;
  for (int m = 0; m < 15; ++m) in3.push_back(rd(f, m == 8 || m == 9 ? n3w : n3));
  for (int m = 0; m < 5; ++m) in2.push_back(rd(f, n2));
  std::fclose(f);
  std::vector<std::vector<real>> out3(6, std::vector<real>(n3, real(0))), out2(4, std::vector<real>(n2, real(0)));
  if (nz <= 48) run_tier<48>(in3, in2, ishallow, ichoice, dt, dx, out3, out2);
  else run_tier<cu_gfl::kMaxLevels>(in3, in2, ishallow, ichoice, dt, dx, out3, out2);
  std::FILE* o = std::fopen(argv[2], "wb");
  if (!o) return 1;
  std::fwrite(hdr, 4, 3, o);
  for (auto& v : in3) wr(o, v);
  for (auto& v : in2) wr(o, v);
  for (auto& v : out3) wr(o, v);
  for (auto& v : out2) wr(o, v);
  std::fclose(o);
  return 0;
}
