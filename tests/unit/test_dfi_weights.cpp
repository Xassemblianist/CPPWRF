// SPDX-License-Identifier: GPL-3.0-or-later
// The digital filter's weights (src/cases/dfi.cpp dfi_weights: share/dfi.F optfil_driver, dfcoef and the windows of
// dfi_nfilter 0-7) bit for bit against WRF 4.8.0's Fortran: the hcoeff arrays of five windows (seconds, time step,
// dfi_cutoff_seconds; a negative time step is the backward integration's) per filter, compiled by gfortran 14.2 with
// WRF's flags (-O2 -ftree-vectorize -funroll-loops; -fdefault-real-8 for the FP64 table) on glibc 2.41. Each row: the
// filter, the window, the number of weights, the FNV-1a hash of their bits (little-endian, in order), the first weight.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "cases/dfi.hpp"
#include "core/precision.hpp"

using namespace cppwrf;

namespace {
struct Row {
  int nfilter, window;
  int n;
  unsigned long long hash, first;
};
#if defined(CPPWRF_DOUBLE)
const Row kRows[] = {
    {0, 1, 21, 0xc4e3ad14ccad57f0ULL, 0x3fa58e72a230e247ULL},
    {0, 2, 22, 0xb5789c6534284ecdULL, 0x3fa58e72a230e247ULL},
    {0, 3, 31, 0x934c0405a87fdb91ULL, 0xbc5ab6b6aa69f6dcULL},
    {0, 4, 21, 0x298f5c8259cd61d3ULL, 0x3fa7acd920f02ee1ULL},
    {0, 5, 31, 0xf04e22da052dbbefULL, 0x3f9c1de81f8c6680ULL},
    {1, 1, 21, 0xbada5a8fc38169afULL, 0x3f7ac8567de1a561ULL},
    {1, 2, 22, 0x0a7c3e6dab4b00f5ULL, 0x3f7ac8567de1a561ULL},
    {1, 3, 31, 0xec8c3f92cac2ada6ULL, 0xbc21eb749238591fULL},
    {1, 4, 21, 0xf0f0efb14bb80701ULL, 0x3f7e11a0305a5436ULL},
    {1, 5, 31, 0x825019202d02897eULL, 0x3f679a949b359a91ULL},
    {2, 1, 21, 0xe23e5b03b2cbaaecULL, 0x3f79ac4ca1b0f23fULL},
    {2, 2, 22, 0xea51dc13f54688cdULL, 0x3f79ac4ca1b0f23fULL},
    {2, 3, 31, 0x6d27677be1e61004ULL, 0xbc27dc5217938549ULL},
    {2, 4, 21, 0xa93982844ac4be32ULL, 0x3f7cfaf07dc46a58ULL},
    {2, 5, 31, 0x179fb4c38d69f774ULL, 0x3f70645845a7dcfdULL},
    {3, 1, 21, 0x177fc60af87fc8a0ULL, 0xbc39ac90e9cc1c16ULL},
    {3, 2, 22, 0xaacfed3e589b0e71ULL, 0xbc39ac90e9cc1c16ULL},
    {3, 3, 31, 0x10b7e4a371dc575aULL, 0x38e5f7f7cbe65edfULL},
    {3, 4, 21, 0x7f41838448ed8c95ULL, 0xbc3d3cf0378fd398ULL},
    {3, 5, 31, 0x5ebc77c899e0a5bcULL, 0xbc304f5f214c3678ULL},
    {4, 1, 21, 0xc2d69bc06c01228cULL, 0x3fa2658b466b733cULL},
    {4, 2, 22, 0x5509b00921fa286dULL, 0x3fa2658b466b733cULL},
    {4, 3, 31, 0x8635c119bcf4be7eULL, 0xbc55eb3369ae7718ULL},
    {4, 4, 21, 0x5cf329823589a1a0ULL, 0x3fa4461a74bf95fbULL},
    {4, 5, 31, 0xdea1a126e7c87eccULL, 0x3f97ea1679fcc9b1ULL},
    {5, 1, 21, 0x27bbe70f79798135ULL, 0x3f7c20689f60bca1ULL},
    {5, 2, 22, 0xf49c701bf7acaab5ULL, 0x3f7c20689f60bca1ULL},
    {5, 3, 31, 0xd7ba323370fdef57ULL, 0xbc2c1d1ec62721d2ULL},
    {5, 4, 21, 0x41c69b2b07de96a1ULL, 0x3f7f860253881a35ULL},
    {5, 5, 31, 0x4ac9721e0b687190ULL, 0x3f71f5c840599958ULL},
    {6, 1, 21, 0x3845b03db026e22fULL, 0x3f6ff812974051a6ULL},
    {6, 2, 22, 0xc07dc3ba3160fc95ULL, 0x3f6ff812974051a6ULL},
    {6, 3, 31, 0xe363fb6f77aac45dULL, 0xbc20b20466ed5257ULL},
    {6, 4, 21, 0x1a2ce314d15cdba5ULL, 0x3f720e6a83c51b83ULL},
    {6, 5, 31, 0xd9e8b41e1c0d5b5eULL, 0x3f670d729c1d4c5cULL},
    {7, 1, 21, 0x5fa7b722217dde37ULL, 0x3fd48b772b427e0bULL},
    {7, 2, 22, 0xa1cb2abb1a285915ULL, 0x3fd48b772b427e0bULL},
    {7, 3, 31, 0x51b6ef0a02751a83ULL, 0x3fa9e44a848c243dULL},
    {7, 4, 21, 0xc727299fb5632fc0ULL, 0x3fdc41abdf6faf12ULL},
    {7, 5, 31, 0x3d9123daeef96586ULL, 0x3fd26a05efc074a2ULL}
};
#else
const Row kRows[] = {
    {0, 1, 21, 0xb4b7b081b8d31352ULL, 0x3d2c7395ULL},
    {0, 2, 22, 0xd42c931a086e5981ULL, 0x3d2c7395ULL},
    {0, 3, 31, 0x7bb97bce083f1189ULL, 0xb0d866beULL},
    {0, 4, 21, 0x5454589be13b38f7ULL, 0x3d3d66caULL},
    {0, 5, 31, 0xf9f2e17fe459e455ULL, 0x3ce0ef3fULL},
    {1, 1, 21, 0xfe272a4fe6a4d883ULL, 0x3bd642acULL},
    {1, 2, 22, 0xcd4f4ba804082201ULL, 0x3bd642acULL},
    {1, 3, 31, 0xaf2a0fb25c55095aULL, 0xaf1129daULL},
    {1, 4, 21, 0x2a6833a4206a0f4aULL, 0x3bf08cf9ULL},
    {1, 5, 31, 0x6041dbc090146914ULL, 0x3b3cd4a1ULL},
    {2, 1, 21, 0x3e4ab7fe8cc2c580ULL, 0x3bcd626cULL},
    {2, 2, 22, 0xfa6da85120ae2dd9ULL, 0x3bcd626cULL},
    {2, 3, 31, 0xb20e91a1cabcd970ULL, 0xaf414a09ULL},
    {2, 4, 21, 0xd9d0fa29fd4c2fdaULL, 0x3be7d78eULL},
    {2, 5, 31, 0x84d3f723cd0f0d26ULL, 0x3b8322c6ULL},
    {3, 1, 21, 0x9d03deaf9413f902ULL, 0xb0cd6489ULL},
    {3, 2, 22, 0x93710212ff73e2e5ULL, 0xb0cd6489ULL},
    {3, 3, 31, 0x3e13435c66e7ff3cULL, 0x2431f664ULL},
    {3, 4, 21, 0xb7b2588ea729ac46ULL, 0xb0e9e782ULL},
    {3, 5, 31, 0x0248bc152efcad6bULL, 0xb0827afaULL},
    {4, 1, 21, 0x653616dabd13774eULL, 0x3d132c5aULL},
    {4, 2, 22, 0xe5c8317aeac7c985ULL, 0x3d132c5aULL},
    {4, 3, 31, 0x0ab862551a42052bULL, 0xb0b18ef7ULL},
    {4, 4, 21, 0x8acc6e71c9808874ULL, 0x3d2230d3ULL},
    {4, 5, 31, 0x42f59e67458bdcefULL, 0x3cbf50b3ULL},
    {5, 1, 21, 0x357e5476a048e07bULL, 0x3be10342ULL},
    {5, 2, 22, 0x7cfcbb2931ca5cd1ULL, 0x3be10342ULL},
    {5, 3, 31, 0x0600826e54bb2871ULL, 0xaf63be1dULL},
    {5, 4, 21, 0x9677c193754e3095ULL, 0x3bfc3013ULL},
    {5, 5, 31, 0x74a2d7f39e202994ULL, 0x3b8fae41ULL},
    {6, 1, 21, 0xa842aef7b8ae47ddULL, 0x3b7fc23bULL},
    {6, 2, 22, 0x5d2639f8a3b06c29ULL, 0x3b7fc23bULL},
    {6, 3, 31, 0x09d9645cd3e52251ULL, 0xaf07406fULL},
    {6, 4, 21, 0xb52cf1204f3ac037ULL, 0x3b907443ULL},
    {6, 5, 31, 0x3a3aa9f481878e89ULL, 0x3b386dc9ULL},
    {7, 1, 21, 0xd86d26e1655ce7c1ULL, 0x3ea45bbfULL},
    {7, 2, 22, 0x046ae15378d09205ULL, 0x3ea45bbfULL},
    {7, 3, 31, 0x12e821f8a0366a81ULL, 0x3d4f21bdULL},
    {7, 4, 21, 0x12dde76cba8864fbULL, 0x3ee20eb2ULL},
    {7, 5, 31, 0xe32f7cffdead9377ULL, 0x3e9350f7ULL}
};
#endif
const long kWin[5] = {1200, 1260, 1800, 600, 2700};
const real kDt[5] = {real(60.), real(-60.), real(-60.), real(30.), real(90.)};
const int kCut[5] = {3600, 3600, 1800, 3600, 7200};
}  // namespace

int main() {
  int fails = 0;
  for (const Row& r : kRows) {
    const int c = r.window - 1;
    const std::vector<real> h = cases::dfi_weights(kDt[c] < 0 ? -kWin[c] : kWin[c], kDt[c], r.nfilter, kCut[c]);
    unsigned long long hash = 0xcbf29ce484222325ULL, first = 0;
    for (std::size_t k = 0; k < h.size(); ++k) {
      unsigned char b[sizeof(real)];
      std::memcpy(b, &h[k], sizeof(real));
      for (unsigned char x : b) hash = (hash ^ x) * 0x100000001b3ULL;
      if (k == 0) std::memcpy(&first, &h[k], sizeof(real));
    }
    const bool ok = int(h.size()) == r.n && hash == r.hash && first == r.first;
    if (!ok) {
      ++fails;
      std::printf("FAIL nfilter %d window %d: %zu weights (want %d), first %llx (want %llx)\n", r.nfilter, r.window,
                  h.size(), r.n, first, r.first);
      for (std::size_t k = 0; k < h.size(); ++k) std::printf("  %2zu %.17g\n", k + 1, double(h[k]));
    }
  }
  std::printf("%s\n", fails ? "test_dfi_weights FAILED" : "test_dfi_weights passed");
  return fails ? 1 : 0;
}
