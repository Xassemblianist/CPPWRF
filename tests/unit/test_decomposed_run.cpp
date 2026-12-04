// SPDX-License-Identifier: GPL-3.0-or-later
// cases::decomposed_run (src/cases/model.cpp), the layout check of the options proven on one patch only
// (phys.lightning_option): a worker of a decomposed run counts as decomposed even when the configuration names no
// layout. An MPI run started as `mpirun -np 4 cppwrf cfg.ini` needs neither run.ranks nor CPPWRF_RANKS
// (tiles_mpi.cpp mpi_run takes the most square layout); its ranks are workers as the tiles' threads are, which this
// test runs (2 x 1 tiles, a configuration without run.tiles / run.ranks).
#include <atomic>
#include <cstdio>
#include <cstdlib>

#include "cases/model.hpp"
#include "core/tiles.hpp"

using namespace cppwrf;

int main() {
  unsetenv("CPPWRF_TILES");
  unsetenv("CPPWRF_RANKS");
  int fails = 0;
  const io::Config plain = io::Config::from_string("[run]\ncase = real\n");
  const io::Config ranks = io::Config::from_string("[run]\ncase = real\nranks = 2x1\n");
  const io::Config tiles = io::Config::from_string("[run]\ncase = real\ntiles = 2x1\n");
  if (cases::decomposed_run(plain)) {
    std::printf("FAIL: one process without a layout counts as decomposed\n");
    ++fails;
  }
  if (!cases::decomposed_run(ranks) || !cases::decomposed_run(tiles)) {
    std::printf("FAIL: run.ranks / run.tiles not seen\n");
    ++fails;
  }
  tile::Options o;
  o.px = 2;
  o.py = 1;
  std::atomic<int> seen{0};
  tile::run(o, [&](int) {
    if (cases::decomposed_run(plain)) ++seen;
    return 0;
  });
  if (seen != 2) {
    std::printf("FAIL: %d of 2 workers of a decomposed run without run.tiles / run.ranks seen as decomposed\n",
                seen.load());
    ++fails;
  }
  std::printf("%s\n", fails ? "test_decomposed_run FAILED" : "test_decomposed_run OK");
  return fails ? 1 : 0;
}
