// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The verified-combination gate of a run (io/verified_combos.hpp): this build's key, each domain's physics selectors
// (a nested run: each domain's configuration, cases::parse_nest_specs) and the run's composition features.
#include <string>
#include <vector>

#include "io/config.hpp"
#include "io/verified_combos.hpp"

namespace cppwrf::cases {

// this binary's row key in data/verified_combos.txt: cpu_dp, cuda_dp, cpu_sp, cuda_sp_id (CPPWRF_FP32_IDENTITY),
// cuda_fast; a HIP build hip_dp / hip_sp (no row: no suite case has run on an AMD GPU)
std::string combo_build();

struct RunCombination {
  std::string build;
  unsigned features = 0;
  std::vector<io::DomainPhysics> domains;  // d01 first
};
// the run of the root configuration: decomposed = more than one patch (run.tiles, CPPWRF_TILES, MPI ranks)
RunCombination run_combination(const io::Config& root, bool decomposed, const std::string& build = combo_build());

// io::enforce_combination on the run with cfg's cppwrf.allow_unverified (marks no key accessed): the run's
// CPPWRF_UNVERIFIED_OPTIONS entry ("" verified), which the caller records (io::set_thread_combination_attribute)
std::string check_run_combination(const io::Config& root, bool decomposed, const std::string& context = "");
// The deferred gate of a run (main): arm_run_combination determines the run's combination at start-up (a nested
// run's domain refusals, cases::parse_nest_specs, come first); the first Model::build to finish enforces it
// (enforce_armed_combination), so that each scheme's own refusals of a configuration come before it. Every later
// call (the other domains, tiles, DFI's models) returns, or throws the same error again. Without arm_run_combination
// (unit drivers, the ensemble, which checks each member at once) enforce_armed_combination does nothing.
void arm_run_combination(const io::Config& root, bool decomposed);
void enforce_armed_combination();

}  // namespace cppwrf::cases
