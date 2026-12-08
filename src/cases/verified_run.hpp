// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The verified-combination gate of a run (io/verified_combos.hpp): this build's key, each domain's physics selectors
// (a nested run: each domain's configuration, cases::parse_nest_specs) and the run's composition features; and the
// gate of the FP32 builds' option values (io/verified_options.hpp): each domain's other options.
#include <string>
#include <vector>

#include "io/config.hpp"
#include "io/verified_combos.hpp"
#include "io/verified_options.hpp"

namespace cppwrf::cases {

// this binary's row key in data/verified_combos.txt: cpu_dp, cuda_dp, cpu_sp, cuda_sp_id (CPPWRF_FP32_IDENTITY),
// cuda_fast; a HIP build hip_dp / hip_sp (no row: no suite case has run on an AMD GPU)
std::string combo_build();

struct RunCombination {
  std::string build;
  unsigned features = 0;
  std::vector<io::DomainPhysics> domains;  // d01 first
  std::vector<io::OptionEntries> options;  // each domain's options of io/verified_options.hpp (d01 first)
  std::string nest_layout;                 // io::nest_layout of a nested run ("" without nests)
};
// the run of the root configuration: decomposed = more than one patch (run.tiles, CPPWRF_TILES, MPI ranks)
RunCombination run_combination(const io::Config& root, bool decomposed, const std::string& build = combo_build());

// The build whose rows of data/verified_options.txt the run's options are checked against: `build` when it is an FP32
// build (io::option_rule_applies); for another build "" (not checked), or $CPPWRF_OPTION_RULE_AS when that names an
// FP32 build (a test hook: the FP64 build then applies the rule of that build; it only adds refusals)
std::string option_rule_build(const std::string& build = combo_build());
// the option values of the run that `build` has no case for (io::option_misses; empty for a build without the rule)
std::vector<io::OptionMiss> run_option_misses(const RunCombination& c, const std::string& build);

// io::enforce_combination, then io::enforce_options, on the run with cfg's cppwrf.allow_unverified (marks no key
// accessed): the run's CPPWRF_UNVERIFIED_OPTIONS entries ("" verified), which the caller records
// (io::set_thread_combination_attribute)
std::string check_run_combination(const io::Config& root, bool decomposed, const std::string& context = "");
// The deferred gate of a run (main): arm_run_combination determines the run's combination at start-up (a nested
// run's domain refusals, cases::parse_nest_specs, come first); the first Model::build to finish enforces it
// (enforce_armed_combination), so that each scheme's own refusals of a configuration come before it. Every later
// call (the other domains, tiles, DFI's models) returns, or throws the same error again. Without arm_run_combination
// (unit drivers, the ensemble, which checks each member at once) enforce_armed_combination does nothing.
void arm_run_combination(const io::Config& root, bool decomposed);
void enforce_armed_combination();

// Option values the model takes from its input files when the configuration has no key (dyn.hybrid_opt and
// dyn.hypsometric_opt from wrfinput, phys.convtrans_avglen_m from namelist.input): Model::build notes them while it
// reads the inputs (note_input_option, this thread's list) and checks them after the run's gate as if the
// configuration set them (enforce_input_options: the FP32 builds' rule of data/verified_options.txt; throws without
// cppwrf.allow_unverified, else returns the CPPWRF_UNVERIFIED_OPTIONS entries; "" when verified or an FP64 build).
// discard_input_options empties the list (the start of Model::build).
void note_input_option(const std::string& key, const std::string& value);
std::string enforce_input_options(const io::Config& cfg);
void discard_input_options();

}  // namespace cppwrf::cases
