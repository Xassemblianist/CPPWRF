// SPDX-License-Identifier: GPL-3.0-or-later
#include "cases/verified_run.hpp"

#include <cstdio>
#include <cstdlib>
#include <iterator>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "cases/dfi.hpp"
#include "cases/nest_driver.hpp"
#include "core/backend.hpp"
#include "core/precision.hpp"
#include "core/strings.hpp"

namespace cppwrf::cases {

std::string combo_build() {
  const std::string b = backend_name();
  constexpr bool dp = std::is_same_v<real, double>;
  if (b == "cpu") return dp ? "cpu_dp" : "cpu_sp";
  if (b == "cuda") {
    if (dp) return "cuda_dp";
#if defined(CPPWRF_FP32_IDENTITY)
    return "cuda_sp_id";
#else
    return "cuda_fast";
#endif
  }
  return b + (dp ? "_dp" : "_sp");
}

RunCombination run_combination(const io::Config& root, bool decomposed, const std::string& build) {
  RunCombination c;
  c.build = build;
  c.features = io::run_features(root, decomposed, dfi_opt(root) != 0);
  const io::OptionTable& t = io::verified_options();
  if (has_nests(root)) {
    c.nest_layout = io::nest_layout(root);
    for (const NestDomainSpec& sp : parse_nest_specs(root)) {
      c.domains.push_back(io::domain_physics(sp.cfg));
      c.options.push_back(io::option_entries(t, sp.cfg));
      // a nest's feedback, smoother and boundary widths ([d0N] entries, else [domains]'s; parse_nest_specs keeps no
      // [domains] key in a domain's configuration): the nest's own values; the vortex following's track level (the
      // run's) and the moving nest's per-domain keys (cases/nest_move.cpp: [d0N] corral_dist, ..., domains.d0N_
      // over it), as tools/verified_options.py domain_configs has them
      if (sp.dom_id > 1) {
        io::OptionEntries& o = c.options.back();
        o["domains.feedback"] = std::to_string(sp.feedback);
        o["domains.smooth_option"] = std::to_string(sp.smooth_option);
        o["domains.spec_bdy_width"] = std::to_string(sp.spec_bdy_width);
        o["domains.blend_width"] = std::to_string(sp.blend_width);
        const auto& e = root.entries();
        if (const auto it = e.find("domains.track_level"); it != e.end()) o["domains.track_level"] = it->second;
        for (const char* name : {"corral_dist", "vortex_interval", "max_vortex_speed", "time_to_move"})
          for (const std::string& k : {sp.tag + "." + name, "domains." + sp.tag + "_" + name})
            if (const auto it = e.find(k); it != e.end()) o[std::string("domains.") + name] = it->second;
      }
      // the run-wide controllers of the acts rows (time.adaptive): the root configuration's, in every domain
      io::OptionEntries& o = c.options.back();
      for (const char* k : {"time.adaptive"}) {
        o.erase(k);
        if (const auto it = root.entries().find(k); it != root.entries().end()) o[k] = it->second;
      }
    }
  } else {
    c.domains.push_back(io::domain_physics(root));
    c.options.push_back(io::option_entries(t, root));
    // one domain: no nest, so none of the [domains] keys of the rule (feedback, smoother, widths, vortex following)
    for (auto it = c.options.back().begin(); it != c.options.back().end();)
      it = it->first.rfind("domains.", 0) == 0 ? c.options.back().erase(it) : std::next(it);
  }
  // the run's composition for the paired rows (tools/verified_options.py FEATURE_KEYS) and the run's boundaries
  for (io::OptionEntries& o : c.options) {
    if (c.features & io::kFeatRestart) o["feature.restart"] = "1";
    if (c.features & io::kFeatDecomposed) o["feature.decomposed"] = "1";
    for (const char* k : {"domain.bc_x", "domain.bc_y"}) {
      o.erase(k);
      if (const auto it = root.entries().find(k); it != root.entries().end()) o[k] = it->second;
    }
  }
  return c;
}

std::string option_rule_build(const std::string& build) {
  if (io::option_rule_applies(build)) return build;
  const char* as = std::getenv("CPPWRF_OPTION_RULE_AS");
  if (!as || !*as) return "";
  if (!io::option_rule_applies(as))
    throw io::ConfigError(std::string("CPPWRF_OPTION_RULE_AS=") + as + " is not an FP32 build (cpu_sp, cuda_sp_id, "
                          "cuda_fast)");
  return as;
}

std::vector<io::OptionMiss> run_option_misses(const RunCombination& c, const std::string& build) {
  if (build.empty()) return {};
  return io::option_misses(io::verified_options(), build, c.options);
}

namespace {

bool allow_unverified(const io::Config& root) {
  const auto& e = root.entries();
  const auto it = e.find("cppwrf.allow_unverified");
  const std::string a = it == e.end() ? std::string() : to_lower(trim(it->second));
  return a == "true" || a == "1" || a == "yes";
}

struct Armed {
  RunCombination c;
  bool allow = false;
  bool done = false;
  std::optional<std::string> error;  // the gate's refusal, thrown again by every later call
};
std::mutex g_armed_m;
std::optional<Armed> g_armed;  // under g_armed_m

// both gates of a run: the combination's entry and the options' entries
std::string enforce_run(const RunCombination& c, bool allow, const std::string& context) {
  const std::string combo =
      io::enforce_combination(io::combination_verdict(io::verified_combos(), c.build, c.features, c.domains,
                                                      c.nest_layout), allow,
                              c.build, c.features, c.domains, context);
  const std::string ob = option_rule_build(c.build);
  if (!ob.empty() && ob != c.build) {
    static std::once_flag once;
    std::call_once(once, [&] {
      std::fprintf(stderr, "cppwrf: warning: CPPWRF_OPTION_RULE_AS=%s: this %s build applies the %s build's rule of "
                   "data/verified_options.txt (a test hook)\n", ob.c_str(), c.build.c_str(), ob.c_str());
    });
  }
  return io::join_attributes(combo, io::enforce_options(run_option_misses(c, ob), allow, ob, c.domains.size() > 1,
                                                        context));
}

}  // namespace

std::string check_run_combination(const io::Config& root, bool decomposed, const std::string& context) {
  return enforce_run(run_combination(root, decomposed), allow_unverified(root), context);
}

void arm_run_combination(const io::Config& root, bool decomposed) {
  Armed a;
  a.c = run_combination(root, decomposed);
  a.allow = allow_unverified(root);
  std::lock_guard<std::mutex> lk(g_armed_m);
  g_armed = std::move(a);
}

namespace {
thread_local std::vector<std::pair<std::string, std::string>> t_input_options;
}  // namespace

void note_input_option(const std::string& key, const std::string& value) { t_input_options.emplace_back(key, value); }

void discard_input_options() { t_input_options.clear(); }

std::string enforce_input_options(const io::Config& cfg) {
  std::vector<std::pair<std::string, std::string>> noted;
  noted.swap(t_input_options);
  const std::string build = option_rule_build(combo_build());
  if (noted.empty() || build.empty()) return "";
  // the run's cppwrf.allow_unverified: the root configuration's (armed by main; a nest's d0N.config does not set it),
  // else (the ensemble's members, unit drivers) this configuration's
  bool allow = allow_unverified(cfg);
  {
    std::lock_guard<std::mutex> lk(g_armed_m);
    if (g_armed) allow = g_armed->allow;
  }
  const io::OptionTable& t = io::verified_options();
  io::OptionEntries e = io::option_entries(t, cfg);
  for (const auto& [k, v] : noted) e[k] = v;
  std::vector<io::OptionMiss> misses;
  for (io::OptionMiss& m : io::option_misses(t, build, {e}))
    for (const auto& n : noted)
      if (m.key == n.first) {
        misses.push_back(std::move(m));
        break;
      }
  return io::enforce_options(misses, allow, build, false,
                             "values read from the input files (wrfinput: hybrid_opt, hypsometric_opt; "
                             "namelist.input: convtrans_avglen_m): ");
}

void enforce_armed_combination() {
  std::lock_guard<std::mutex> lk(g_armed_m);
  if (!g_armed || g_armed->done) return;
  if (g_armed->error) throw io::ConfigError(*g_armed->error);
  const RunCombination& c = g_armed->c;
  try {
    io::set_combination_attribute(enforce_run(c, g_armed->allow, ""));
  } catch (const io::ConfigError& e) {
    g_armed->error = e.what();
    throw;
  }
  g_armed->done = true;
}

}  // namespace cppwrf::cases
