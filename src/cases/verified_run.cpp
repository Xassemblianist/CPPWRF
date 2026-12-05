// SPDX-License-Identifier: GPL-3.0-or-later
#include "cases/verified_run.hpp"

#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>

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
    for (const NestDomainSpec& sp : parse_nest_specs(root)) {
      c.domains.push_back(io::domain_physics(sp.cfg));
      c.options.push_back(io::option_entries(t, sp.cfg));
      // a nest's feedback and smoother ([d0N] feedback / smooth_option, else [domains]'s; parse_nest_specs keeps no
      // [domains] key in a domain's configuration): the nest's own values
      if (sp.dom_id > 1) {
        c.options.back()["domains.feedback"] = std::to_string(sp.feedback);
        c.options.back()["domains.smooth_option"] = std::to_string(sp.smooth_option);
      }
    }
  } else {
    c.domains.push_back(io::domain_physics(root));
    c.options.push_back(io::option_entries(t, root));
    // one domain: no nest, so no feedback nor smoother
    c.options.back().erase("domains.feedback");
    c.options.back().erase("domains.smooth_option");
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
      io::enforce_combination(io::combination_verdict(io::verified_combos(), c.build, c.features, c.domains), allow,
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
