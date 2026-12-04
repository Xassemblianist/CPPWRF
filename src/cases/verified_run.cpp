// SPDX-License-Identifier: GPL-3.0-or-later
#include "cases/verified_run.hpp"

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
  if (has_nests(root)) {
    for (const NestDomainSpec& sp : parse_nest_specs(root)) c.domains.push_back(io::domain_physics(sp.cfg));
  } else {
    c.domains.push_back(io::domain_physics(root));
  }
  return c;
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

}  // namespace

std::string check_run_combination(const io::Config& root, bool decomposed, const std::string& context) {
  const RunCombination c = run_combination(root, decomposed);
  return io::enforce_combination(io::combination_verdict(io::verified_combos(), c.build, c.features, c.domains),
                          allow_unverified(root), c.build, c.features, c.domains, context);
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
    io::set_combination_attribute(
        io::enforce_combination(io::combination_verdict(io::verified_combos(), c.build, c.features, c.domains),
                                g_armed->allow, c.build, c.features, c.domains));
  } catch (const io::ConfigError& e) {
    g_armed->error = e.what();
    throw;
  }
  g_armed->done = true;
}

}  // namespace cppwrf::cases
