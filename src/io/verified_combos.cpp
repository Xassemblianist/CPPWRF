// SPDX-License-Identifier: GPL-3.0-or-later
#include "io/verified_combos.hpp"

#include <algorithm>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <set>
#include <sstream>

#include "core/strings.hpp"

namespace cppwrf::io {

namespace {

// data/verified_combos.txt (src/io/verified_combos.cmake writes it as a raw string literal at build time)
const char* const kBuiltinCombos =
#include "verified_combos.inc"
    ;

const char* const kFeatureNames[kComboFeatures] = {"nest", "moving", "restart", "decomposed", "adaptive", "dfi"};
const char* const kBuilds[] = {"cpu_dp", "cuda_dp", "cpu_sp", "cuda_sp_id", "cuda_fast"};

std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  std::string cur;
  std::istringstream in(s);
  while (std::getline(in, cur, sep)) out.push_back(cur);
  return out;
}

bool lookup_build(const std::string& row_build, const std::string& build) {
  // the fast CUDA FP32 build has its own tolerance cases and runs the identity build's kernels with FMA contraction
  // and CUDA's math library (docs/FP32_ACCURACY.md): it is checked against both
  return row_build == build || (build == "cuda_fast" && row_build == "cuda_sp_id");
}

std::string describe(const DomainPhysics& t) {
  std::string s;
  for (int k = 0; k < kComboSelectors; ++k)
    s += std::string(k ? " " : "") + kComboSelectorNames[k] + "=" + std::to_string(t[k]);
  return s;
}

std::mutex g_attr_m;
std::string g_attr;  // under g_attr_m
thread_local bool t_attr_set = false;
thread_local std::string t_attr;

}  // namespace

const char* const kComboSelectorNames[kComboSelectors] = {"mp", "cu", "pbl", "sfclay", "lsm",
                                                          "ra_lw", "ra_sw", "urban", "ocean", "lake"};
const char* const kComboSelectorKeys[kComboSelectors] = {
    "phys.mp_physics",    "phys.cu_physics",    "phys.bl_pbl_physics", "phys.sf_sfclay_physics", "phys.sf_surface_physics",
    "phys.ra_lw_physics", "phys.ra_sw_physics", "phys.sf_urban_physics", "phys.sf_ocean_physics", "phys.sf_lake_physics"};

std::string feature_names(unsigned features) {
  std::string s;
  for (int i = 0; i < kComboFeatures; ++i)
    if (features & (1u << i)) s += std::string(s.empty() ? "" : ",") + kFeatureNames[i];
  return s.empty() ? "-" : s;
}

std::vector<ComboRow> parse_verified_combos(const std::string& text, const std::string& source) {
  std::vector<ComboRow> rows;
  std::istringstream in(text);
  std::string line;
  int n = 0;
  while (std::getline(in, line)) {
    ++n;
    if (const std::size_t hash = line.find('#'); hash != std::string::npos) line = line.substr(0, hash);
    std::istringstream ls(line);
    std::string build, feats, doms, name, extra;
    if (!(ls >> build)) continue;
    const std::string where = source + ":" + std::to_string(n);
    if (!(ls >> feats >> doms >> name) || (ls >> extra))
      throw ConfigError(where + ": a row is <build> <features> <domains> <case>");
    if (std::find(std::begin(kBuilds), std::end(kBuilds), build) == std::end(kBuilds))
      throw ConfigError(where + ": unknown build '" + build + "'");
    ComboRow r;
    r.build = build;
    r.case_name = name;
    r.line = n;
    if (feats != "-")
      for (const std::string& f : split(feats, ',')) {
        const auto it = std::find(std::begin(kFeatureNames), std::end(kFeatureNames), f);
        if (it == std::end(kFeatureNames)) throw ConfigError(where + ": unknown feature '" + f + "'");
        r.features |= 1u << (it - std::begin(kFeatureNames));
      }
    for (const std::string& d : split(doms, '/')) {
      const std::vector<std::string> v = split(d, '.');
      if (v.size() != kComboSelectors)
        throw ConfigError(where + ": a domain has " + std::to_string(kComboSelectors) + " selectors, not '" + d + "'");
      DomainPhysics t{};
      for (int k = 0; k < kComboSelectors; ++k) {
        char* end = nullptr;
        const long x = std::strtol(v[k].c_str(), &end, 10);
        if (v[k].empty() || *end || x < INT_MIN || x > INT_MAX) throw ConfigError(where + ": '" + d + "' is not integers");
        t[k] = int(x);
      }
      r.domains.push_back(t);
    }
    rows.push_back(std::move(r));
  }
  return rows;
}

const std::vector<ComboRow>& verified_combos() {
  static const std::vector<ComboRow> rows = [] {
    std::vector<ComboRow> r = parse_verified_combos(kBuiltinCombos, "data/verified_combos.txt");
    if (const char* extra = std::getenv("CPPWRF_VERIFIED_COMBOS_EXTRA"); extra && *extra) {
      // a test hook: its rows count as verified, so the run says so and its files carry extra_combos_attribute()
      std::fprintf(stderr, "cppwrf: warning: CPPWRF_VERIFIED_COMBOS_EXTRA=%s adds rows to the verified combinations "
                   "(a test hook); the files carry verified_combos_extra in CPPWRF_UNVERIFIED_OPTIONS\n", extra);
      std::ifstream f(extra);
      if (!f) throw ConfigError(std::string("CPPWRF_VERIFIED_COMBOS_EXTRA: cannot read ") + extra);
      std::ostringstream s;
      s << f.rdbuf();
      for (ComboRow& x : parse_verified_combos(s.str(), extra)) r.push_back(std::move(x));
    }
    return r;
  }();
  return rows;
}

DomainPhysics domain_physics(const Config& cfg) {
  DomainPhysics t{};
  const auto& e = cfg.entries();
  for (int k = 0; k < kComboSelectors; ++k) {
    const auto it = e.find(kComboSelectorKeys[k]);
    if (it == e.end()) continue;
    const std::string v = trim(it->second);
    char* end = nullptr;
    const long x = std::strtol(v.c_str(), &end, 10);
    // a malformed value: the scheme's own reader stops on it with its message; 0 here leaves that to it
    t[k] = (v.empty() || *end || x < INT_MIN || x > INT_MAX) ? 0 : int(x);
  }
  return t;
}

std::string domains_text(const std::vector<DomainPhysics>& domains) {
  std::string s;
  for (std::size_t d = 0; d < domains.size(); ++d) {
    if (d) s += "/";
    for (int k = 0; k < kComboSelectors; ++k) s += (k ? "." : "") + std::to_string(domains[d][k]);
  }
  return s;
}

unsigned run_features(const Config& root, bool decomposed, bool dfi) {
  const auto& e = root.entries();
  auto get = [&](const char* k) {
    const auto it = e.find(k);
    return it == e.end() ? std::string() : to_lower(trim(it->second));
  };
  auto as_bool = [](const std::string& v) { return v == "true" || v == "1" || v == "yes"; };
  auto as_int = [](const std::string& v) { return v.empty() ? 0L : std::strtol(v.c_str(), nullptr, 10); };
  unsigned f = 0;
  if (as_int(get("domains.max_dom")) > 1) {
    f |= kFeatNest;
    if (as_int(get("domains.num_moves")) > 0 || as_bool(get("domains.vortex_following"))) f |= kFeatMoving;
  }
  if (!get("run.restart_file").empty()) f |= kFeatRestart;
  if (decomposed) f |= kFeatDecomposed;
  if (as_bool(get("time.adaptive"))) f |= kFeatAdaptive;
  if (dfi) f |= kFeatDfi;
  return f;
}

std::string nest_layout(const Config& root) {
  const auto& e = root.entries();
  auto get = [&](const char* k, long def) {
    const auto it = e.find(k);
    return it == e.end() || trim(it->second).empty() ? def : std::strtol(trim(it->second).c_str(), nullptr, 10);
  };
  return "max_dom=" + std::to_string(get("domains.max_dom", 1)) + " feedback=" + std::to_string(get("domains.feedback", 1)) +
         " smooth_option=" + std::to_string(get("domains.smooth_option", 2));
}

ComboVerdict combination_verdict(const std::vector<ComboRow>& rows, const std::string& build, unsigned features,
                                 const std::vector<DomainPhysics>& domains, const std::string& nest_layout) {
  ComboVerdict v;
  std::vector<const ComboRow*> mine;
  for (const ComboRow& r : rows)
    if (lookup_build(r.build, build)) mine.push_back(&r);
  if (mine.empty()) {
    v.reasons.push_back("no suite case runs the " + build + " build");
    return v;
  }
  // 1. each domain's selectors have run together, in any build (the coupling of the schemes is the same code)
  std::set<DomainPhysics> tuples;
  for (const ComboRow& r : rows) tuples.insert(r.domains.begin(), r.domains.end());
  for (std::size_t d = 0; d < domains.size(); ++d)
    if (!tuples.count(domains[d])) {
      char tag[16];
      std::snprintf(tag, sizeof(tag), "d%02d", int(d + 1));
      v.reasons.push_back(std::string(tag) + "'s physics (" + describe(domains[d]) + ") has not run together in the suite");
    }
  // 2. each scheme (a selector's non-zero value) has run in this build (i = -1), and with each feature of the run
  for (int i = -1; i < kComboFeatures; ++i) {
    const unsigned f = i < 0 ? 0u : 1u << i;
    if (i >= 0 && !(features & f)) continue;
    std::vector<const ComboRow*> with_f;
    for (const ComboRow* r : mine)
      if (i < 0 || (r->features & f)) with_f.push_back(r);
    if (with_f.empty()) {
      v.reasons.push_back("no " + build + " suite case runs with feature " + kFeatureNames[i]);
      continue;
    }
    for (int k = 0; k < kComboSelectors; ++k) {
      std::set<int> have, want;
      for (const ComboRow* r : with_f)
        for (const DomainPhysics& t : r->domains) have.insert(t[k]);
      for (const DomainPhysics& t : domains)
        if (t[k] != 0) want.insert(t[k]);
      for (int x : want)
        if (!have.count(x))
          v.reasons.push_back(std::string(kComboSelectorNames[k]) + "=" + std::to_string(x) +
                              (i < 0 ? " has not run in the " + build + " build"
                                     : std::string(" has not run with feature ") + kFeatureNames[i] + " in the " +
                                           build + " build"));
    }
  }
  // 4. the multi-layer urban schemes (sf_urban_physics 2 BEP, 3 BEP+BEM) are coupled to the PBL scheme (BEP's source
  // terms and fields in YSU / BouLac, restart fields of both): the pair (urban, pbl) has run in this build with each
  // feature of the run (rule 2 composed BEP and BouLac each restarted into a restarted BEP + BouLac no case runs)
  for (int i = 0; i < kComboFeatures; ++i) {
    const unsigned f = 1u << i;
    if (!(features & f)) continue;
    for (const DomainPhysics& t : domains) {
      if (t[7] < 2) continue;
      bool ran = false;
      for (const ComboRow* r : mine)
        if (r->features & f)
          for (const DomainPhysics& u : r->domains) ran = ran || (u[7] == t[7] && u[2] == t[2]);
      if (!ran)
        v.reasons.push_back("urban=" + std::to_string(t[7]) + " with pbl=" + std::to_string(t[2]) +
                            " has not run with feature " + kFeatureNames[i] + " in the " + build + " build");
    }
  }
  // 5. a decomposed nested run (tiles, MPI ranks): the suite's decomposed nest cases run one layout (two domains,
  // two-way feedback, smooth_option 2); more domains (a nest of a nest, siblings), a one-way nest or another smoother
  // have run in one patch only
  if ((features & kFeatNest) && (features & kFeatDecomposed) && !nest_layout.empty() &&
      nest_layout != kDecomposedNestLayout)
    v.reasons.push_back("the nest layout " + nest_layout + " has not run decomposed (the decomposed nest cases run " +
                        kDecomposedNestLayout + ")");
  // 3. the features have run together in this build
  bool together = features == 0;
  for (const ComboRow* r : mine) together = together || (features & ~r->features) == 0;
  if (!together)
    v.reasons.push_back("the features " + feature_names(features) + " have not run together in the " + build + " build");
  v.verified = v.reasons.empty();
  // the nearest row of the build: fewest differing selectors over the domains, then fewest differing features
  long best = -1;
  for (const ComboRow* r : mine) {
    long dd = std::labs(long(r->domains.size()) - long(domains.size()));
    for (const DomainPhysics& t : domains) {
      int m = kComboSelectors;
      for (const DomainPhysics& u : r->domains) {
        int c = 0;
        for (int k = 0; k < kComboSelectors; ++k) c += t[k] != u[k];
        m = std::min(m, c);
      }
      dd += m;
    }
    const long score = dd * 64 + __builtin_popcount(features ^ r->features);
    if (best < 0 || score < best) {
      best = score;
      v.nearest = r;
    }
  }
  return v;
}

std::string enforce_combination(const ComboVerdict& v, bool allow, const std::string& build, unsigned features,
                                const std::vector<DomainPhysics>& domains, const std::string& context) {
  if (v.verified) return "";
  std::string why;
  for (const std::string& r : v.reasons) why += (why.empty() ? "" : "; ") + r;
  std::string nearest;
  if (v.nearest)
    nearest = "; the nearest verified combination is " + v.nearest->case_name + " (features " +
              feature_names(v.nearest->features) + ", physics " + domains_text(v.nearest->domains) + ")";
  const std::string run = build + " run, features " + feature_names(features) + ", physics " + domains_text(domains) +
                          " (mp.cu.pbl.sfclay.lsm.ra_lw.ra_sw.urban.ocean.lake per domain)";
  if (!allow)
    throw ConfigError(context + "this combination is not verified (no suite case compares it with WRF; "
                      "data/verified_combos.txt): " + run + ": " + why + nearest +
                      "; set cppwrf.allow_unverified = true (namelist.input: &cppwrf allow_unverified = .true. /) to "
                      "run it");
  std::fprintf(stderr, "cppwrf: warning: %sthis combination is not verified: %s: %s%s; run because "
               "cppwrf.allow_unverified = true is set\n", context.c_str(), run.c_str(), why.c_str(), nearest.c_str());
  return "combination=" + build + ":" + feature_names(features) + ":" + domains_text(domains) + ":unverified";
}

void set_combination_attribute(const std::string& a) {
  std::lock_guard<std::mutex> lk(g_attr_m);
  g_attr = a;
}

void set_thread_combination_attribute(const std::string* a) {
  t_attr_set = a != nullptr;
  t_attr = a ? *a : std::string();
}

void append_combination_attribute(const std::string& entry) {
  if (t_attr_set) {  // an ensemble member's thread: its own entry (the one its files get)
    if (t_attr.find(entry) == std::string::npos) t_attr = join_attributes(t_attr, entry);
    return;
  }
  std::lock_guard<std::mutex> lk(g_attr_m);
  if (g_attr.find(entry) == std::string::npos) g_attr = join_attributes(g_attr, entry);
}

std::string combination_attribute() {
  if (t_attr_set) return t_attr;
  std::lock_guard<std::mutex> lk(g_attr_m);
  return g_attr;
}

std::string extra_combos_attribute() {
  const char* extra = std::getenv("CPPWRF_VERIFIED_COMBOS_EXTRA");
  return extra && *extra ? "verified_combos_extra" : "";
}

std::string join_attributes(const std::string& a, const std::string& b) {
  if (a.empty()) return b;
  if (b.empty()) return a;
  return a + ";" + b;
}

}  // namespace cppwrf::io
