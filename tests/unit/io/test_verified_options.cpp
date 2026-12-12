// SPDX-License-Identifier: GPL-3.0-or-later
// The FP32 builds' verified option values (src/io/verified_options.hpp, data/verified_options.txt): the table parser,
// the comparison of values, the rule (defaults, switches, quantities, words, keys without a key row, per-domain
// values, the fast build's lookup) and the gate on a small table; then the built-in table: every row is a value the
// rule accepts in its build, and without the row (a mutant of the table) the rule refuses it. Mutants of the rule's
// inputs (a changed default, a changed class, a dropped section) must each change a verdict. The whole path through
// the model is tests/verify/combo_cases_test.py (every suite run) and tests/verify/option_guard_test.py (a run).
#include "io/verified_options.hpp"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

using namespace cppwrf::io;

#define CHECK(cond)                                                                        \
  do {                                                                                     \
    if (!(cond)) {                                                                         \
      std::cerr << "FAILED: " #cond " at " << __FILE__ << ":" << __LINE__ << "\n";         \
      std::exit(1);                                                                        \
    }                                                                                      \
  } while (false)

template <typename F>
static std::string error_of(F f) {
  try {
    f();
  } catch (const ConfigError& e) {
    return e.what();
  }
  return "";
}

static bool has(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

static const char* kSmall =
    "# a small table\n"
    "sections phys dyn\n"
    "key phys.skin     switch   0\n"
    "key phys.cld      switch   2\n"
    "key phys.flag     switch   0\n"
    "key phys.radt     quantity 0\n"
    "key phys.bucket   quantity -1\n"
    "key phys.len      quantity ?\n"
    "key phys.nosingle switch   ?\n"
    "key phys.dir      free     -\n"
    "key run.case      word     ?\n"
    "key time.sound    quantity 0\n"
    "cpu_sp     phys.skin     1     case_a\n"
    "cpu_sp     phys.radt     *     case_a\n"
    "cpu_sp     phys.len      30    case_a\n"
    "cpu_sp     phys.nosingle 2     case_a\n"
    "cpu_sp     phys.unlisted 3     case_a\n"
    "cpu_sp     run.case      real  case_a\n"
    "cuda_sp_id phys.cld      3     case_b\n"
    "cuda_fast  phys.cld      4     case_c\n";

// the misses of one domain's entries, as "key=value key=value"
static std::string misses(const OptionTable& t, const std::string& build, const OptionEntries& e) {
  std::string s;
  for (const OptionMiss& m : option_misses(t, build, {e})) s += (s.empty() ? "" : " ") + m.key + "=" + m.value;
  return s;
}

// the misses of one key only (a row's value can switch other options on: their nodefault defaults then act)
static std::string misses_of(const OptionTable& t, const std::string& build, const OptionEntries& e,
                             const std::string& key) {
  std::string s;
  for (const OptionMiss& m : option_misses(t, build, {e}))
    if (m.key == key) s += (s.empty() ? "" : " ") + m.key + "=" + m.value;
  return s;
}

// the same without the pairs' misses (value "<value>,<controller>=<value>"): the rows' own rule
static std::string plain_misses_of(const OptionTable& t, const std::string& build, const OptionEntries& e,
                                   const std::string& key) {
  std::string s;
  for (const OptionMiss& m : option_misses(t, build, {e}))
    if (m.key == key && m.value.find(',') == std::string::npos) s += (s.empty() ? "" : " ") + m.key + "=" + m.value;
  return s;
}

int main() {
  // --- the parser
  const OptionTable t = parse_verified_options(kSmall, "small");
  CHECK(t.sections == (std::vector<std::string>{"phys", "dyn"}));
  CHECK(t.keys.size() == 10 && t.rows.size() == 8);
  CHECK(t.keys.at("phys.cld").cls == OptionKey::kSwitch && t.keys.at("phys.cld").has_default && t.keys.at("phys.cld").def == "2");
  CHECK(t.keys.at("phys.len").cls == OptionKey::kQuantity && !t.keys.at("phys.len").has_default);
  CHECK(t.keys.at("phys.dir").cls == OptionKey::kFree && !t.keys.at("phys.dir").has_default);
  CHECK(t.rows[0].build == "cpu_sp" && t.rows[0].key == "phys.skin" && t.rows[0].value == "1" && t.rows[0].case_name == "case_a");
  CHECK(has(error_of([] { parse_verified_options("cpu_sp phys.x 1\n", "bad"); }), "bad:1: a row is key <key>"));
  CHECK(has(error_of([] { parse_verified_options("cpu_dp phys.x 1 c\n", "bad"); }), "unknown build 'cpu_dp'"));
  CHECK(has(error_of([] { parse_verified_options("key phys.x choice 1\n", "bad"); }), "unknown class 'choice'"));

  // --- values
  CHECK(option_values_equal("1", "1.0") && option_values_equal(" true ", "1") && option_values_equal("no", "0"));
  CHECK(option_values_equal("3.e8", "300000000") && option_values_equal("Real", "real") && option_values_equal("5.", "5"));
  CHECK(!option_values_equal("1", "2") && !option_values_equal("real", "1") && !option_values_equal("", "0"));
  // decimal numbers only (tools/verified_options.py canon): hex, nan, inf are words
  CHECK(!option_values_equal("0x1", "1") && !option_values_equal("1_0", "10") && option_values_equal("1E3", "1000"));
  CHECK(!option_values_equal("nan", "nan0") && option_values_equal("inf", "INF") && !option_values_equal("inf", "1e999"));
  CHECK(option_rule_applies("cpu_sp") && option_rule_applies("cuda_sp_id") && option_rule_applies("cuda_fast") &&
        option_rule_applies("hip_sp"));
  CHECK(!option_rule_applies("cpu_dp") && !option_rule_applies("cuda_dp") && !option_rule_applies("hip_dp") &&
        !option_rule_applies(""));

  // --- the rule
  CHECK(misses(t, "cpu_sp", {}) == "");
  // a default, however written; a value with a row; a value without one
  CHECK(misses(t, "cpu_sp", {{"phys.skin", "0"}, {"phys.cld", "2.0"}, {"phys.flag", "false"}}) == "");
  CHECK(misses(t, "cpu_sp", {{"phys.skin", "1"}}) == "" && misses(t, "cpu_sp", {{"phys.skin", "true"}}) == "");
  CHECK(misses(t, "cpu_sp", {{"phys.skin", "2"}}) == "phys.skin=2");
  CHECK(misses(t, "cpu_sp", {{"phys.flag", "true"}}) == "phys.flag=true");
  // a quantity: away from its default as a whole, with a * row only
  CHECK(misses(t, "cpu_sp", {{"phys.radt", "0.0"}, {"phys.radt2", "0"}}) == "phys.radt2=0");  // (radt2: unlisted)
  CHECK(misses(t, "cpu_sp", {{"phys.radt", "17.5"}}) == "");
  CHECK(misses(t, "cpu_sp", {{"phys.bucket", "-1."}}) == "" && misses(t, "cpu_sp", {{"phys.bucket", "100"}}) == "phys.bucket=100");
  // a quantity or a switch without a default: the rows' values only
  CHECK(misses(t, "cpu_sp", {{"phys.len", "30.0"}}) == "" && misses(t, "cpu_sp", {{"phys.len", "31"}}) == "phys.len=31");
  CHECK(misses(t, "cpu_sp", {{"phys.nosingle", "2"}}) == "" && misses(t, "cpu_sp", {{"phys.nosingle", "0"}}) == "phys.nosingle=0");
  // a key of a section without a key row: a switch without a default; a free key; a selector; a key of no section
  CHECK(misses(t, "cpu_sp", {{"phys.unlisted", "3"}}) == "" && misses(t, "cpu_sp", {{"phys.unlisted", "0"}}) == "phys.unlisted=0");
  CHECK(misses(t, "cpu_sp", {{"dyn.new_opt", "1"}}) == "dyn.new_opt=1");
  CHECK(misses(t, "cpu_sp", {{"phys.dir", "/somewhere"}, {"phys.mp_physics", "99"}, {"output.format", "wrf"}}) == "");
  CHECK(misses(t, "cpu_sp", {{"time.sound", "6"}}) == "time.sound=6" && misses(t, "cpu_sp", {{"time.dt", "6"}}) == "");
  // a word
  CHECK(misses(t, "cpu_sp", {{"run.case", "real"}}) == "" && misses(t, "cpu_sp", {{"run.case", "em_hill2d_x"}}) == "run.case=em_hill2d_x");
  // the builds: each its own rows; the fast build also the identity build's; a build without rows
  CHECK(misses(t, "cuda_sp_id", {{"phys.cld", "3"}}) == "" && misses(t, "cpu_sp", {{"phys.cld", "3"}}) == "phys.cld=3");
  CHECK(misses(t, "cuda_fast", {{"phys.cld", "3"}}) == "" && misses(t, "cuda_fast", {{"phys.cld", "4"}}) == "");
  CHECK(misses(t, "cuda_sp_id", {{"phys.cld", "4"}}) == "phys.cld=4" && misses(t, "cuda_fast", {{"phys.skin", "1"}}) == "phys.skin=1");
  CHECK(misses(t, "hip_sp", {{"phys.skin", "1"}, {"phys.cld", "2"}}) == "phys.skin=1");
  // per-domain values: each domain's entries, one miss per value with its domains
  {
    const std::vector<OptionMiss> m =
        option_misses(t, "cpu_sp", {{{"phys.skin", "1"}, {"phys.cld", "5"}}, {{"phys.skin", "3"}, {"phys.cld", "5"}}, {{"phys.cld", "2"}}});
    CHECK(m.size() == 2 && m[0].key == "phys.cld" && m[0].value == "5" && m[0].domains == (std::vector<int>{1, 2}));
    CHECK(m[1].key == "phys.skin" && m[1].value == "3" && m[1].domains == (std::vector<int>{2}));
    CHECK(m[0].proven == "2 (the default)" && m[1].proven == "0 (the default), 1");
    const std::string text = option_misses_text(m, "cpu_sp", true);
    CHECK(text == "phys.cld = 5 (d01, d02; the cpu_sp cases run 2 (the default)); phys.skin = 3 (d02; the cpu_sp cases "
                  "run 0 (the default), 1)");
    CHECK(option_misses_text(option_misses(t, "cpu_sp", {{{"dyn.new_opt", "1"}}}), "cpu_sp", false) ==
          "dyn.new_opt = 1 (no cpu_sp case sets this option)");
    CHECK(option_misses(t, "cpu_sp", {{{"phys.bucket", "5"}}})[0].proven == "-1 (the default)");
    CHECK(option_misses(t, "cuda_fast", {{{"phys.cld", "7"}}})[0].proven == "2 (the default), 3, 4");
  }

  // --- nodefault rows, inert keys, signed quantities, WRF's aliases and derived values
  {
    const OptionTable n = parse_verified_options(
        std::string(kSmall) +
            "key dyn.damp_opt switch 0\nkey dyn.km_opt switch 1\nkey dyn.diff_opt switch ?\nkey dyn.khdif quantity 0\n"
            "key fdda.ramp signed 0\nnodefault cpu_sp dyn.damp_opt -\nnodefault cpu_sp dyn.km_opt -\n"
            "cpu_sp dyn.damp_opt 3 case_a\ncpu_sp dyn.diff_opt 1 case_a\ncpu_sp dyn.km_opt 4 case_a\n"
            "cpu_sp fdda.ramp * case_a\n",
        "nd");
    CHECK(n.nodefault.size() == 2 && n.nodefault.count({"cpu_sp", "dyn.damp_opt"}));
    CHECK(has(error_of([] { parse_verified_options("nodefault cpu_dp dyn.x -\n", "bad"); }), "unknown build 'cpu_dp'"));
    // the default of a nodefault key is refused, set or not; another build's rows do not count
    CHECK(misses(n, "cpu_sp", {}) == "dyn.damp_opt=0" && misses(n, "cpu_sp", {{"dyn.damp_opt", "0"}}) == "dyn.damp_opt=0");
    CHECK(misses(n, "cpu_sp", {{"dyn.damp_opt", "3"}}) == "" && misses(n, "cuda_sp_id", {}) == "");
    CHECK(option_misses(n, "cpu_sp", {{}})[0].proven == "3");
    // km_opt: its default inert without diffusion, refused with it; khdif > 0 switches diffusion on
    CHECK(misses(n, "cpu_sp", {{"dyn.damp_opt", "3"}, {"dyn.diff_opt", "1"}}) == "dyn.km_opt=1");
    CHECK(misses(n, "cpu_sp", {{"dyn.damp_opt", "3"}, {"dyn.diff_opt", "1"}, {"dyn.km_opt", "4"}}) == "");
    CHECK(option_inert("dyn.km_opt", "1", {}) && !option_inert("dyn.km_opt", "1", {{"dyn.khdif", "100"}}));
    CHECK(!option_inert("dyn.km_opt", "2", {{"dyn.diff_opt", "0"}}) && option_inert("dyn.km_opt", "4", {{"dyn.diff_opt", "0"}}));
    CHECK(option_inert("dyn.khdif", "100", {{"dyn.diff_opt", "2"}, {"dyn.km_opt", "2"}}));
    CHECK(!option_inert("dyn.khdif", "100", {{"dyn.diff_opt", "1"}, {"dyn.km_opt", "1"}}));
    CHECK(!option_inert("dyn.kvdif", "1", {{"dyn.diff_opt", "2"}}) && option_inert("dyn.kvdif", "1", {}));
    // kvdif: only the vertical diffusion without a PBL scheme reads it (diff_opt 1's, diff_opt 2's with km_opt 1)
    CHECK(option_inert("dyn.kvdif", "1", {{"dyn.diff_opt", "2"}, {"dyn.km_opt", "2"}}));
    CHECK(option_inert("dyn.kvdif", "1", {{"dyn.diff_opt", "1"}, {"phys.bl_pbl_physics", "1"}}));
    CHECK(!option_inert("dyn.kvdif", "1", {{"dyn.diff_opt", "1"}, {"dyn.km_opt", "4"}}));
    CHECK(!option_inert("phys.radt", "1", {}));
    // smooth_option: inert without feedback (feedback's default 1)
    CHECK(option_inert("domains.smooth_option", "0", {{"domains.feedback", "0"}}));
    CHECK(!option_inert("domains.smooth_option", "0", {}) &&
          !option_inert("domains.smooth_option", "0", {{"domains.feedback", "1"}}));
    // a signed quantity: * proves values above zero only
    CHECK(misses(n, "cpu_sp", {{"dyn.damp_opt", "3"}, {"fdda.ramp", "30"}}) == "");
    CHECK(misses(n, "cpu_sp", {{"dyn.damp_opt", "3"}, {"fdda.ramp", "-30"}}) == "fdda.ramp=-30");
    // the aliases and derived values (option_entries normalises; here by hand)
    OptionEntries e{{"stoch.stoch_force_opt", "1"}, {"stoch.stoch_vertstruc_opt", "1"}, {"phys.prec_acc_dt", "30"},
                    {"phys.prec_acc_opt", "1"}, {"tracers.names", " "}};
    normalize_option_entries(e);
    CHECK(e == (OptionEntries{{"stoch.skebs", "1"}, {"stoch.skebs_vertstruc", "1"}, {"phys.prec_acc_dt", "30"}}));
    OptionEntries f{{"phys.prec_acc_opt", "1"}, {"stoch.stoch_force_opt", "0"}, {"stoch.skebs", "1"}};
    normalize_option_entries(f);
    CHECK(f == (OptionEntries{{"phys.prec_acc_opt", "1"}, {"stoch.skebs", "1"}}));  // no prec_acc_dt: not derived
    // the soil layers the model runs (cases/real_physics.cpp): RUC without 6 / 9 runs 6, Noah 4 whatever is set
    auto layers = [](OptionEntries g) {
      normalize_option_entries(g);
      const auto it = g.find("phys.num_soil_layers");
      return it == g.end() ? std::string("-") : it->second;
    };
    CHECK(layers({{"phys.sf_surface_physics", "3"}}) == "6" && layers({{"phys.sf_surface_physics", "3"},
                                                                        {"phys.num_soil_layers", "4"}}) == "6");
    CHECK(layers({{"phys.sf_surface_physics", "3"}, {"phys.num_soil_layers", "9"}}) == "9");
    CHECK(layers({{"phys.sf_surface_physics", "2"}, {"phys.num_soil_layers", "9"}}) == "4");
    CHECK(layers({{"phys.num_soil_layers", "4"}}) == "5" && layers({}) == "-");
    CHECK(layers({{"phys.sf_surface_physics", "x"}}) == "-");
    // acts rows: a nodefault key's default is refused only where its code runs; a value away from it everywhere
    const OptionTable a = parse_verified_options(
        "sections phys\nkey phys.mf switch 1\nkey phys.radt quantity 0\nnodefault cpu_sp phys.mf -\n"
        "nodefault cpu_sp phys.radt -\nacts phys.mf phys.bl_pbl_physics=0 4\nacts phys.radt phys.ra_lw_physics=0 !0\n"
        "acts phys.radt phys.ra_sw_physics=0 !0\ncpu_sp phys.mf 0 case_a\ncpu_sp phys.radt * case_a\n",
        "acts");
    CHECK(a.acts.at("phys.radt").size() == 2 && !a.acts.at("phys.radt")[0].inside &&
          a.acts.at("phys.mf")[0].controller == "phys.bl_pbl_physics" && a.acts.at("phys.mf")[0].def == "0");
    CHECK(misses(a, "cpu_sp", {}) == "" && misses(a, "cpu_sp", {{"phys.bl_pbl_physics", "4"}}) == "phys.mf=1");
    CHECK(misses(a, "cpu_sp", {{"phys.bl_pbl_physics", "4"}, {"phys.mf", "0"}}) == "");
    CHECK(misses(a, "cpu_sp", {{"phys.mf", "2"}}) == "phys.mf=2");
    CHECK(misses(a, "cpu_sp", {{"phys.ra_sw_physics", "1"}}) == "phys.radt=0");
    CHECK(misses(a, "cpu_sp", {{"phys.ra_sw_physics", "1"}, {"phys.radt", "10"}}) == "");
    CHECK(option_acts(a, "phys.mf", {{"phys.bl_pbl_physics", "4"}}) && !option_acts(a, "phys.mf", {}) &&
          option_acts(a, "phys.other", {}));
    // a row of two terms: both must hold
    const OptionTable c2 = parse_verified_options(
        "sections phys\nkey phys.k switch 0\nacts phys.k phys.a=0&phys.b=0 1&!0,2\n", "and");
    CHECK(c2.acts.at("phys.k").size() == 1 && c2.acts.at("phys.k")[0].also.size() == 1 &&
          !c2.acts.at("phys.k")[0].also[0].inside);
    CHECK(option_acts(c2, "phys.k", {{"phys.a", "1"}, {"phys.b", "1"}}) &&
          !option_acts(c2, "phys.k", {{"phys.a", "1"}}) && !option_acts(c2, "phys.k", {{"phys.a", "1"}, {"phys.b", "2"}}) &&
          !option_acts(c2, "phys.k", {{"phys.b", "1"}}));
    for (const char* bad : {"acts phys.mf phys.bl_pbl_physics 4\n", "acts phys.mf =0 4\n", "acts phys.mf phys.x=0 !\n",
                            "acts phys.mf phys.x=0&phys.y=0 1\n", "acts phys.mf phys.x=0&phys.y=0 1&\n"})
      CHECK(has(error_of([&] { parse_verified_options(bad, "bad"); }), "an acts row"));
    // option_entries keeps the selectors and the controllers (read by the rule, not checked)
    const Config c = Config::from_string("[phys]\nbl_pbl_physics = 4\nra_lw_physics = 4\n[time]\nadaptive = true\n"
                                         "[output]\ndir = x\n", {});
    const OptionEntries ce = option_entries(a, c);
    CHECK(ce.count("phys.bl_pbl_physics") && ce.count("phys.ra_lw_physics") && !ce.count("output.dir"));
  }

  // --- the gate
  {
    const std::vector<OptionMiss> m = option_misses(t, "cpu_sp", {{{"phys.skin", "2"}, {"phys.bucket", "100"}}});
    CHECK(enforce_options({}, false, "cpu_sp", false).empty());
    const std::string err = error_of([&] { enforce_options(m, false, "cpu_sp", false, "member 2: "); });
    CHECK(has(err, "member 2: this FP32 run sets option values that no suite case of the cpu_sp build compares with "
                   "WRF real*4 (data/verified_options.txt): phys.bucket = 100 (the cpu_sp cases run -1 (the default)); "
                   "phys.skin = 2 (the cpu_sp cases run 0 (the default), 1)"));
    CHECK(has(err, "cppwrf.allow_unverified = true") && has(err, "&cppwrf allow_unverified = .true. /") &&
          has(err, "CPPWRF_UNVERIFIED_OPTIONS"));
    CHECK(enforce_options(m, true, "cpu_sp", false) ==
          "option=cpu_sp:phys.bucket=100:unverified;option=cpu_sp:phys.skin=2:unverified");
  }

  // --- mutants of the small table: each changes the verdict it must
  auto mutant = [&](const std::string& from, const std::string& to) {
    std::string s = kSmall;
    const std::size_t at = s.find(from);
    CHECK(at != std::string::npos);
    s.replace(at, from.size(), to);
    return parse_verified_options(s, "mutant");
  };
  // a row dropped: its value is refused
  CHECK(misses(mutant("cpu_sp     phys.skin     1     case_a\n", ""), "cpu_sp", {{"phys.skin", "1"}}) == "phys.skin=1");
  CHECK(misses(mutant("cpu_sp     phys.radt     *     case_a\n", ""), "cpu_sp", {{"phys.radt", "17.5"}}) == "phys.radt=17.5");
  CHECK(misses(mutant("cuda_sp_id phys.cld      3     case_b\n", ""), "cuda_fast", {{"phys.cld", "3"}}) == "phys.cld=3");
  // a row of another build does not count
  CHECK(misses(mutant("cpu_sp     phys.skin     1", "cuda_fast  phys.skin     1"), "cpu_sp", {{"phys.skin", "1"}}) == "phys.skin=1");
  // a changed default: the old default is refused, the new one accepted
  CHECK(misses(mutant("key phys.cld      switch   2", "key phys.cld      switch   1"), "cpu_sp", {{"phys.cld", "2"}}) == "phys.cld=2");
  CHECK(misses(mutant("key phys.cld      switch   2", "key phys.cld      switch   1"), "cpu_sp", {{"phys.cld", "1"}}) == "");
  // a default lost: the value needs a row
  CHECK(misses(mutant("key phys.skin     switch   0", "key phys.skin     switch   ?"), "cpu_sp", {{"phys.skin", "0"}}) == "phys.skin=0");
  // a quantity turned into a switch: the * row proves no value
  CHECK(misses(mutant("key phys.radt     quantity 0", "key phys.radt     switch   0"), "cpu_sp", {{"phys.radt", "17.5"}}) == "phys.radt=17.5");
  // a switch turned into a quantity: a value's row proves no other value, and not the class
  CHECK(misses(mutant("key phys.skin     switch   0", "key phys.skin     quantity 0"), "cpu_sp", {{"phys.skin", "1"}}) == "phys.skin=1");
  // a section dropped: its keys without a key row are no longer looked at; the listed ones are
  CHECK(misses(mutant("sections phys dyn", "sections phys"), "cpu_sp", {{"dyn.new_opt", "1"}, {"phys.skin", "2"}}) == "phys.skin=2");
  // a key made free: not looked at
  CHECK(misses(mutant("key phys.flag     switch   0", "key phys.flag     free     -"), "cpu_sp", {{"phys.flag", "true"}}) == "");

  // --- the built-in table (without the test hook's file)
  unsetenv("CPPWRF_VERIFIED_OPTIONS_FILE");
  const OptionTable& b = verified_options();
  CHECK(options_file_attribute().empty());
  CHECK(std::find(b.sections.begin(), b.sections.end(), "phys") != b.sections.end());
  CHECK(std::find(b.sections.begin(), b.sections.end(), "dyn") != b.sections.end());
  CHECK(b.keys.count("phys.sst_skin") && b.keys.at("phys.sst_skin").cls == OptionKey::kSwitch &&
        b.keys.at("phys.sst_skin").has_default && option_values_equal(b.keys.at("phys.sst_skin").def, "0"));
  CHECK(b.keys.count("phys.table_dir") && b.keys.at("phys.table_dir").cls == OptionKey::kFree);
  CHECK(!b.keys.count("phys.mp_physics"));  // the selectors are the verified combinations'
  CHECK(!b.rows.empty());
  int cpu_rows = 0, id_rows = 0, killed = 0;
  // a real case's proven entries (P4: damp_opt 3, diff_opt 1, km_opt 4, YSU, values with rows of every FP32 build) under
  // each row's value
  const OptionEntries p4{{"dyn.damp_opt", "3"}, {"dyn.diff_opt", "1"}, {"dyn.km_opt", "4"}, {"phys.bl_pbl_physics", "1"}};
  auto with = [&](const std::string& key, const std::string& v) {
    OptionEntries e = p4;
    e[key] = v;
    return e;
  };
  CHECK(misses(b, "cpu_sp", p4) == "");
  // a default no FP32 case runs where it acts (a nodefault key of both builds, taken from the table so that the check
  // follows it as cases are added): switched on through its first acts row, the default is refused, unset or written
  // out; where it does not act (no entries), it passes
  std::string nd_key, nd_ctl, nd_on;
  for (const auto& [bld, key] : b.nodefault) {
    if (bld != "cpu_sp" || !b.nodefault.count({"cuda_sp_id", key}) || !b.keys.count(key) ||
        !b.keys.at(key).has_default || key == "dyn.km_opt" || key == "dyn.khdif" || key == "dyn.kvdif")
      continue;
    const auto a = b.acts.find(key);
    if (a == b.acts.end() || a->second.empty() || !a->second.front().also.empty()) continue;
    const OptionActs& r = a->second.front();
    std::string on;
    if (r.inside) {
      on = r.values.empty() ? "" : r.values.front();
    } else {
      for (int v = 1; v < 10 && on.empty(); ++v) {
        bool out = true;
        for (const std::string& w : r.values) out = out && !option_values_equal(w, std::to_string(v));
        if (out) on = std::to_string(v);
      }
    }
    if (on.empty()) continue;
    nd_key = key, nd_ctl = r.controller, nd_on = on;
    break;
  }
  CHECK(!nd_key.empty());
  for (const char* bld : {"cpu_sp", "cuda_sp_id"}) {
    const std::string def = b.keys.at(nd_key).def;
    CHECK(misses_of(b, bld, {{nd_ctl, nd_on}}, nd_key) == nd_key + "=" + def);
    CHECK(misses_of(b, bld, {{nd_ctl, nd_on}, {nd_key, def}}, nd_key) == nd_key + "=" + def);
    CHECK(misses_of(b, bld, {}, nd_key) == "");
  }
  for (std::size_t i = 0; i < b.rows.size(); ++i) {
    const OptionRow& r = b.rows[i];
    cpu_rows += r.build == "cpu_sp";
    id_rows += r.build == "cuda_sp_id";
    // a value the row proves: its own, or for * a value that is not the key's default
    const auto k = b.keys.find(r.key);
    std::string v = r.value;
    if (v == "*" || v == "-*") {
      CHECK(k != b.keys.end() && k->second.has_default &&
            (k->second.cls == OptionKey::kQuantity || (k->second.cls == OptionKey::kSigned)));
      CHECK(v == "*" || k->second.cls == OptionKey::kSigned);
      v = v == "-*" ? "-12345" : option_values_equal(k->second.def, "12345") ? "12346" : "12345";
    } else if (k != b.keys.end() && k->second.has_default) {
      CHECK(!option_values_equal(k->second.def, v));  // the generator writes no row for a default
    }
    // (khdif acts with constant K only, option_inert: its rows, from em_quarter_ss since FP32 parity 1, are checked
    // with km_opt 1; kvdif's with km_opt 1 and no PBL scheme)
    OptionEntries e = with(r.key, v);
    if (option_inert(r.key, v, e)) e["dyn.km_opt"] = "1";
    if (option_inert(r.key, v, e)) e["phys.bl_pbl_physics"] = "0";
    CHECK(!option_inert(r.key, v, e));
    CHECK(plain_misses_of(b, r.build, e, r.key) == "");
    // the mutant without this row: refused (the fast build: unless the identity build has the value too)
    OptionTable m = b;
    m.rows.erase(m.rows.begin() + long(i));
    const bool other = r.build == "cuda_fast" && plain_misses_of(m, "cuda_sp_id", e, r.key).empty();
    if (!other) {
      CHECK(plain_misses_of(m, r.build, e, r.key) == r.key + "=" + v);
      ++killed;
    }
  }
  // every cpu_sp case is a cuda_sp_id case (tests/verify/cases/__init__.py): the two builds have the same rows
  CHECK(cpu_rows > 0 && cpu_rows == id_rows && killed >= cpu_rows + id_rows);
  // a value no FP32 case can have: the FP32 builds refuse it, however the table grows
  CHECK(misses(b, "cpu_sp", with("phys.sst_skin", "77")) == "phys.sst_skin=77");
  CHECK(misses(b, "cuda_sp_id", with("dyn.an_option_of_tomorrow", "1")) == "dyn.an_option_of_tomorrow=1");
  // the review's findings: constant K, tracers, the moving nests' and the boundary widths' other values are refused
  // (a ramp before end_h, dtramp_min < 0, is FP32-verified since FP32 parity 2: real_fdy_fp32_cpu); the aliases of
  // verified values pass (option_entries normalises them)
  // (constant K: km_opt 1 with diff_opt 1 and its khdif, whose default 0 no FP32 case runs with constant K; km_opt 1
  // itself, the default, is refused only while it has nodefault rows)
  for (const char* bld : {"cpu_sp", "cuda_fast"}) {
    const bool km1 = b.nodefault.count({bld, "dyn.km_opt"}) ||
                     (std::string(bld) == "cuda_fast" && b.nodefault.count({"cuda_sp_id", "dyn.km_opt"}));
    CHECK(b.nodefault.count({bld, "dyn.khdif"}));
    CHECK(misses(b, bld, with("dyn.km_opt", "1")) == std::string("dyn.khdif=0") + (km1 ? " dyn.km_opt=1" : ""));
  }
  {
    OptionEntries ramp = with("fdda.dtramp_min", "-30");
    ramp["fdda.grid_fdda"] = "1";
    ramp["fdda.gfdda_end_h"] = "1";
    ramp["fdda.gfdda_interval_m"] = "360";
    CHECK(misses(b, "cpu_sp", ramp) == "" && misses(b, "cuda_sp_id", ramp) == "");
  }
  CHECK(misses(b, "cpu_sp", with("tracers.names", "tr1")) == "tracers.names=tr1");
  // corral_dist: proven away from its default as a whole since FP32 parity 3 (MV2, VX2); blend_width 6 has no FP32 case
  CHECK(misses(b, "cpu_sp", with("domains.corral_dist", "28")) == "");
  CHECK(misses(b, "cpu_sp", with("domains.blend_width", "6")) == "domains.blend_width=6");
  CHECK(misses(b, "cpu_sp", with("domains.spec_bdy_width", "6")) == "domains.spec_bdy_width=6");
  // hypsometric_opt: the default 2 passes; 1 passes exactly when a cpu_sp case runs it (a row: OPC since FP32 parity 1)
  bool hyp1 = false;
  for (const OptionRow& r : b.rows) hyp1 = hyp1 || (r.build == "cpu_sp" && r.key == "dyn.hypsometric_opt" && r.value == "1");
  CHECK(misses(b, "cpu_sp", with("dyn.hypsometric_opt", "2")) == "");
  CHECK(misses(b, "cpu_sp", with("dyn.hypsometric_opt", "1")) == (hyp1 ? "" : "dyn.hypsometric_opt=1"));
  CHECK(misses(b, "cpu_sp", with("phys.convtrans_avglen_m", "30")) == "");
  CHECK(!b.keys.count("stoch.hrrr_cycling") || b.keys.at("stoch.hrrr_cycling").cls == OptionKey::kFree);

  // --- the pairs (PRETAG182 1.1-1.4): an idealized case's hybrid_opt, boundaries, tiles and restart, and lightning on a
  // resumed run, as the FP32 cases run them; each pair row is needed (a mutant table without it refuses its run)
  CHECK(!b.paired.empty() && !b.pairs.empty());
  {
    const OptionEntries qss = {{"run.case", "em_quarter_ss"}, {"dyn.hybrid_opt", "0"}, {"domain.bc_x", "periodic"},
                               {"domain.bc_y", "periodic"}, {"phys.mp_physics", "1"}};
    auto q = [&](const std::string& k, const std::string& v) {
      OptionEntries e = qss;
      if (v.empty()) e.erase(k);
      else e[k] = v;
      return e;
    };
    for (const char* bld : {"cpu_sp", "cuda_sp_id", "cuda_fast"}) {
      CHECK(misses_of(b, bld, qss, "dyn.hybrid_opt") == "" && misses_of(b, bld, qss, "domain.bc_x") == "");
      CHECK(misses_of(b, bld, q("dyn.hybrid_opt", "2"), "dyn.hybrid_opt") == "dyn.hybrid_opt=2,run.case=em_quarter_ss");
      CHECK(misses_of(b, bld, q("dyn.hybrid_opt", ""), "dyn.hybrid_opt") == "dyn.hybrid_opt=2,run.case=em_quarter_ss");
      CHECK(misses_of(b, bld, q("domain.bc_x", "symmetric"), "domain.bc_x") ==
            "domain.bc_x=symmetric,run.case=em_quarter_ss");
      // the decomposed quarter_ss FP32 cases (ideal_quarter_ss_k2_fp32_cpu_t2x2 and its cuda_sp_id twin) pair
      // feature.decomposed=1 in cpu_sp and cuda_sp_id; the fast build has no such case
      CHECK(misses_of(b, bld, q("feature.decomposed", "1"), "feature.decomposed") ==
            (std::string(bld) == "cuda_fast" ? "feature.decomposed=1,run.case=em_quarter_ss" : ""));
      CHECK(misses_of(b, bld, q("feature.restart", "1"), "feature.restart") ==
            "feature.restart=1,run.case=em_quarter_ss");
      // real data: hybrid_opt 2, tiles and restarts have FP32 cases; its boundaries are not looked at; hybrid_opt 0 not
      OptionEntries r = p4;
      r["feature.decomposed"] = "1";
      r["feature.restart"] = "1";
      r["domain.bc_x"] = "symmetric";
      CHECK(misses(b, bld, r) == "");
      CHECK(misses(b, bld, with("dyn.hybrid_opt", "0")) == "dyn.hybrid_opt=0,run.case=real");
      // lightning: cold starts only
      OptionEntries lt = with("phys.lightning_option", "1");
      CHECK(misses_of(b, bld, lt, "feature.restart") == "");
      lt["feature.restart"] = "1";
      CHECK(misses_of(b, bld, lt, "feature.restart") == "feature.restart=1,phys.lightning_option=1");
    }
    // each cpu_sp pair row: its values pass, and the table without it refuses them
    int pair_killed = 0;
    for (std::size_t i = 0; i < b.pairs.size(); ++i) {
      const OptionPair& r = b.pairs[i];
      if (r.build != "cpu_sp") continue;
      OptionEntries e = p4;
      e.erase("dyn.hybrid_opt");
      e[r.key] = r.value;
      e[r.controller] = r.ctl_value;
      CHECK(misses_of(b, "cpu_sp", e, r.key).find(r.controller + "=") == std::string::npos);
      OptionTable m = b;
      m.pairs.erase(m.pairs.begin() + long(i));
      CHECK(misses_of(m, "cpu_sp", e, r.key).find("," + r.controller + "=") != std::string::npos);
      ++pair_killed;
    }
    CHECK(pair_killed > 10);
    CHECK(has(error_of([] { parse_verified_options("pair cpu_sp a.b c.d=1 case\n", "bad"); }), "a pair row is"));
    CHECK(has(error_of([] { parse_verified_options("paired a.b=1 c.d=0 x\n", "bad"); }), "a paired row is"));
  }

  // --- the test hook: $CPPWRF_VERIFIED_OPTIONS_FILE marks the files
  setenv("CPPWRF_VERIFIED_OPTIONS_FILE", "/nonexistent/table.txt", 1);
  CHECK(options_file_attribute() == "verified_options_file");
  unsetenv("CPPWRF_VERIFIED_OPTIONS_FILE");

  std::cout << "test_verified_options: PASS (" << b.keys.size() << " keys, " << b.rows.size() << " rows, " << killed
            << " row mutants seen)\n";
  return 0;
}
