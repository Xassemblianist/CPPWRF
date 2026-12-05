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
  for (std::size_t i = 0; i < b.rows.size(); ++i) {
    const OptionRow& r = b.rows[i];
    cpu_rows += r.build == "cpu_sp";
    id_rows += r.build == "cuda_sp_id";
    // a value the row proves: its own, or for * a value that is not the key's default
    const auto k = b.keys.find(r.key);
    std::string v = r.value;
    if (v == "*") {
      CHECK(k != b.keys.end() && k->second.cls == OptionKey::kQuantity && k->second.has_default);
      v = option_values_equal(k->second.def, "12345") ? "12346" : "12345";
    } else if (k != b.keys.end() && k->second.has_default) {
      CHECK(!option_values_equal(k->second.def, v));  // the generator writes no row for a default
    }
    CHECK(misses(b, r.build, {{r.key, v}}) == "");
    // the mutant without this row: refused (the fast build: unless the identity build has the value too)
    OptionTable m = b;
    m.rows.erase(m.rows.begin() + long(i));
    const bool other = r.build == "cuda_fast" && misses(m, "cuda_sp_id", {{r.key, v}}).empty();
    if (!other) {
      CHECK(misses(m, r.build, {{r.key, v}}) == r.key + "=" + v);
      ++killed;
    }
  }
  // every cpu_sp case is a cuda_sp_id case (tests/verify/cases/__init__.py): the two builds have the same rows
  CHECK(cpu_rows > 0 && cpu_rows == id_rows && killed >= cpu_rows + id_rows);
  // a value no FP32 case can have: the FP32 builds refuse it, however the table grows
  CHECK(misses(b, "cpu_sp", {{"phys.sst_skin", "77"}}) == "phys.sst_skin=77");
  CHECK(misses(b, "cuda_sp_id", {{"dyn.an_option_of_tomorrow", "1"}}) == "dyn.an_option_of_tomorrow=1");

  // --- the test hook: $CPPWRF_VERIFIED_OPTIONS_FILE marks the files
  setenv("CPPWRF_VERIFIED_OPTIONS_FILE", "/nonexistent/table.txt", 1);
  CHECK(options_file_attribute() == "verified_options_file");
  unsetenv("CPPWRF_VERIFIED_OPTIONS_FILE");

  std::cout << "test_verified_options: PASS (" << b.keys.size() << " keys, " << b.rows.size() << " rows, " << killed
            << " row mutants seen)\n";
  return 0;
}
