// SPDX-License-Identifier: GPL-3.0-or-later
#include "io/verified_options.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>

#include "core/strings.hpp"
#include "io/verified_combos.hpp"

namespace cppwrf::io {

namespace {

// data/verified_options.txt (src/io/verified_options.cmake writes it as a raw string literal at build time)
const char* const kBuiltinOptions =
#include "verified_options.inc"
    ;

const char* const kOptionBuilds[] = {"cpu_sp", "cuda_sp_id", "cuda_fast"};

bool lookup_build(const std::string& row_build, const std::string& build) {
  // as the verified combinations: the fast CUDA FP32 build is checked against its own rows and the identity build's
  return row_build == build || (build == "cuda_fast" && row_build == "cuda_sp_id");
}

// a value as the rule compares it (tools/verified_options.py canon)
struct Canon {
  bool number = false;
  double x = 0.0;
  std::string word;
  bool operator==(const Canon& o) const { return number == o.number && (number ? x == o.x : word == o.word); }
};
Canon canon(const std::string& v) {
  Canon c;
  c.word = to_lower(trim(v));
  if (c.word == "true" || c.word == "yes" || c.word == ".true.") {
    c.number = true;
    c.x = 1.0;
  } else if (c.word == "false" || c.word == "no" || c.word == ".false.") {
    c.number = true;
    c.x = 0.0;
  } else if (!c.word.empty()) {
    char* end = nullptr;
    const double x = std::strtod(c.word.c_str(), &end);
    if (*end == '\0') {
      c.number = true;
      c.x = x;
    }
  }
  return c;
}

std::string section_of(const std::string& key) {
  const std::size_t dot = key.find('.');
  return dot == std::string::npos ? std::string() : key.substr(0, dot);
}

bool is_selector(const std::string& key) {
  for (const char* k : kComboSelectorKeys)
    if (key == k) return true;
  return false;
}

// the key's class and default when the rule looks at it (nullptr: it does not): a key row, or a key of the table's
// sections without one (a switch without a default)
const OptionKey* gated(const OptionTable& t, const std::string& key) {
  static const OptionKey unlisted{};
  if (const auto it = t.keys.find(key); it != t.keys.end()) return it->second.cls == OptionKey::kFree ? nullptr : &it->second;
  if (is_selector(key)) return nullptr;
  return std::find(t.sections.begin(), t.sections.end(), section_of(key)) != t.sections.end() ? &unlisted : nullptr;
}

std::string dom_tag(int d) {
  char tag[16];
  std::snprintf(tag, sizeof(tag), "d%02d", d);
  return tag;
}

}  // namespace

OptionTable parse_verified_options(const std::string& text, const std::string& source) {
  OptionTable t;
  std::istringstream in(text);
  std::string line;
  int n = 0;
  while (std::getline(in, line)) {
    ++n;
    if (const std::size_t hash = line.find('#'); hash != std::string::npos) line = line.substr(0, hash);
    std::istringstream ls(line);
    std::vector<std::string> f;
    for (std::string w; ls >> w;) f.push_back(w);
    if (f.empty()) continue;
    const std::string where = source + ":" + std::to_string(n);
    if (f[0] == "sections") {
      t.sections.assign(f.begin() + 1, f.end());
      continue;
    }
    if (f.size() != 4)
      throw ConfigError(where + ": a row is key <key> <class> <default> or <build> <key> <value> <case>");
    if (f[0] == "key") {
      OptionKey k;
      if (f[2] == "switch") k.cls = OptionKey::kSwitch;
      else if (f[2] == "quantity") k.cls = OptionKey::kQuantity;
      else if (f[2] == "word") k.cls = OptionKey::kWord;
      else if (f[2] == "free") k.cls = OptionKey::kFree;
      else throw ConfigError(where + ": unknown class '" + f[2] + "'");
      k.has_default = k.cls != OptionKey::kFree && f[3] != "?";
      if (k.has_default) k.def = f[3];
      t.keys[f[1]] = k;
      continue;
    }
    if (std::find(std::begin(kOptionBuilds), std::end(kOptionBuilds), f[0]) == std::end(kOptionBuilds))
      throw ConfigError(where + ": unknown build '" + f[0] + "'");
    OptionRow r;
    r.build = f[0];
    r.key = f[1];
    r.value = f[2];
    r.case_name = f[3];
    r.line = n;
    t.rows.push_back(std::move(r));
  }
  return t;
}

const OptionTable& verified_options() {
  static const OptionTable table = [] {
    if (const char* file = std::getenv("CPPWRF_VERIFIED_OPTIONS_FILE"); file && *file) {
      // a test hook: its table replaces the built-in one, so the run says so and its files carry
      // options_file_attribute()
      std::fprintf(stderr, "cppwrf: warning: CPPWRF_VERIFIED_OPTIONS_FILE=%s replaces the verified option values (a "
                   "test hook); the files carry verified_options_file in CPPWRF_UNVERIFIED_OPTIONS\n", file);
      std::ifstream f(file);
      if (!f) throw ConfigError(std::string("CPPWRF_VERIFIED_OPTIONS_FILE: cannot read ") + file);
      std::ostringstream s;
      s << f.rdbuf();
      return parse_verified_options(s.str(), file);
    }
    return parse_verified_options(kBuiltinOptions, "data/verified_options.txt");
  }();
  return table;
}

std::string options_file_attribute() {
  const char* file = std::getenv("CPPWRF_VERIFIED_OPTIONS_FILE");
  return file && *file ? "verified_options_file" : "";
}

bool option_values_equal(const std::string& a, const std::string& b) { return canon(a) == canon(b); }

bool option_rule_applies(const std::string& build) {
  if (std::find(std::begin(kOptionBuilds), std::end(kOptionBuilds), build) != std::end(kOptionBuilds)) return true;
  return build.size() > 3 && build.compare(build.size() - 3, 3, "_sp") == 0;
}

OptionEntries option_entries(const OptionTable& t, const Config& cfg) {
  OptionEntries e;
  for (const auto& [k, v] : cfg.entries())
    if (gated(t, k)) e[k] = v;
  return e;
}

std::vector<OptionMiss> option_misses(const OptionTable& t, const std::string& build,
                                      const std::vector<OptionEntries>& domains) {
  std::vector<OptionMiss> out;
  std::map<std::pair<std::string, std::string>, std::size_t> at;
  for (std::size_t d = 0; d < domains.size(); ++d)
    for (const auto& [key, raw] : domains[d]) {
      const OptionKey* k = gated(t, key);
      if (!k) continue;
      const Canon x = canon(raw);
      if (k->has_default && x == canon(k->def)) continue;
      const bool star = k->cls == OptionKey::kQuantity && k->has_default;
      bool have = false;
      for (const OptionRow& r : t.rows)
        if (lookup_build(r.build, build) && r.key == key &&
            (star ? r.value == "*" : (r.value != "*" && canon(r.value) == x))) {
          have = true;
          break;
        }
      if (have) continue;
      const std::string value = trim(raw);
      const auto it = at.find({key, value});
      if (it != at.end()) {
        out[it->second].domains.push_back(int(d) + 1);
        continue;
      }
      OptionMiss m;
      m.key = key;
      m.value = value;
      m.domains.push_back(int(d) + 1);
      // what the build's cases run: the default, then the rows' values
      std::vector<std::string> items;
      if (k->has_default) items.push_back(k->def + " (the default)");
      for (const OptionRow& r : t.rows)
        if (lookup_build(r.build, build) && r.key == key) {
          const std::string v = r.value == "*" ? "other values (" + r.case_name + ")"
                                : k->has_default && canon(r.value) == canon(k->def) ? std::string() : r.value;
          if (!v.empty() && std::find(items.begin(), items.end(), v) == items.end()) items.push_back(v);
        }
      for (const std::string& v : items) m.proven += (m.proven.empty() ? "" : ", ") + v;
      at[{key, value}] = out.size();
      out.push_back(std::move(m));
    }
  std::sort(out.begin(), out.end(), [](const OptionMiss& a, const OptionMiss& b) {
    return a.key != b.key ? a.key < b.key : a.value < b.value;
  });
  return out;
}

std::string option_misses_text(const std::vector<OptionMiss>& misses, const std::string& build, bool many_domains) {
  std::string s;
  for (const OptionMiss& m : misses) {
    s += (s.empty() ? "" : "; ") + m.key + " = " + m.value + " (";
    if (many_domains) {
      for (std::size_t i = 0; i < m.domains.size(); ++i) s += (i ? ", " : "") + dom_tag(m.domains[i]);
      s += "; ";
    }
    s += m.proven.empty() ? "no " + build + " case sets this option" : "the " + build + " cases run " + m.proven;
    s += ")";
  }
  return s;
}

std::string enforce_options(const std::vector<OptionMiss>& misses, bool allow, const std::string& build,
                            bool many_domains, const std::string& context) {
  if (misses.empty()) return "";
  const std::string what = option_misses_text(misses, build, many_domains);
  if (!allow)
    throw ConfigError(context + "this FP32 run sets option values that no suite case of the " + build +
                      " build compares with WRF real*4 (data/verified_options.txt): " + what +
                      "; use a value the build's cases run, run the FP64 build (it is not checked against this "
                      "table), or set cppwrf.allow_unverified = true (namelist.input: &cppwrf allow_unverified = "
                      ".true. /) to run it: the files then carry the values in CPPWRF_UNVERIFIED_OPTIONS");
  std::fprintf(stderr, "cppwrf: warning: %sthis FP32 run sets option values that no suite case of the %s build "
               "compares with WRF real*4: %s; run because cppwrf.allow_unverified = true is set\n", context.c_str(),
               build.c_str(), what.c_str());
  std::string a;
  for (const OptionMiss& m : misses)
    a = join_attributes(a, "option=" + build + ":" + m.key + "=" + m.value + ":unverified");
  return a;
}

}  // namespace cppwrf::io
