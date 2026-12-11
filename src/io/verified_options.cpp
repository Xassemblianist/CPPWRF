// SPDX-License-Identifier: GPL-3.0-or-later
#include "io/verified_options.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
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
  } else if (!c.word.empty() && c.word.find_first_not_of("0123456789+-.e") == std::string::npos) {
    // decimal numbers only (tools/verified_options.py canon): hex, nan, inf stay words
    char* end = nullptr;
    const double x = std::strtod(c.word.c_str(), &end);
    if (*end == '\0' && std::isfinite(x)) {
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

// a pair's value as tools/verified_options.py text(canon(v)) writes it: a whole number without a fraction, else the
// lower-case word
std::string pair_text(const std::string& v) {
  const Canon c = canon(v);
  if (c.number && c.x == std::floor(c.x) && std::fabs(c.x) < 1e15) return std::to_string((long long)c.x);
  return c.word;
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
    if (f[0] == "pair" && f.size() == 5) {
      const std::size_t e1 = f[2].find('='), e2 = f[3].find('=');
      if (std::find(std::begin(kOptionBuilds), std::end(kOptionBuilds), f[1]) == std::end(kOptionBuilds) ||
          e1 == std::string::npos || e1 == 0 || e2 == std::string::npos || e2 == 0)
        throw ConfigError(where + ": a pair row is pair <build> <key>=<value> <controller>=<value> <case>");
      t.pairs.push_back({f[1], f[2].substr(0, e1), f[2].substr(e1 + 1), f[3].substr(0, e2), f[3].substr(e2 + 1)});
      continue;
    }
    if (f[0] == "paired" && f.size() == 4) {
      const std::size_t e1 = f[1].find('='), e2 = f[2].find('=');
      if (e1 == std::string::npos || e1 == 0 || e2 == std::string::npos || e2 == 0 ||
          !(f[3] == "-" || f[3][0] == '!'))
        throw ConfigError(where + ": a paired row is paired <key>=<default> <controller>=<default> <skip>");
      OptionPaired p;
      p.key = f[1].substr(0, e1);
      p.key_def = f[1].substr(e1 + 1);
      p.controller = f[2].substr(0, e2);
      p.ctl_def = f[2].substr(e2 + 1);
      if (p.ctl_def == "?") p.ctl_def.clear();
      if (f[3] != "-") {
        std::istringstream vs(f[3].substr(1));
        for (std::string v; std::getline(vs, v, ',');) p.skip.push_back(v);
      }
      t.paired.push_back(std::move(p));
      continue;
    }
    if (f.size() != 4)
      throw ConfigError(where + ": a row is key <key> <class> <default>, nodefault <build> <key> - or <build> <key> "
                        "<value> <case>");
    if (f[0] == "key") {
      OptionKey k;
      if (f[2] == "switch") k.cls = OptionKey::kSwitch;
      else if (f[2] == "quantity") k.cls = OptionKey::kQuantity;
      else if (f[2] == "signed") k.cls = OptionKey::kSigned;
      else if (f[2] == "word") k.cls = OptionKey::kWord;
      else if (f[2] == "free") k.cls = OptionKey::kFree;
      else throw ConfigError(where + ": unknown class '" + f[2] + "'");
      k.has_default = k.cls != OptionKey::kFree && f[3] != "?";
      if (k.has_default) k.def = f[3];
      t.keys[f[1]] = k;
      continue;
    }
    if (f[0] == "acts") {
      // terms joined by & (the same number in the controller and the values field): all of them hold
      auto split = [](const std::string& x) {
        std::vector<std::string> out;
        std::istringstream ss(x);
        for (std::string w; std::getline(ss, w, '&');) out.push_back(w);
        if (!x.empty() && x.back() == '&') out.push_back("");
        return out;
      };
      const std::vector<std::string> ctls = split(f[2]), valss = split(f[3]);
      if (ctls.size() != valss.size())
        throw ConfigError(where + ": an acts row is acts <key> <controller>=<default> <values>");
      std::vector<OptionActs> terms;
      for (std::size_t i = 0; i < ctls.size(); ++i) {
        OptionActs a;
        const std::size_t eq = ctls[i].find('=');
        std::string vals = valss[i];
        a.inside = vals.empty() || vals[0] != '!';
        if (!a.inside) vals.erase(0, 1);
        if (eq == std::string::npos || eq == 0 || eq + 1 == ctls[i].size() || vals.empty())
          throw ConfigError(where + ": an acts row is acts <key> <controller>=<default> <values>");
        a.controller = ctls[i].substr(0, eq);
        a.def = ctls[i].substr(eq + 1);
        std::istringstream vs(vals);
        for (std::string v; std::getline(vs, v, ',');) a.values.push_back(v);
        terms.push_back(std::move(a));
      }
      OptionActs a = std::move(terms.front());
      a.also.assign(std::make_move_iterator(terms.begin() + 1), std::make_move_iterator(terms.end()));
      t.acts[f[1]].push_back(std::move(a));
      continue;
    }
    if (f[0] == "nodefault") {
      if (std::find(std::begin(kOptionBuilds), std::end(kOptionBuilds), f[1]) == std::end(kOptionBuilds))
        throw ConfigError(where + ": unknown build '" + f[1] + "'");
      t.nodefault.insert({f[1], f[2]});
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

void normalize_option_entries(OptionEntries& e) {
  for (const auto& [alias, key] : {std::pair<const char*, const char*>{"stoch.stoch_force_opt", "stoch.skebs"},
                                   {"stoch.stoch_vertstruc_opt", "stoch.skebs_vertstruc"}}) {
    const auto it = e.find(alias);
    if (it == e.end()) continue;
    const Canon v = canon(it->second);
    if (v.number && v.x == 1.0) {
      e.erase(it);
      e[key] = "1";
    } else if (v.number && v.x == 0.0) {
      e.erase(it);
    }
  }
  if (const auto it = e.find("phys.prec_acc_opt"); it != e.end()) {
    const auto dt_it = e.find("phys.prec_acc_dt");
    const Canon dt = canon(dt_it == e.end() ? std::string("0") : dt_it->second);
    const Canon v = canon(it->second);
    if (dt.number && v.number && v.x == (dt.x > 0 ? 1.0 : 0.0)) e.erase(it);
  }
  if (const auto it = e.find("tracers.names"); it != e.end() && trim(it->second).empty()) e.erase(it);
  // the soil layers the model runs (cases/real_physics.cpp, WRF's set_physics_rconfigs; tools/verified_options.py
  // soil_layers): the configuration's value is replaced by it
  const auto ns = e.find("phys.num_soil_layers");
  const auto ls = e.find("phys.sf_surface_physics");
  if (ns != e.end() || ls != e.end()) {
    const Canon lsm = canon(ls == e.end() ? std::string("0") : ls->second);
    const Canon given = canon(ns == e.end() ? std::string("-1") : ns->second);
    if (lsm.number) {
      const double l = lsm.x;
      const bool kept = given.number && (given.x == 6.0 || given.x == 9.0);
      const int n = l == 0.0 || l == 1.0 ? 5 : l == 3.0 ? (kept ? int(given.x) : 6) : l == 5.0 ? 10 : l == 7.0 ? 2
                    : l == 8.0 ? 3 : 4;
      e["phys.num_soil_layers"] = std::to_string(n);
    }
  }
}

namespace {
bool act_term_holds(const OptionActs& a, const OptionEntries& e) {
  const auto v = e.find(a.controller);
  const Canon x = canon(v == e.end() ? a.def : v->second);
  bool in = false;
  for (const std::string& w : a.values) in = in || canon(w) == x;
  return in == a.inside;
}
}  // namespace

bool option_acts(const OptionTable& t, const std::string& key, const OptionEntries& e) {
  const auto it = t.acts.find(key);
  if (it == t.acts.end() || it->second.empty()) return true;
  for (const OptionActs& a : it->second) {
    bool all = act_term_holds(a, e);
    for (const OptionActs& b : a.also) all = all && act_term_holds(b, e);
    if (all) return true;
  }
  return false;
}

bool option_inert(const std::string& key, const std::string& value, const OptionEntries& e) {
  // a number of the entries, or def (nan: not a number)
  auto num = [&](const char* k, double def) {
    const auto it = e.find(k);
    if (it == e.end()) return def;
    const Canon c = canon(it->second);
    return c.number ? c.x : std::nan("");
  };
  // smooth_option: the nest's smoother runs only in the feedback (cases/nest_driver.cpp; feedback's default 1)
  if (key == "domains.smooth_option") return num("domains.feedback", 1.0) == 0.0;
  if (key != "dyn.km_opt" && key != "dyn.khdif" && key != "dyn.kvdif") return false;
  const double kh = num("dyn.khdif", 0.0), kv = num("dyn.kvdif", 0.0);
  const double diff = num("dyn.diff_opt", (kh > 0 || kv > 0) ? 1.0 : 0.0);
  if (key == "dyn.km_opt") {
    const Canon km = canon(value);
    return diff == 0.0 && !(km.number && (km.x == 2.0 || km.x == 3.0 || km.x == 5.0));
  }
  // kvdif: read only by the vertical diffusion, which runs without a PBL scheme (diff_opt 1's with kvdif itself,
  // diff_opt 2's with km_opt 1's constant K)
  if (key == "dyn.kvdif")
    return diff == 0.0 || num("phys.bl_pbl_physics", 0.0) != 0.0 || !(diff == 1.0 || num("dyn.km_opt", 1.0) == 1.0);
  return diff == 0.0 || num("dyn.km_opt", 1.0) != 1.0;
}

OptionEntries option_entries(const OptionTable& t, const Config& cfg) {
  std::set<std::string> controllers;
  for (const auto& [k, rows] : t.acts)
    for (const OptionActs& a : rows) {
      controllers.insert(a.controller);
      for (const OptionActs& b : a.also) controllers.insert(b.controller);
    }
  for (const OptionPaired& p : t.paired) {
    controllers.insert(p.key);
    controllers.insert(p.controller);
  }
  OptionEntries e;
  for (const auto& [k, v] : cfg.entries())
    if (gated(t, k) || is_selector(k) || controllers.count(k)) e[k] = v;
  normalize_option_entries(e);
  return e;
}

std::vector<OptionMiss> option_misses(const OptionTable& t, const std::string& build,
                                      const std::vector<OptionEntries>& domains) {
  std::vector<OptionMiss> out;
  std::map<std::pair<std::string, std::string>, std::size_t> at;
  // the build's nodefault keys: checked in every domain, set or not
  std::vector<std::string> nodef;
  for (const auto& [b, k] : t.nodefault)
    if (b == build) nodef.push_back(k);
  for (std::size_t d = 0; d < domains.size(); ++d) {
    std::map<std::string, std::string> look(domains[d].begin(), domains[d].end());
    for (const std::string& k : nodef) {
      const OptionKey* g = gated(t, k);
      if (g && g->has_default && !look.count(k)) look[k] = g->def;
    }
    for (const auto& [key, raw] : look) {
      const OptionKey* k = gated(t, key);
      if (!k) continue;
      if (option_inert(key, raw, domains[d])) continue;
      const Canon x = canon(raw);
      const bool at_default = k->has_default && x == canon(k->def);
      if (at_default && (!t.nodefault.count({build, key}) || !option_acts(t, key, domains[d]))) continue;
      const bool quantity = (k->cls == OptionKey::kQuantity || k->cls == OptionKey::kSigned) && k->has_default;
      const std::string star = k->cls == OptionKey::kSigned && x.number && x.x < 0 ? "-*" : "*";
      bool have = false;
      if (!at_default)
        for (const OptionRow& r : t.rows)
          if (lookup_build(r.build, build) && r.key == key &&
              (quantity ? r.value == star : (r.value != "*" && r.value != "-*" && canon(r.value) == x))) {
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
      // what the build's cases run: the default (but a nodefault key's), then the rows' values
      std::vector<std::string> items;
      if (k->has_default && !t.nodefault.count({build, key})) items.push_back(k->def + " (the default)");
      for (const OptionRow& r : t.rows)
        if (lookup_build(r.build, build) && r.key == key) {
          const std::string v = r.value == "*"    ? (k->cls == OptionKey::kSigned ? "values above 0 (" : "other values (") +
                                                     r.case_name + ")"
                                : r.value == "-*" ? "values below 0 (" + r.case_name + ")"
                                : k->has_default && canon(r.value) == canon(k->def) ? std::string() : r.value;
          if (!v.empty() && std::find(items.begin(), items.end(), v) == items.end()) items.push_back(v);
        }
      for (const std::string& v : items) m.proven += (m.proven.empty() ? "" : ", ") + v;
      at[{key, value}] = out.size();
      out.push_back(std::move(m));
    }
  }
  // the pairs (tools/verified_options.py pair_misses)
  for (std::size_t d = 0; d < domains.size(); ++d) {
    const OptionEntries& e = domains[d];
    auto val = [&](const std::string& k, const std::string& def) {
      const auto it = e.find(k);
      return it == e.end() ? def : it->second;
    };
    for (const OptionPaired& p : t.paired) {
      const std::string cv = val(p.controller, p.ctl_def), kv = val(p.key, p.key_def);
      bool skip = false;
      for (const std::string& s : p.skip) skip = skip || canon(s) == canon(cv);
      if (skip) continue;
      bool have = false;
      std::vector<std::string> ran;  // the key's values of the build's pair rows with this controller value
      for (const OptionPair& r : t.pairs)
        if (lookup_build(r.build, build) && r.key == p.key && r.controller == p.controller &&
            canon(r.ctl_value) == canon(cv)) {
          have = have || canon(r.value) == canon(kv);
          if (std::find(ran.begin(), ran.end(), r.value) == ran.end()) ran.push_back(r.value);
        }
      if (have) continue;
      const std::string value = pair_text(kv) + "," + p.controller + "=" + pair_text(cv);
      const auto it = at.find({p.key, value});
      if (it != at.end()) {
        if (std::find(out[it->second].domains.begin(), out[it->second].domains.end(), int(d) + 1) ==
            out[it->second].domains.end())
          out[it->second].domains.push_back(int(d) + 1);
        continue;
      }
      OptionMiss m;
      m.key = p.key;
      m.value = value;
      m.domains.push_back(int(d) + 1);
      for (const std::string& v : ran) m.proven += (m.proven.empty() ? "" : ", ") + v;
      if (!m.proven.empty()) m.proven += " with " + p.controller + " = " + pair_text(cv);
      at[{p.key, value}] = out.size();
      out.push_back(std::move(m));
    }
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
