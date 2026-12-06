#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The verified option values of the FP32 builds (data/verified_options.txt): the secondary options (every option of
a run besides the ten physics selectors of data/verified_combos.txt) and the values of each that a suite case
(tests/verify/cases) of the build runs against WRF real*4, and the rule that src/io/verified_options.cpp applies to a
run of an FP32 build (the same rule as option_misses below; docs/USER_GUIDE.md "Verified combinations").

  verified_options.py             rewrite data/verified_options.txt from the cases and the model's sources
  verified_options.py --check     exit 1 when data/verified_options.txt differs (ctest verified_options_current)
  verified_options.py --print     print the table
  verified_options.py --unproven  print the option values that an FP64 suite case runs and no case of an FP32 build
                                  does (what the rule refuses there), per build

The table has two kinds of rows.

  key <key> <class> <default>     an option the rule looks at, from the model's sources (src/: the readers of the
                                  configuration, Config::get_int / get_bool / get_double and their local helpers)
    class    switch    an integer or logical option: each value is proven by itself
             quantity  a real-valued option (and the integer magnitudes of INT_QUANTITIES: counts, intervals, levels):
                       proven away from its default when a case of the build runs it away from its default
             word      a name (run.case): each value is proven by itself
    default  the value the model takes without the key (always accepted), or ? when the sources give no single
             literal (then only the values of the rows below are accepted)
  <build> <key> <value> <case>    a value a suite run of the build has: build cpu_sp, cuda_sp_id (FP32 identity) or
                                  cuda_fast (the fast CUDA FP32 build's tolerance cases); value * for a quantity
                                  away from its default; case the first suite case (in the cases' order) with it

The rule, for a run of an FP32 build (the FP64 builds are not looked at): in each domain's configuration (d01: the
run's; a nest: the run's with its [d0N] entries, as src/cases/nest_driver.cpp parse_nest_specs builds it), every key
of the sections GATED_SECTIONS and of EXTRA_KEYS that is set must
  - equal the key's default, or
  - have a row of the build (cuda_fast: also cuda_sp_id's) with the same value (a quantity with a default: a * row).
A key the table does not list (the sources read it in a way the scan does not see) is a switch without a default. Keys
that are no options (FREE_KEYS: paths, internal keys) and text or list values are not looked at.
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
TABLE = os.path.join(REPO, "data", "verified_options.txt")
sys.path.insert(0, HERE)
import verified_combos as vc  # noqa: E402

# the builds the rule applies to (the model: every build whose real is float) and the rows each is checked against
BUILDS = ("cpu_sp", "cuda_sp_id", "cuda_fast")
LOOKUP = {"cpu_sp": ("cpu_sp",), "cuda_sp_id": ("cuda_sp_id",), "cuda_fast": ("cuda_fast", "cuda_sp_id")}
# every key of these sections is an option of the rule (but the selectors, FREE_KEYS, and text / list values)
GATED_SECTIONS = ("phys", "dyn", "fdda", "stoch", "diags")
# and these keys of other sections: the case (an idealised case is its own initialisation and boundary code), the
# nest feedback and its smoother (per domain: [d0N] feedback / smooth_option), the options of the time step
EXTRA_KEYS = ("run.case", "domains.feedback", "domains.smooth_option", "time.time_step_sound",
              "time.step_to_output_time", "time.adaptation_domain", "time.target_cfl", "time.target_hcfl",
              "time.max_step_increase_pct", "time.max_time_step", "time.min_time_step", "time.starting_time_step",
              "time.max_time_step_den", "time.min_time_step_den", "time.starting_time_step_den")
SELECTOR_KEYS = tuple(f"phys.{k}" for _, k in vc.SELECTORS)
# keys of the gated sections that are no options: the keys parse_nest_specs writes into a nest's configuration
FREE_KEYS = ("fdda.obs_grid_id", "fdda.obs_levidn", "fdda.obs_parent_grid_ratio", "fdda.obs_twindo_cg")
# integer options whose value is a magnitude (a count, an interval, a level, a seed), not a choice of code: a quantity
INT_QUANTITIES = (r"time\..*", r"phys\.lagday", r"phys\.ocean_levels", r"phys\.auxhist3_interval",
                  r"phys\.nwp_history_interval", r"fdda\.s?gfdda_interval_m", r"fdda\.s?gfdda_end_h",
                  r"fdda\.d?k_zfac_(uv|t|ph|q)", r"fdda\.[xy]wavenum", r"fdda\.ktrop", r"fdda\.max_obs", r"fdda\.obs_prt_freq", r"fdda\.obs_ionf",
                  r"stoch\.nens", r"stoch\.iseed_.*", r"stoch\.[kl](min|max)forc[ht]")
# real-valued options whose value chooses code: each value proven by itself
EXACT_REALS = ("phys.bl_mynn_closure",)
WORD_KEYS = ("run.case",)
# options the sources read through a table of key names, where the scan sees no reader: (pattern, class, default).
# src/cases/real_physics.cpp, observation nudging: the full / ramp heights of the regimes 1, 2, 4
# (`gd(vk[r][v][0], r == 2 ? -5000 : 50)`, `gd(vk[r][v][1], 50)`)
TABLE_READ_KEYS = ((r"fdda\.obs_nudgezfullr4_(uv|t|q)", "quantity", -5000.0),
                   (r"fdda\.obs_nudgez(full|ramp)r[124]_(uv|t|q)", "quantity", 50.0))
# the model's readers of a configuration key: Config's and the local helpers of src/cases (gi, gd, gf, sw, stepc)
READERS = {"get_int": "int", "gi": "int", "sw": "int", "get_bool": "bool", "get_double": "real", "gd": "real",
           "gf": "real", "get_string": "text", "get_double_list": "list", "stepc": "text"}
HEADER = """\
# The verified option values of CPPWRF's FP32 builds: generated by tools/verified_options.py from the suite cases
# (tests/verify/cases) and the model's sources (src/): do not edit by hand (ctest verified_options_current fails when
# it is stale).
#
# key <key> <class> <default>    an option the rule looks at (every option besides the ten physics selectors of
#                                data/verified_combos.txt): class switch (each value proven by itself), quantity (a
#                                real value or an integer magnitude: proven away from its default as a whole) or word;
#                                default: the model's value without the key, ? when the sources give no single one
# <build> <key> <value> <case>   a value a suite run of the build has, compared with WRF real*4 (cuda_fast: the fast
#                                CUDA FP32 build's tolerance cases); * = a quantity away from its default; case: the
#                                first suite case with it
# sections <section> ...         the sections whose every key is an option of the rule (key rows: the ones the
#                                sources' readers name, and the options of other sections)
#
# A run of an FP32 build (cpu_sp, cuda_sp_id, cuda_fast: also checked against cuda_sp_id's rows) is verified in its
# options when every listed key that a domain's configuration sets has the key's default or a value with a row of the
# build (src/io/verified_options.cpp; docs/USER_GUIDE.md "Verified combinations"). A key of the sections without a
# key row is a switch without a default. Otherwise the model stops unless
# cppwrf.allow_unverified = true (then it runs, and its files carry the values in CPPWRF_UNVERIFIED_OPTIONS). The FP64
# builds are not checked against this table.
"""


# ---------------------------------------------------------------------------------------------------------------
# values
# ---------------------------------------------------------------------------------------------------------------

def canon(v):
    """A value as the rule compares it: a number (true / yes = 1, false / no = 0) or a lower-case word."""
    t = str(v).strip().lower()
    if t in ("true", "yes", ".true."):
        return 1.0
    if t in ("false", "no", ".false."):
        return 0.0
    try:
        return float(t)
    except ValueError:
        return t


def text(x):
    """canon's value as the table writes it (a whole number without a fraction)."""
    if isinstance(x, float):
        return str(int(x)) if x == int(x) and abs(x) < 1e15 else repr(x)
    return x


# ---------------------------------------------------------------------------------------------------------------
# the keys: the model's sources
# ---------------------------------------------------------------------------------------------------------------

_READ = re.compile(r'\b(' + "|".join(READERS) + r')\s*\(\s*"([a-z0-9_]+\.[A-Za-z0-9_]+)"\s*'
                   r'(?:,\s*((?:[^()"]|\([^()]*\)|"[^"]*")*?)\s*)?\)')
_NUMBER = re.compile(r'[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?')
_MEMBER = re.compile(r'[A-Za-z_]\w*\.([A-Za-z_]\w*)')


def _sources(headers=False):
    out = []
    for root, _, files in sorted(os.walk(os.path.join(REPO, "src"))):
        for f in sorted(files):
            if f.endswith((".hpp", ".h") if headers else (".cpp", ".hpp", ".cu", ".h")):
                with open(os.path.join(root, f), encoding="utf-8") as fh:
                    # (headers: without their // comments, which name options and values in prose)
                    out.append(re.sub(r'//[^\n]*', '', fh.read()) if headers else fh.read())
    return out


def _literal(expr, sources):
    """The value of a default written in the sources: a number, true / false, or a struct member (nm.dveg) whose
    declarations in src/'s headers (sources) give one literal initialiser (`int dveg = 4;`). None: no single literal."""
    e = expr.strip()
    e = re.sub(r'^(?:real|Real|double|float|int)\((.*)\)$', r'\1', e).strip()
    if e in ("true", "false"):
        return canon(e)
    m = _NUMBER.fullmatch(e[:-1] if e.endswith(("f", "F")) and not e.lower().startswith("0x") else e)
    if m:
        return float(m[0])
    m = _MEMBER.fullmatch(e)
    if m:  # a declarator of a member list in a header: `int a = 1, member = 4;`
        decl = re.compile(r'(?<![\w.>])' + re.escape(m[1]) + r'\s*=\s*([^,;{}()]+?)\s*[,;]')
        vals = {_literal(d, ()) for s in sources for d in decl.findall(s)}
        if len(vals) == 1 and None not in vals:
            return vals.pop()
    return None


def scan_keys():
    """{key: (class, default or None)} of the options the rule looks at, from the model's sources."""
    sources, headers = _sources(), _sources(headers=True)
    reads = {}
    for s in sources:
        for m in _READ.finditer(s):
            reads.setdefault(m[2], []).append((READERS[m[1]], "0" if m[1] == "sw" else m[3]))
    keys = {}
    for key, rd in sorted(reads.items()):
        sec = key.split(".", 1)[0]
        if not (sec in GATED_SECTIONS or key in EXTRA_KEYS) or key in SELECTOR_KEYS or key in FREE_KEYS:
            continue
        kinds = {k for k, _ in rd}
        if key in WORD_KEYS:
            keys[key] = ("word", None)
            continue
        if kinds & {"list"} or not kinds & {"int", "bool", "real"}:
            continue  # a list or a text (a path, a file): no option value
        if "real" in kinds:
            cls = "switch" if key in EXACT_REALS else "quantity"
        else:
            cls = "quantity" if any(re.fullmatch(p, key) for p in INT_QUANTITIES) else "switch"
        # the default: the one literal of every read that gives a default (a read without one follows a has())
        defs = {_literal(d, headers) for k, d in rd if d is not None and k in ("int", "bool", "real")}
        keys[key] = (cls, defs.pop() if len(defs) == 1 and None not in defs else None)
    # the keys read through a table: every "section.key" literal of the sources that a pattern names
    for key in sorted({k for s in sources for k in re.findall(r'"([a-z0-9_]+\.[A-Za-z0-9_]+)"', s)} - set(keys)):
        for pat, cls, default in TABLE_READ_KEYS:
            if re.fullmatch(pat, key):
                keys[key] = (cls, default)
                break
    return keys


# ---------------------------------------------------------------------------------------------------------------
# a run's domains (src/cases/nest_driver.cpp parse_nest_specs) and the rule (src/io/verified_options.cpp)
# ---------------------------------------------------------------------------------------------------------------

_DOM_KEY = re.compile(r'(?:d(\d\d)\.|domains\.d(\d\d)_)(.+)')
# [d0N] entries that are the nest's geometry, files and steps (parse_nest_specs map_key): no option of the rule
_STRUCT = ("config", "parent_id", "i_parent_start", "j_parent_start", "parent_grid_ratio", "parent_time_step_ratio",
           "blend_width", "fine_input_stream", "corral_dist", "vortex_interval", "max_vortex_speed", "time_to_move",
           "spec_bdy_width", "wrfinput", "wrfbdy", "dir", "bdy_interval", "nested", "e_we", "e_sn", "e_vert",
           "wrflowinp", "wrffdda", "wrfsfdda", "dt", "out_interval", "diag_interval", "format", "out_dir",
           "restart_interval", "nx", "ny", "nz", "dx", "dy")


def domain_configs(cfg):
    """Each domain's option entries {key: value}, d01 first: the run's keys of the gated sections and EXTRA_KEYS; a
    nest's [d0N] (or domains.d0N_*) entries over them (phys_x -> phys.x, time_x -> time.x, fdda_x -> fdda.x,
    section.key as it is, time_step_sound -> time., feedback / smooth_option -> domains., any other -> dyn.x)."""
    n = vc._int(cfg.get("domains.max_dom", 1), "domains.max_dom")
    base = {k: v for k, v in cfg.items()
            if k.split(".", 1)[0] in GATED_SECTIONS or (k in EXTRA_KEYS and not k.startswith("domains."))}
    out = []
    for d in range(1, n + 1):
        c = dict(base)
        if d > 1:
            tag = f"{d:02d}"
            # a nest's feedback and smoother: its own entry, else the run's [domains] one
            for k in ("feedback", "smooth_option"):
                if f"domains.{k}" in cfg:
                    c[f"domains.{k}"] = cfg[f"domains.{k}"]
            # (Config's keys in sorted order: a [d0N] entry is applied before a domains.d0N_ one, which then holds)
            for k in sorted(cfg):
                m = _DOM_KEY.fullmatch(k)
                if not m or (m[1] or m[2]) != tag:
                    continue
                sub, v = m[3], cfg[k]
                if sub in ("feedback", "smooth_option"):
                    # parse_nest_specs get_int_dom: [d0N] first, then domains.d0N_
                    if m[1] or f"d{tag}.{sub}" not in cfg:
                        c[f"domains.{sub}"] = v
                elif sub in _STRUCT:
                    continue
                elif sub == "time_step_sound":
                    c["time.time_step_sound"] = v
                elif sub.startswith(("phys_", "time_", "fdda_")):
                    c[f"{sub[:4]}.{sub[5:]}"] = v
                elif "." in sub:
                    c[sub] = v
                else:
                    c[f"dyn.{sub}"] = v
            c = {k: v for k, v in c.items()
                 if k.split(".", 1)[0] in GATED_SECTIONS or k in EXTRA_KEYS}
        out.append(c)
    return out


def gated(key, keys):
    """The key's (class, default) when the rule looks at it, else None."""
    if key in keys:
        return keys[key]
    if key.split(".", 1)[0] in GATED_SECTIONS and key not in SELECTOR_KEYS and key not in FREE_KEYS:
        return None if key in _UNGATED else ("switch", None)
    return None


_UNGATED = set()  # keys of the gated sections that the sources read as text or lists (set by load / scan)


def proven_value(key, value, keys):
    """The table value of a run's entry: None when it is the key's default or the key is no option of the rule; * for
    a quantity (with a default) away from it; else the value."""
    g = gated(key, keys)
    if g is None:
        return None
    cls, default = g
    x = canon(value)
    if default is not None and x == default:
        return None
    if cls == "quantity" and default is not None:
        return "*"
    return x


def option_misses(table, build, domains):
    """The rule: [(key, value text, [domain numbers])] of the entries of a run's domains (domain_configs) that the
    build has no row for; [] when the run's options are verified. table: (keys, rows) of load_table / build_table."""
    keys, rows = table
    have = {(k, v) for b, k, v, _ in rows if b in LOOKUP.get(build, (build,))}
    miss = {}
    for d, c in enumerate(domains, 1):
        for k in sorted(c):
            v = proven_value(k, c[k], keys)
            if v is not None and (k, v) not in have:
                miss.setdefault((k, str(c[k]).strip()), []).append(d)
    return [(k, v, ds) for (k, v), ds in sorted(miss.items())]


def applies(build):
    """The builds the model applies the rule in: the FP32 ones."""
    return build in BUILDS or build.endswith("_sp")


# ---------------------------------------------------------------------------------------------------------------
# the table
# ---------------------------------------------------------------------------------------------------------------

def _free_keys():
    sources = _sources()
    kinds = {}
    for s in sources:
        for m in _READ.finditer(s):
            kinds.setdefault(m[2], set()).add(READERS[m[1]])
    return {k for k, v in kinds.items() if k.split(".", 1)[0] in GATED_SECTIONS and
            (v & {"list"} or not v & {"int", "bool", "real"}) and k not in WORD_KEYS} | set(FREE_KEYS)


def build_table():
    """(keys, rows, free): the key rows of the sources and the rows of the suite's FP32 runs."""
    keys = scan_keys()
    free = _free_keys()
    _UNGATED.clear()
    _UNGATED.update(free)
    legs, missing = vc.suite_legs()
    if missing:
        raise SystemExit("drop-in cases without DROPIN_LIKE (tests/verify/cases): " + ", ".join(missing))
    seen, rows = set(), []
    for build, name, cfg_path, sets, _ in legs:
        if build not in BUILDS:
            continue
        cfg = vc.configuration(cfg_path, [s.replace("${CPPWRF_SCRATCH:-/nonexistent}", "/nonexistent") for s in sets])
        for c in domain_configs(cfg):
            for k in sorted(c):
                v = proven_value(k, c[k], keys)
                if v is not None and (build, k, v) not in seen:
                    seen.add((build, k, v))
                    rows.append((build, k, v, name))
    order = {b: i for i, b in enumerate(BUILDS)}
    rows.sort(key=lambda r: (order[r[0]], r[1], (isinstance(r[2], str), r[2])))
    return keys, rows, free


def render(keys, rows, free):
    out = [HEADER]
    w = max(len(k) for k in list(keys) + [r[1] for r in rows] + list(free))
    out.append(f"\nsections {' '.join(GATED_SECTIONS)}")
    out.append(f"\n# keys: {len(keys)} options")
    for k, (cls, d) in sorted(keys.items()):
        out.append(f"key {k:<{w}} {cls:<8} {'?' if d is None else text(d)}")
    out.append(f"\n# free: {len(free)} keys of the sections that are no option values (paths, file names, level lists, "
               "the keys the model writes into a nest's configuration)")
    for k in sorted(free):
        out.append(f"key {k:<{w}} free     -")
    cur = None
    for b, k, v, name in rows:
        if b != cur:
            out.append(f"\n# {b}: {sum(1 for r in rows if r[0] == b)} rows")
            cur = b
        out.append(f"{b:<10} {k:<{w}} {text(v):<12} {name}")
    return "\n".join(out) + "\n"


def parse_table(txt, source="data/verified_options.txt"):
    """(keys, rows) of a table text; the free keys go to the rule's set of keys it does not look at."""
    keys, rows, free = {}, [], set()
    for n, line in enumerate(txt.splitlines(), 1):
        f = line.split("#", 1)[0].split()
        if not f:
            continue
        if f[0] == "sections":
            if tuple(f[1:]) != GATED_SECTIONS:
                raise ValueError(f"{source}:{n}: the sections are {' '.join(GATED_SECTIONS)}")
            continue
        if len(f) != 4:
            raise ValueError(f"{source}:{n}: a row is key <key> <class> <default> or <build> <key> <value> <case>")
        if f[0] == "key":
            if f[2] == "free":
                free.add(f[1])
            elif f[2] in ("switch", "quantity", "word"):
                keys[f[1]] = (f[2], None if f[3] == "?" else canon(f[3]))
            else:
                raise ValueError(f"{source}:{n}: unknown class '{f[2]}'")
        elif f[0] in BUILDS:
            rows.append((f[0], f[1], "*" if f[2] == "*" else canon(f[2]), f[3]))
        else:
            raise ValueError(f"{source}:{n}: unknown build '{f[0]}'")
    _UNGATED.clear()
    _UNGATED.update(free)
    return keys, rows


def load_table():
    with open(TABLE, encoding="utf-8") as f:
        return parse_table(f.read())


def unproven():
    """{build: [(key, value text, first FP64 case)]}: the option values an FP64 suite run has that the rule refuses
    in the build."""
    keys, rows, _ = build_table()
    legs, _ = vc.suite_legs()
    out = {}
    for b in BUILDS:
        have = {(k, v) for bb, k, v, _ in rows if bb in LOOKUP[b]}
        seen = {}
        for build, name, cfg_path, sets, _ in legs:
            if build not in ("cpu_dp", "cuda_dp"):
                continue
            cfg = vc.configuration(cfg_path, [s.replace("${CPPWRF_SCRATCH:-/nonexistent}", "/nonexistent") for s in sets])
            for c in domain_configs(cfg):
                for k in sorted(c):
                    v = proven_value(k, c[k], keys)
                    if v is not None and (k, v) not in have:
                        seen.setdefault((k, text(v)), name)
        out[b] = [(k, v, n) for (k, v), n in sorted(seen.items())]
    return out


def main(argv):
    if "--unproven" in argv:
        for b, items in unproven().items():
            print(f"# {b}: {len(items)} option values of the FP64 cases without a case of the build")
            for k, v, n in items:
                print(f"{b:<10} {k} = {v}   ({n})")
        return 0
    new = render(*build_table())
    if "--print" in argv:
        sys.stdout.write(new)
        return 0
    if "--check" in argv:
        cur = open(TABLE, encoding="utf-8").read() if os.path.exists(TABLE) else ""
        if cur != new:
            sys.stderr.write("data/verified_options.txt is out of date with tests/verify/cases or src/: run "
                             "tools/verified_options.py\n")
            return 1
        print("data/verified_options.txt: current")
        return 0
    with open(TABLE, "w", encoding="utf-8") as f:
        f.write(new)
    print(f"wrote {TABLE}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
