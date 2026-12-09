# SPDX-License-Identifier: GPL-3.0-or-later
"""cppwrf-check --suggest: the smallest sets of namelist edits that turn a WRF namelist.input into a run that a CPPWRF
build verifies (data/verified_combos.txt; FP32 builds also data/verified_options.txt).

The search (docs/TOOLS.md "cppwrf-check --suggest"):
  1. the namelist is translated as cppwrf-check translates it (tools/wrf2cppwrf.py; restart = .true. resumes) and its
     run's features and per-domain physics selectors are read the way the model reads them (verified_combos.py);
     options the translator refuses (other than the selectors) are set to a value it ports (_repair);
  2. feature sets: the run's features with any of dfi, adaptive, moving, restart, nest dropped (each by one namelist
     edit; decomposed is no namelist option and stays); each set must be a subset of one row of the build (rule 3);
  3. the candidate selector tuples of a domain are the domains of the table's rows (rule 1: the schemes have run
     together) whose every scheme has run in the build with each feature of the set (rule 2); the domains combine
     under WRF's rules between domains (share/module_check_a_mundo.F: EQUAL_ON_ALL, EQUAL_OR_ZERO); urban, ocean and
     lake models are never switched on (NEEDS_INPUT);
  4. every candidate becomes namelist edits (the selectors per domain, the feature switches), is translated again and
     checked with the build's rules; for an FP32 build the option values without a real*4 case are then set to WRF's
     default or to a value a case of the build runs (data/verified_options.txt), and the result is checked again;
  5. the candidates that pass are ranked by cost (edit_cost: physics selectors cost more than feature switches, which
     cost more than secondary options; then the number of edits); a candidate with the edits of one found already
     and more is left out.
Nothing here runs the model. A suggested value is always one a suite case of the build runs (a row of the tables) and
one the translator ports (the edited namelist translates without an error). The edited run is a different
configuration from the user's: the suite cases verify it, not the original physics."""
import copy
import itertools
import re
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

from . import namelist as nlm

# the namelist names of the ten selectors (verified_combos.SELECTORS order) and the cost of changing one on a domain:
# the schemes that shape the run most cost most
SELECTOR_COST = {"mp_physics": 10, "cu_physics": 10, "bl_pbl_physics": 10, "sf_surface_physics": 10,
                 "ra_lw_physics": 8, "ra_sw_physics": 8, "sf_sfclay_physics": 6, "sf_urban_physics": 6,
                 "sf_ocean_physics": 4, "sf_lake_physics": 4}
# a feature the namelist switches off by one edit: (cost, group, key, value, what the edit means)
FEATURE_EDITS = {
    "dfi": (6, "dfi_control", "dfi_opt", 0, "no digital filter initialization"),
    "adaptive": (4, "domains", "use_adaptive_time_step", False, "a fixed time step"),
    "moving": (15, "domains", "num_moves", 0, "no prescribed nest moves"),
    "restart": (40, "time_control", "restart", False, "a cold start instead of resuming from wrfrst files"),
    "nest": (60, "domains", "max_dom", 1, "the outer domain only"),
}
# switching a scheme off costs this much more than switching it to another verified scheme
OFF_COST = 5
# switching a scheme on that the namelist has off costs this much more (physics the user did not choose)
ON_COST = 3
# schemes that need input fields of their own (urban land use and parameters, ocean or lake data): never switched on
NEEDS_INPUT = ("sf_urban_physics", "sf_ocean_physics", "sf_lake_physics")
# the cost of a secondary option (an FP32 build's option values) by its configuration section
OPTION_COST = {"diags": 1, "time": 1, "domains": 2, "fdda": 2, "stoch": 2, "phys": 3, "dyn": 3, "run": 5}
# configuration keys that a WRF alias sets (tools/verified_options.py normalize)
ALIASES = {"skebs": ("stoch_force_opt",), "skebs_vertstruc": ("stoch_vertstruc_opt",)}
COMBOS_PER_SET = 80     # domain combinations per feature set
MAX_EVALUATIONS = 400   # candidate namelists translated and checked


@dataclass
class Edit:
    group: str
    key: str
    domain: Optional[int]  # 1-based; None: a single value for the run
    old: Any
    new: Any
    kind: str  # physics, feature or option
    cost: int
    note: str = ""
    ckey: str = ""  # an option edit: the configuration key whose value it sets

    def text(self) -> str:
        where = f" d{self.domain:02d}" if self.domain else ""
        note = f"   ({self.note})" if self.note else ""
        return f"&{self.group} {self.key}{where}: {nlm._fortran(self.old)} -> {nlm._fortran(self.new)}{note}"

    def as_dict(self) -> Dict[str, Any]:
        return {"group": self.group, "key": self.key, "domain": self.domain, "old": self.old, "new": self.new,
                "kind": self.kind, "cost": self.cost, "note": self.note}


@dataclass
class State:
    """A namelist checked for a build: the translator's errors, the run's features and selector tuples, the
    combination verdict (None: verified) and the FP32 option values without a case ([] when verified or not
    applied)."""
    errors: List[str]
    features: frozenset = frozenset()
    domains: List[Tuple[int, ...]] = field(default_factory=list)
    verdict: Any = None
    misses: List[Tuple[str, str, List[int]]] = field(default_factory=list)
    option_domains: List[Dict[str, str]] = field(default_factory=list)

    @property
    def verified(self) -> bool:
        return not self.errors and self.verdict is None and not self.misses


@dataclass
class Suggestion:
    edits: List[Edit]
    namelist: Dict[str, Dict[str, List[Any]]]
    state: State
    evidence: List[str]

    @property
    def cost(self) -> int:
        return edit_cost(self.edits)


def edit_cost(edits: Sequence[Edit]) -> int:
    """The cost of a set of edits: a key set to one new value costs its weight once, plus 1 for each further domain
    with the same edit; switching a scheme off (a selector to 0) costs OFF_COST more."""
    out = 0
    for (g, k, new), es in itertools.groupby(sorted(edits, key=lambda e: (e.group, e.key, repr(e.new))),
                                             key=lambda e: (e.group, e.key, repr(e.new))):
        es = list(es)
        out += es[0].cost + len(es) - 1
        if es[0].kind == "physics" and es[0].new == 0:
            out += OFF_COST
        elif es[0].kind == "physics" and es[0].old == 0:
            out += ON_COST
    return out


@dataclass
class Result:
    build: str
    original: State
    suggestions: List[Suggestion]
    message: str = ""


class Tables:
    """The translator's modules and tables (tools/verified_combos.py, tools/verified_options.py)."""

    def __init__(self):
        t = nlm.translator()
        self.t, self.vc, self.vo = t, t._vc, t._vo
        self.combos = t.VERIFIED_COMBOS
        self.options = t.VERIFIED_OPTIONS
        if self.vc is None or not self.combos:
            raise RuntimeError("this installation has no data/verified_combos.txt (tools/verified_combos.py)")
        self.selectors = [k for _, k in self.vc.SELECTORS]


_IDENT = re.compile(r"[a-z0-9_]+")


def ini_errors(ini: str) -> List[str]:
    """The lines of a translated configuration that the model's reader refuses (src/io/config.cpp: a section or a
    key is lower-case letters, digits and _)."""
    out, sec = [], ""
    for line in ini.splitlines():
        t = re.split(r"[#;]", line, maxsplit=1)[0].strip()
        if not t:
            continue
        if t.startswith("["):
            sec = t[1:-1].strip()
            if not _IDENT.fullmatch(sec):
                out.append(f"the model's configuration reader refuses the section [{sec}] of the translation")
            continue
        k = t.partition("=")[0].strip()
        if not _IDENT.fullmatch(k):
            out.append(f"the model's configuration reader refuses [{sec}] {k} of the translation (src/io/config.cpp: "
                       "a key is lower-case letters, digits and _)")
    return out


def _flat(sections: Dict[str, Any], lists: bool) -> Dict[str, str]:
    return {f"{sec}.{k}": (str(v).lower() if isinstance(v, bool) else str(v))
            for sec, kv in sections.items() if isinstance(kv, dict) for k, v in kv.items()
            if lists or not isinstance(v, (list, tuple, dict))}


# what the translator only warns about but the model refuses without &cppwrf allow_unverified: an option below the
# verified tier (check_option_tiers), and in the FP32 builds another microphysics' radar reflectivity
_TIER_REFUSAL = "CPPWRF stops on it unless &cppwrf allow_unverified = .true."
_FP32_REFUSAL = ("in the FP32 build unverified", "stops unless [cppwrf] allow_unverified")


def _strict(nml):
    """A copy of the namelist without &cppwrf allow_unverified: a suggestion must be what the model runs without it
    (the translator turns some refusals into warnings with it: the restart timers, IEVA's km_opt)."""
    n = copy.deepcopy(nml)
    grp = n.get("cppwrf")
    if isinstance(grp, dict) and "allow_unverified" in grp:
        del grp["allow_unverified"]
        if not grp:
            del n["cppwrf"]
    return n


def evaluate(tb: Tables, nml, path: str, build: str, decomposed: bool = False,
             vortex_following: bool = False) -> State:
    """The namelist as cppwrf-check reads it (restart = .true.: resumed), checked with the build's rules as the model
    applies them without &cppwrf allow_unverified (_strict): the translator's errors, its warnings of what the model
    refuses without the switch (_TIER_REFUSAL, _FP32_REFUSAL in an FP32 build), a decomposed run's refusals
    (namelist.decomposed_errors), the verified combinations and, in an FP32 build, the option values with the run's
    composition (tools/verified_options.py PAIRED)."""
    restart = bool(nlm.get(nml, "time_control", "restart", False))
    tr = nlm.translate(_strict(nml), namelist_path=path, output_format="wrfout",
                       vortex_following=vortex_following, resuming=restart)
    errors = list(tr.errors) + ([e for e in nlm.restart_errors(nml) if e not in tr.errors] if restart else [])
    if not errors:
        fp32 = tb.vo is not None and tb.vo.applies(build)
        errors = [w for w in tr.warnings if _TIER_REFUSAL in w or (fp32 and all(x in w for x in _FP32_REFUSAL))]
        if decomposed:
            errors += nlm.decomposed_errors(nml)
    if not errors:
        errors = ini_errors(tr.ini)
    flat = _flat(tr.sections or {}, True)
    if restart:
        flat["run.restart_file"] = "wrfrst_d01"
    try:
        feats = set(tb.vc.run_features(flat))
        doms = tb.vc.domain_tuples(flat)
    except (ValueError, KeyError, TypeError) as e:
        return State(errors or [str(e)])
    if decomposed:
        feats.add("decomposed")
    feats = frozenset(feats)
    if errors:  # (the features and the selectors as translated: the search replaces unported selector values)
        return State(errors, feats, doms)
    try:
        layout = tb.vc.nest_layout(flat) if "nest" in feats else None
    except ValueError as e:
        return State([str(e)])
    verdict = tb.vc.combination_verdict(tb.combos, build, feats, doms, layout)
    misses, odoms = [], []
    if tb.vo is not None and tb.options is not None and tb.vo.applies(build):
        try:
            odoms = tb.vo.domain_configs(_flat(tr.sections, False), features=feats)
        except ValueError as e:
            return State([str(e)])
        misses = tb.vo.option_misses(tb.options, build, odoms)
    return State([], feats, doms, verdict, misses, odoms)


# ---------------------------------------------------------------------------------------------------------------
# namelist edits

def _max_dom(nml) -> int:
    v = nlm.get(nml, "domains", "max_dom", 1)
    return v if isinstance(v, int) and not isinstance(v, bool) and v > 0 else 1


def _dims(tb: Tables, key: str) -> str:
    reg = tb.t.REGISTRY_DEFAULTS.get(key)
    return reg[2] if reg else "max_domains"


def apply_edits(tb: Tables, nml, edits: Sequence[Edit]):
    """A copy of the namelist with the edits (a per-domain key: its list filled to max_dom with the values the
    translator takes for the missing entries, the first one)."""
    out = copy.deepcopy(nml)
    n = max(_max_dom(nml), 1)
    for e in edits:
        grp = out.setdefault(e.group, {})
        if e.domain is None:
            vals = list(grp.get(e.key, []))
            grp[e.key] = [e.new] + vals[1:] if vals else [e.new]
            continue
        vals = list(grp.get(e.key, []))
        first = vals[0] if vals else e.old
        vals += [first] * (n - len(vals))
        vals[e.domain - 1] = e.new
        grp[e.key] = vals
    # max_dom = 1 drops the nests: the per-domain lists keep their entries (WRF reads the first)
    return out


def _find_group(tb: Tables, nml, key: str) -> Optional[str]:
    for g, kv in nml.items():
        if key in kv:
            return g
    reg = tb.t.REGISTRY_DEFAULTS.get(key)
    return reg[0] if reg else None


def _selector_edits(tb: Tables, nml, old_doms, new_doms) -> List[Edit]:
    """The selector edits from the run's tuples (as translated) to the new ones: an entry is edited where the new
    value differs from the translated one, or from a namelist entry other than -1 (physics_suite) that WRF replaces
    (mp_physics: WRF takes the innermost domain's)."""
    edits = []
    for d, (a, b) in enumerate(zip(old_doms, new_doms), 1):
        for k, key in enumerate(tb.selectors):
            raw = nlm.get(nml, "physics", key, None, d - 1)
            if a[k] != b[k] or (raw is not None and raw != -1 and raw != b[k]):
                old = raw if raw is not None and raw != -1 else a[k]
                edits.append(Edit("physics", key, d, old, b[k], "physics", SELECTOR_COST[key],
                                  "" if raw is None or raw != -1 else "-1 in the namelist: physics_suite"))
    return edits


def _feature_edits(nml, drop) -> List[Edit]:
    edits = []
    for f in drop:
        cost, grp, key, val, note = FEATURE_EDITS[f]
        old = nlm.get(nml, grp, key, None)
        if f == "moving" and "nest" in drop:
            continue  # max_dom = 1 has no nest to move
        edits.append(Edit(grp, key, None, old, val, "feature", cost, note))
    return edits


# ---------------------------------------------------------------------------------------------------------------
# the search over the tables

def _feature_sets(tb: Tables, build: str, feats: frozenset):
    """(features kept, features dropped) for every subset of the droppable features whose rest has run together in
    the build (rule 3), cheapest first."""
    mine = [r for r in tb.combos if r[0] in tb.vc.LOOKUP[build]]
    droppable = [f for f in FEATURE_EDITS if f in feats]
    out = []
    for n in range(len(droppable) + 1):
        for drop in itertools.combinations(droppable, n):
            drop = set(drop)
            if "nest" in drop and "moving" in feats:
                drop.add("moving")
            keep = frozenset(f for f in feats if f not in drop)
            if keep and not any(keep <= r[1] for r in mine):
                continue
            if not keep and not mine:
                continue
            item = (keep, frozenset(drop))
            if item not in [(k, d) for k, d in out]:
                out.append(item)
    return sorted(out, key=lambda kd: sum(FEATURE_EDITS[f][0] for f in kd[1]
                                          if not (f == "moving" and "nest" in kd[1])))


def _allowed(tb: Tables, build: str, keep: frozenset):
    """Per selector, the scheme values that have run in the build with every feature of keep (rule 2)."""
    mine = [r for r in tb.combos if r[0] in tb.vc.LOOKUP[build]]
    allowed = None
    for f in [None] + sorted(keep):
        rows = [r for r in mine if f is None or f in r[1]]
        have = [{t[k] for r in rows for t in r[2]} for k in range(len(tb.selectors))]
        allowed = have if allowed is None else [a & h for a, h in zip(allowed, have)]
    return allowed


def _tuple_cost(tb: Tables, a, b) -> int:
    return sum(SELECTOR_COST[key] for k, key in enumerate(tb.selectors) if a[k] != b[k])


# WRF's own rules on the selectors of nested domains (share/module_check_a_mundo.F): mp, sfclay, lsm, ra_lw, ra_sw
# equal on every domain (mp_physics: WRF sets every domain to the innermost one's), pbl and cu equal to d01's or 0
EQUAL_ON_ALL = ("mp_physics", "sf_sfclay_physics", "sf_surface_physics", "ra_lw_physics", "ra_sw_physics")
EQUAL_OR_ZERO = ("bl_pbl_physics", "cu_physics")


def _valid_tuples(tb: Tables, build: str, keep: frozenset):
    """The selector tuples a domain may take: a domain of a row (rule 1) whose every scheme has run in the build with
    every feature of keep (rule 2)."""
    together = sorted({t for r in tb.combos for t in r[2]})
    allowed = _allowed(tb, build, keep)
    return [t for t in together if all(v == 0 or v in allowed[k] for k, v in enumerate(t))]


def _nest_fits(tb: Tables, first, t) -> bool:
    for k, key in enumerate(tb.selectors):
        if key in EQUAL_ON_ALL and t[k] != first[k]:
            return False
        if key in EQUAL_OR_ZERO and t[k] not in (first[k], 0):
            return False
    return True


def _domain_combinations(tb: Tables, valid, doms, limit):
    """The cheapest combinations of one valid tuple per domain that keep WRF's rules between domains: for each d01
    tuple, each nest's cheapest fitting tuple (and the d01 tuple on every domain)."""
    out = []
    need = [k for k, key in enumerate(tb.selectors) if key in NEEDS_INPUT]

    def no_new_input(t, d):
        return all(t[k] == d[k] or t[k] == 0 for k in need)
    for first in valid:
        if not no_new_input(first, doms[0]):
            continue
        c1 = _tuple_cost(tb, doms[0], first)
        nests, cost = [], c1
        for d in doms[1:]:
            fit = [t for t in valid if _nest_fits(tb, first, t) and no_new_input(t, d)]
            if not fit:
                break
            best = min(fit, key=lambda t: (_tuple_cost(tb, d, t), t != first, t))
            nests.append(best)
            cost += _tuple_cost(tb, d, best)
        else:
            out.append((cost, (first,) + tuple(nests)))
            if len(doms) > 1 and all(no_new_input(first, d) for d in doms[1:]):
                out.append((c1 + sum(_tuple_cost(tb, d, first) for d in doms[1:]), (first,) * len(doms)))
    out.sort()
    return out[:limit]


# ---------------------------------------------------------------------------------------------------------------
# the FP32 builds' option values

def _option_values(tb: Tables, build: str, ckey: str, raw: str):
    """The values to try for a configuration key's value without a case: the model's default, then the values the
    build's cases run (nearest first)."""
    keys, rows = tb.options
    g = tb.vo.gated(ckey, keys)
    out = []
    if g is not None and g[1] is not None and (build, ckey) not in getattr(keys, "nodefault", set()):
        out.append(g[1])
    cur = tb.vo.canon(raw)
    have = [v for b, k, v, _ in rows if k == ckey and b in tb.vo.LOOKUP.get(build, (build,)) and v not in ("*", "-*")]
    have = sorted(set(have), key=lambda v: (abs(v - cur) if isinstance(v, float) and isinstance(cur, float) else 0,
                                           str(v)))
    out += [v for v in have if v not in out]
    return out


def _namelist_value(v, old):
    """A table value (a float, a word) as the namelist's type of the old value."""
    if isinstance(old, bool):
        return bool(v)
    if isinstance(v, float) and v.is_integer() and not isinstance(old, float):
        return int(v)
    return v


def _fix_options(tb: Tables, nml, path, build, state: State, opts) -> Tuple[Any, List[Edit], State]:
    """Edits for the FP32 option values without a case, one key at a time (a value that clears the key's miss and
    adds no error, combination failure or other miss); returns the namelist, the edits and the last state."""
    edits: List[Edit] = []
    tried = set()
    while state.misses and not state.errors and state.verdict is None:
        ckey, raw, ds = state.misses[0]
        if ckey in tried:
            break
        tried.add(ckey)
        sec, sub = ckey.split(".", 1)
        names = [a for a in ALIASES.get(sub, ()) if any(a in kv for kv in nml.values())]
        name = names[0] if names else sub
        grp = _find_group(tb, nml, name)
        if grp is None:
            break
        per_dom = _dims(tb, name) == "max_domains" and _max_dom(nml) > 1
        fixed = False
        for v in _option_values(tb, build, ckey, raw):
            cur = nlm.get(nml, grp, name, None)
            new = _namelist_value(v, cur if cur is not None else tb.t.REGISTRY_DEFAULTS.get(name, (None, 0))[1])
            cost = OPTION_COST.get(sec, 2)
            if per_dom:
                es = [Edit(grp, name, d, nlm.get(nml, grp, name, None, d - 1), new, "option", cost, ckey=ckey)
                      for d in ds]
            else:
                es = [Edit(grp, name, None, cur, new, "option", cost, ckey=ckey)]
            es = [e for e in es if e.old != e.new or e.old is None]
            if not es:
                continue
            cand = apply_edits(tb, nml, es)
            st = evaluate(tb, cand, path, build, **opts)
            if st.errors or st.verdict is not None or any(m[0] == ckey for m in st.misses) or \
                    len(st.misses) >= len(state.misses):
                continue
            nml, state, fixed = cand, st, True
            edits += es
            break
        if not fixed:
            break
    return nml, edits, state


# ---------------------------------------------------------------------------------------------------------------
# options CPPWRF does not port (the translator's errors): a secondary option is set to a value the translator ports;
# an unported physics selector is left to the search (its candidates are the tables' schemes)

PORT_COST = {"diags": 1, "time_control": 2, "domains": 2, "fdda": 2, "stoch": 2, "physics": 3, "dynamics": 3,
             "dfi_control": 6}


def _mentions(text: str, key: str) -> bool:
    return re.search(rf"(?<![A-Za-z0-9_]){re.escape(key)}(?![A-Za-z0-9_])", text) is not None


def _port_values(tb: Tables, group: str, key: str, cur, errors: Sequence[str], first=None):
    """The values to try for an option the translator refuses: WRF's default for a default-only option, the values
    the translator names as supported (its tables, its message), WRF's Registry default, 0 for an unported switch."""
    t, out = tb.t, []
    if (group, key) in t.DEFAULT_ONLY_OPTIONS:
        out.append(t.DEFAULT_ONLY_OPTIONS[(group, key)][0])
    if key in t.UNSUPPORTED_PHYSICS_SWITCHES or key in t.UNSUPPORTED_DYNAMICS_SWITCHES:
        out.append(0)
    reg = t.REGISTRY_DEFAULTS.get(key)
    if reg is not None:
        out.append(reg[1])
    named = list(t.SUPPORTED_OPTIONS.get(key, {})) + list(getattr(t, "SUPPORTED_NOAHMP_OPTIONS", {}).get(key, []))
    for e in errors:
        m = re.search(rf"{re.escape(key)}[^.;]*?supports ([-0-9., andor]+)", e)
        if m:
            named += [int(x) for x in re.findall(r"-?\d+", m[1])]
    if isinstance(cur, (int, float)) and not isinstance(cur, bool):
        named.sort(key=lambda v: abs(v - cur) if isinstance(v, (int, float)) else 0)
    out += named
    if first is not None:  # a per-domain key: every domain with domain 1's value
        out.append(first)
    seen, res = set(), []
    for v in out:
        if repr(v) not in seen and (v != cur or v is first):
            seen.add(repr(v))
            res.append(v)
    return res


def _repair(tb: Tables, nml, path, build, state: State, opts):
    """Edits for the options the translator refuses (not the selectors), one key at a time: a value after which the
    namelist has fewer errors and none about the key. Returns the namelist, the edits and the last state."""
    edits: List[Edit] = []
    selectors = set(tb.selectors)
    for _ in range(12):
        if not state.errors:
            break
        blamed = [(g, k) for g, kv in nml.items() for k in kv
                  if k not in selectors and any(_mentions(e, k) for e in state.errors)]
        progress = False
        for g, k in blamed:
            mine = [e for e in state.errors if _mentions(e, k)]
            per_dom = _dims(tb, k) == "max_domains" and _max_dom(nml) > 1
            d1 = nlm.get(nml, g, k, None, 0) if per_dom else None
            for v in _port_values(tb, g, k, nlm.get(nml, g, k), mine, d1):
                if per_dom:
                    es = [Edit(g, k, d, nlm.get(nml, g, k, None, d - 1), v, "port", PORT_COST.get(g, 2),
                               "no port of the old value") for d in range(1, _max_dom(nml) + 1)]
                    es = [e for e in es if e.old != e.new]
                else:
                    es = [Edit(g, k, None, nlm.get(nml, g, k), v, "port", PORT_COST.get(g, 2),
                               "no port of the old value")]
                cand = apply_edits(tb, nml, es)
                st = evaluate(tb, cand, path, build, **opts)
                if len(st.errors) < len(state.errors) and not any(_mentions(e, k) for e in st.errors):
                    nml, state, progress = cand, st, True
                    edits += es
                    break
            if progress:
                break
        if not progress:
            break
    return nml, edits, state


def _selector_errors_only(tb: Tables, state: State) -> bool:
    return bool(state.domains) and all(any(_mentions(e, k) for k in tb.selectors) for e in state.errors)


# ---------------------------------------------------------------------------------------------------------------
# evidence: the suite cases that verify the result

def evidence(tb: Tables, build: str, state: State, option_edits: Sequence[Edit] = ()) -> List[str]:
    vc = tb.vc
    mine = [r for r in tb.combos if r[0] in vc.LOOKUP[build]]
    feats, doms = state.features, tuple(state.domains)
    out = []
    exact = [r for r in mine if r[2] == doms and feats <= r[1]]
    if exact:
        best = sorted(exact, key=lambda r: len(r[1] - feats))
        fe = f"with features {vc.fmt_features(best[0][1])}" if best[0][1] else "without composition features"
        out.append(f"suite case {best[0][3]} runs these physics ({vc.fmt_domains(doms)}) {fe} in {best[0][0]}"
                   + (f" (also {', '.join(r[3] for r in best[1:3])})" if len(best) > 1 else ""))
    else:
        for t in dict.fromkeys(doms):
            r = next((r for r in mine if t in r[2]), None) or next(r for r in tb.combos if t in r[2])
            ds = ", ".join(f"d{d:02d}" for d, u in enumerate(doms, 1) if u == t)
            out.append(f"{ds} physics ({vc.fmt_domains((t,))}) run together in suite case {r[3]} ({r[0]})")
        need = {(k, t[k], f) for t in doms for k in range(len(tb.selectors)) if t[k] != 0
                for f in [None] + sorted(feats)}
        cover = []
        while need:
            r = max(mine, key=lambda r: sum(1 for k, v, f in need if (f is None or f in r[1]) and
                                            any(u[k] == v for u in r[2])))
            got = {(k, v, f) for k, v, f in need if (f is None or f in r[1]) and any(u[k] == v for u in r[2])}
            if not got:
                break
            cover.append(r[3])
            need -= got
        if cover:
            out.append(f"each scheme runs in {build}" + (f" with features {vc.fmt_features(feats)}" if feats else "")
                       + f" in suite case(s) {', '.join(cover)}")
        if feats:
            r = next(r for r in mine if feats <= r[1])
            out.append(f"the features {vc.fmt_features(feats)} run together in suite case {r[3]}")
    if tb.vo is not None and tb.options is not None and tb.vo.applies(build):
        keys, rows = tb.options
        for ckey, new in dict.fromkeys((e.ckey, e.new) for e in option_edits if e.ckey):
            pv = tb.vo.proven_value(ckey, new, keys)
            case = None if pv is None else next(
                (c for b, k, v, c in rows if k == ckey and v == pv and b in tb.vo.LOOKUP[build]), None)
            out.append(f"{ckey} = {nlm._fortran(new)}: " + (f"run by suite case {case}" if case else
                                                            "the model's default (accepted without a case)"))
        if build == "cuda_fast":
            out.append("every other option value of the run has a cuda_fast case or a cuda_sp_id one "
                       "(data/verified_options.txt; the fast build is checked against the identity build's rows too, "
                       "and its results differ from WRF's within relative L2 tolerances, not bit for bit)")
        else:
            out.append(f"every other option value of the run has a {build} case (data/verified_options.txt)")
    return out


# ---------------------------------------------------------------------------------------------------------------

def suggest(path: str, build: str = "cpu_dp", count: int = 3, decomposed: bool = False,
            vortex_following: bool = False, nml=None) -> Result:
    """Up to count suggestions (cheapest first) for the namelist at path (or the parsed nml) in the build."""
    tb = Tables()
    if build not in tb.vc.LOOKUP:
        raise ValueError(f"unknown build {build!r} (one of {', '.join(tb.vc.BUILDS)})")
    opts = {"decomposed": decomposed, "vortex_following": vortex_following}
    nml = nlm.read(path) if nml is None else nml
    orig = evaluate(tb, nml, path, build, **opts)
    if orig.verified:
        return Result(build, orig, [], f"already verified in {build}: nothing to change")
    nml0, nml = nml, copy.deepcopy(nml)
    pre: List[Edit] = []
    st0 = orig
    if orig.errors:
        nml, pre, st0 = _repair(tb, nml, path, build, orig, opts)
        if st0.errors and not _selector_errors_only(tb, st0):
            return Result(build, orig, [], "no namelist edit found for: " + " ".join(st0.errors) +
                          " (cppwrf-check without --suggest lists every option CPPWRF does not port)")
    cands = []
    for keep, drop in _feature_sets(tb, build, st0.features):
        fcost = sum(FEATURE_EDITS[f][0] for f in drop if not (f == "moving" and "nest" in drop))
        doms = st0.domains[:1] if "nest" in drop else st0.domains
        combos = {new for _, new in _domain_combinations(tb, _valid_tuples(tb, build, keep), doms, COMBOS_PER_SET)}
        for new in combos:
            edits = _feature_edits(nml, sorted(drop)) + _selector_edits(tb, nml, st0.domains[:len(new)], new)
            cands.append((edit_cost(pre + edits), len(edits), sorted(drop), new))
    cands.sort(key=lambda c: (c[0], c[1], c[2], c[3]))
    found: List[Suggestion] = []
    seen: List[frozenset] = []
    for n, (_, _, drop, new) in enumerate(cands):
        if n >= MAX_EVALUATIONS or len(found) >= count:
            break
        old = st0.domains[:len(new)]
        edits = pre + _feature_edits(nml, drop) + _selector_edits(tb, nml, old, new)
        if not edits and not st0.misses:
            continue
        cand = apply_edits(tb, nml0, edits)
        st = evaluate(tb, cand, path, build, **opts)
        if st.errors or st.verdict is not None:
            continue
        oedits: List[Edit] = []
        if st.misses:
            cand, oedits, st = _fix_options(tb, cand, path, build, st, opts)
        if not st.verified:
            continue
        all_edits = edits + oedits
        sig = frozenset((e.group, e.key, e.domain, repr(e.new)) for e in all_edits)
        if any(prev <= sig for prev in seen):  # (the edits of a suggestion found already, and more)
            continue
        seen.append(sig)
        found.append(Suggestion(all_edits, cand, st, evidence(tb, build, st, oedits)))
    found.sort(key=lambda s: (s.cost, len(s.edits)))
    msg = "" if found else (f"no namelist edits within the search reach a configuration that {build} verifies "
                            "(see data/verified_combos.txt for the verified combinations)")
    return Result(build, orig, found, msg)


def edit_lines(edits: Sequence[Edit]) -> List[str]:
    """One line per (key, old, new): its domains together (d01, d02: 6 -> 1)."""
    groups: Dict[Tuple, List[Edit]] = {}
    for e in edits:
        groups.setdefault((e.group, e.key, repr(e.old), repr(e.new)), []).append(e)
    out = []
    for es in groups.values():
        e = es[0]
        where = " " + ", ".join(f"d{x.domain:02d}" for x in es) if e.domain else ""
        note = f"   ({e.note})" if e.note else ""
        out.append(f"&{e.group} {e.key}{where}: {nlm._fortran(e.old)} -> {nlm._fortran(e.new)}{note}")
    return out


def why_not(state: State) -> List[str]:
    out = list(state.errors)
    if state.verdict is not None and not state.errors:
        out += state.verdict[0]
    out += [f"{k} = {v}" + (f" on d{', d'.join(f'{d:02d}' for d in ds)}" if ds else "") +
            " has no real*4 case of the build" for k, v, ds in state.misses]
    return out


def format_result(res: Result, path: str) -> str:
    lines = [f"cppwrf-check --suggest: {path}, build {res.build}"]
    if res.original.verified:
        lines.append(res.message)
        return "\n".join(lines)
    reasons = why_not(res.original)
    what = "CPPWRF does not run it" if res.original.errors else f"not verified in {res.build}"
    lines.append(f"Now: {what}: " + "; ".join(reasons[:4]) +
                 (f" (and {len(reasons) - 4} more)" if len(reasons) > 4 else ""))
    if not res.suggestions:
        lines.append(res.message)
        return "\n".join(lines)
    lines.append(f"Suggestions, smallest first (each edited namelist translates without an error and passes the "
                 f"{res.build} checks of data/verified_combos.txt" +
                 (" and data/verified_options.txt" if res.build in ("cpu_sp", "cuda_sp_id", "cuda_fast") else "") +
                 "):")
    for i, s in enumerate(res.suggestions, 1):
        lines.append("")
        lines.append(f"{i}. cost {s.cost}, {len(s.edits)} edit{'s' if len(s.edits) != 1 else ''}")
        lines += [f"   {x}" for x in edit_lines(s.edits)]
        lines += [f"   verified by: {x}" for x in s.evidence]
    lines.append("")
    if res.build == "cuda_fast":
        lines.append("Note: an edited namelist is a different configuration. The fast CUDA FP32 build (deprecated) "
                     "is checked against WRF by relative L2 tolerances, and it accepts the option values of the CUDA "
                     "FP32 identity build's cases: the suite cases above do not verify its edited run at tolerance 0.")
    else:
        lines.append("Note: an edited namelist is a different configuration: the suite cases above verify the edited "
                     "run against WRF, not the physics of the original namelist.")
    return "\n".join(lines)


# ---------------------------------------------------------------------------------------------------------------
# writing the edited namelist: the original text with the edited lines replaced (comments and layout kept)

_GROUP = re.compile(r"^\s*&\s*([A-Za-z_]\w*)")
_END = re.compile(r"^\s*/\s*(!.*)?$")


def _key_re(key):
    return re.compile(rf"^(\s*){re.escape(key)}\s*=", re.I)


def edited_text(text: str, nml, edited) -> str:
    """The namelist text with every (group, key) whose values differ between nml and edited rewritten on its line
    (a key not in the text: added at the end of its group, a group not in the text: appended)."""
    changes = {(g, k): v for g, kv in edited.items() for k, v in kv.items() if nml.get(g, {}).get(k) != v}
    lines = text.splitlines()
    out, grp, done = [], None, set()
    i = 0
    while i < len(lines):
        ln = lines[i]
        m = _GROUP.match(ln)
        if m:
            grp = m[1].lower()
        elif grp and _END.match(ln):
            for (g, k), v in changes.items():
                if g == grp and (g, k) not in done:
                    out.append(f" {k:<36s}= " + ", ".join(nlm._fortran(x) for x in v) + ",")
                    done.add((g, k))
            grp = None
        elif grp:
            hit = next(((g, k) for (g, k) in changes if g == grp and _key_re(k).match(ln)), None)
            if hit:
                indent = _key_re(hit[1]).match(ln)[1]
                was = re.sub(r"\s+", " ", ln.split("=", 1)[1].split("!", 1)[0].strip().rstrip(","))
                out.append(f"{indent}{hit[1]:<36s}= " + ", ".join(nlm._fortran(x) for x in changes[hit]) +
                           f",   ! was {was} (cppwrf-check --suggest)")
                done.add(hit)
                i += 1
                # continuation lines of the old values (no '=', no group end)
                while i < len(lines) and "=" not in lines[i].split("!", 1)[0] and not _END.match(lines[i]) and \
                        not _GROUP.match(lines[i]) and lines[i].split("!", 1)[0].strip():
                    i += 1
                continue
        out.append(ln)
        i += 1
    rest = {}
    for (g, k), v in changes.items():
        if (g, k) not in done:
            rest.setdefault(g, []).append(f" {k:<36s}= " + ", ".join(nlm._fortran(x) for x in v) + ",")
    for g, ls in rest.items():
        out += ["", f"&{g}"] + ls + ["/"]
    new = "\n".join(out) + "\n"
    if nlm.parse(new) != edited:  # (a layout the line edit does not handle: the whole namelist written anew)
        new = nlm.dumps(edited)
    return new
