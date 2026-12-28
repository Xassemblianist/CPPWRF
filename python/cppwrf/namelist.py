# SPDX-License-Identifier: GPL-3.0-or-later
"""WRF namelist.input: read, write, translate to a CPPWRF configuration and check what CPPWRF ports.

The parsing and the translation are tools/wrf2cppwrf.py's, imported as a library: what this module reports is what
the translator (and so the model) does, never a second copy of its option tables."""
import importlib
import os
import re
import sys
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from . import _locate

Namelist = Dict[str, Dict[str, List[Any]]]


def translator():
    """The tools/wrf2cppwrf.py module."""
    d = _locate.tools_dir()
    if d not in sys.path:
        sys.path.insert(0, d)
    return importlib.import_module("wrf2cppwrf")


def parse(text: str) -> Namelist:
    """A namelist's text as {group: {option: [values]}} (lower-case names; Fortran syntax: repeat counts, d exponents,
    logicals, comments)."""
    return translator().parse_namelist(text)


def read(path: str) -> Namelist:
    with open(path, encoding="utf-8", errors="replace") as f:
        return parse(f.read())


def _fortran(v: Any) -> str:
    if isinstance(v, bool):
        return ".true." if v else ".false."
    if isinstance(v, str):
        return "'" + v.replace("'", "''") + "'"
    if v is None:
        return ""
    if isinstance(v, float):
        return repr(v)
    return str(v)


def dumps(nml: Namelist) -> str:
    """A namelist as Fortran namelist text (one option per line, the domains' values on the line)."""
    out = []
    for grp, opts in nml.items():
        out.append(f"&{grp}")
        for k, vals in opts.items():
            out.append(f" {k:<36s}= " + ", ".join(_fortran(v) for v in vals) + ",")
        out.append("/")
        out.append("")
    return "\n".join(out)


def write(nml: Namelist, path: str) -> None:
    with open(path, "w", encoding="utf-8") as f:
        f.write(dumps(nml))


def get(nml: Namelist, group: str, key: str, default: Any = None, dom: int = 0) -> Any:
    vals = nml.get(group, {}).get(key, [])
    if not vals:
        return default
    return vals[dom] if dom < len(vals) else vals[0]


@dataclass
class Translation:
    """tools/wrf2cppwrf.py's result: the configuration (.ini text and sections) and its messages."""
    ini: str
    sections: Dict[str, Dict[str, Any]]
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    notices: List[str] = field(default_factory=list)
    # the verified-combination verdict (data/verified_combos.txt) per build; "" when not computed (translation errors,
    # or an installation without the table)
    combination: str = ""
    # the FP32 builds' option values without a real*4 case (data/verified_options.txt); "" when none or not computed
    fp32_options: str = ""

    @property
    def ok(self) -> bool:
        return not self.errors


def translate(nml: Any, namelist_path: str = "", output_format: str = "wrfout", real_dir: Optional[str] = None,
              table_dir: Optional[str] = None, case: Optional[str] = None,
              vortex_following: bool = False, resuming: bool = False) -> Translation:
    """Translate a namelist (a path or a parsed Namelist) to a CPPWRF configuration, as
    `tools/wrf2cppwrf.py NAMELIST --format FORMAT [--vortex-following]` does. resuming: restart = .true. is resumed by
    cppwrf-wrf (run.restart_file and run.run_time by --set): every restart rule applies, the "restart = .true. is not
    translated" error is left out."""
    t = translator()
    if isinstance(nml, str):
        namelist_path = namelist_path or nml
        nml = read(nml)
    tr = t.WrfTranslator(nml, namelist_path=namelist_path, override_case=case, real_dir=real_dir,
                         table_dir=table_dir, output_format=output_format, vortex_following=vortex_following,
                         resuming=resuming)
    sections = tr.translate()
    ini = tr.format_ini(sections)
    return Translation(ini, sections, list(tr.errors), list(tr.warnings), list(tr.notices),
                       getattr(tr, "combination", ""), getattr(tr, "fp32_options", ""))


# -----------------------------------------------------------------------------------------------------------------
# restart = .true.: cppwrf-wrf resumes from the wrfrst files (the translator itself leaves restarts to --set)

def without_restart(nml: Namelist) -> Tuple[Namelist, bool]:
    """(a copy of the namelist with restart = .false., whether it was .true.). Not for translating a restarted run:
    translate(..., resuming=True) keeps the restart rules (DFI inactive, hrrr_cycling) that this copy would lose."""
    import copy
    n = copy.deepcopy(nml)
    on = bool(get(n, "time_control", "restart", False))
    if on:
        n["time_control"]["restart"] = [False]
    return n, on


def restart_errors(nml: Namelist) -> List[str]:
    """What cppwrf-wrf must refuse for restart = .true. beyond the translator's restart rules: the wrfrst files it
    reads (io_form_restart) and the UCM with LCZ tables on any domain."""
    errs = []
    if not bool(get(nml, "time_control", "restart", False)):
        return errs
    io_rst = get(nml, "time_control", "io_form_restart", 2)
    if io_rst != 2:  # input_restart reads the wrfrst file in io_form_restart
        errs.append(f"WRF io_form_restart = {io_rst} with restart = .true. is not supported; CPPWRF reads NetCDF "
                    "wrfrst files (2).")
    # the UCM resumes with URBPARM.TBL (verified: suite cases U4R, UCN3R), not with URBPARM_LCZ.TBL; BEP and BEP+BEM
    # (on one domain with URBPARM.TBL only) resume (suite cases BP4R, BM4R)
    if any(v not in (0, None) for v in nml.get("physics", {}).get("sf_urban_physics", [])) and \
            any(v not in (0, None) for v in nml.get("physics", {}).get("use_wudapt_lcz", [])):
        errs.append("WRF restart = .true. with sf_urban_physics = 1 and use_wudapt_lcz = 1 is not supported by "
                    "CPPWRF.")
    return errs


# What the model refuses in a decomposed run (run.tiles, CPPWRF_TILES, MPI ranks) at start-up, beyond the verified
# combinations (data/verified_combos.txt tracks the physics selectors and the features only): (source file, a fragment
# of its refusal there, what is refused, WRF namelist test). tests/tools/test_suggest.py checks that each fragment is still in its file.
def _doms(nml: Namelist, group: str, key: str, default: Any = 0) -> List[Any]:
    n = max(1, int(get(nml, "domains", "max_dom", 1) or 1))
    return [get(nml, group, key, default, d) for d in range(n)]


def _any(nml, group, key, test, default=0, nests_only=False):
    vals = _doms(nml, group, key, default)
    return any(test(v) for v in (vals[1:] if nests_only else vals))


_nested = lambda n: int(get(n, "domains", "max_dom", 1) or 1) > 1  # noqa: E731
DECOMPOSED_REFUSALS = (
    ("src/cases/model.cpp", "phys.lightning_option with run.tiles or run.ranks is not supported", "lightning_option",
     lambda n: _any(n, "physics", "lightning_option", lambda v: v not in (0, None))),
    ("src/cases/model.cpp", "fdda.grid_sfdda = 1 with run.tiles or run.ranks is not supported", "grid_sfdda = 1",
     lambda n: _any(n, "fdda", "grid_sfdda", lambda v: v == 1)),
    ("src/cases/nest_driver.cpp", "fine_input_stream = 2 in a decomposed run", "fine_input_stream = 2",
     lambda n: _any(n, "time_control", "fine_input_stream", lambda v: v == 2, nests_only=True)),
    ("src/dyn/large_step.cpp", "zadvect_implicit = 1 (IEVA) with run.tiles or run.ranks", "zadvect_implicit (IEVA)",
     lambda n: _any(n, "dynamics", "zadvect_implicit", lambda v: v not in (0, None))),
    ("src/cases/domain_runner.cpp", " with run.tiles or run.ranks is not supported\");", "p_lev_diags / z_lev_diags",  # p_lev / z_lev_diags
     lambda n: _any(n, "diags", "p_lev_diags", lambda v: v == 1) or _any(n, "diags", "z_lev_diags", lambda v: v == 1)),
    ("src/cases/domain_runner.cpp", "throw std::runtime_error(sms + \" with run.tiles or run.ranks", "km_opt = 5 (SMS-3DTKE)",  # km_opt 5
     lambda n: _any(n, "dynamics", "km_opt", lambda v: v == 5)),
    ("src/cases/domain_runner.cpp", "obs nudging: decomposed runs (tiles, MPI) are not supported", "observation nudging",
     lambda n: _any(n, "fdda", "obs_nudge_opt", lambda v: v == 1)),
    ("src/phys/driver/fdda_driver.cpp", "grid_fdda = 2 (spectral nudging): decomposed runs", "grid_fdda = 2 (spectral nudging)",
     lambda n: _any(n, "fdda", "grid_fdda", lambda v: v == 2)),
    ("src/cases/stoch_setup.cpp", "run.tiles / MPI ranks are not supported (WRF's serial pattern generator", "stochastic physics (&stoch)",
     lambda n: any(_any(n, "stoch", k, lambda v: v not in (0, None, False))
                   for k in ("skebs", "stoch_force_opt", "sppt", "rand_perturb", "spp", "spp_conv", "spp_pbl",
                             "spp_lsm"))),
    ("src/cases/real_physics.cpp", "with run.tiles or run.ranks is not supported (not proven)", "sf_urban_physics = 2 / 3 (BEP, BEP+BEM)",  # BEP, BEP+BEM
     lambda n: _any(n, "physics", "sf_urban_physics", lambda v: v in (2, 3))),
    ("src/cases/real_physics.cpp", "sf_ocean_physics = 2 (the 3-D PWP ocean) with run.tiles or run.ranks", "sf_ocean_physics = 2 (3-D PWP ocean)",
     lambda n: _any(n, "physics", "sf_ocean_physics", lambda v: v == 2)),
    ("src/phys/driver/suite.cpp", "topo_shading = 1 with a decomposed domain", "topo_shading = 1",
     lambda n: _any(n, "physics", "topo_shading", lambda v: v == 1)),
    ("src/cases/real_physics.cpp", "topo_wind / slope_rad / topo_shading on nests are not supported in a decomposed", "topo_wind / slope_rad / topo_shading on nests",
     lambda n: _nested(n) and any(_any(n, "physics", k, lambda v: v not in (0, None))
                                  for k in ("topo_wind", "slope_rad", "topo_shading"))),
    ("src/cases/nest_driver.cpp", "the lake model on a nest is not supported in a decomposed run", "the lake model on a nest",
     lambda n: _any(n, "physics", "sf_lake_physics", lambda v: v not in (0, None), nests_only=True)),
    ("src/cases/nest_driver.cpp", "Noah-MP on a nest is not supported in a decomposed run", "Noah-MP on a nest",
     lambda n: _any(n, "physics", "sf_surface_physics", lambda v: v == 4, nests_only=True)),
    ("src/cases/nest_driver.cpp", "with nests in a decomposed run (run.tiles, MPI", "the adaptive time step with nests",
     lambda n: _nested(n) and bool(get(n, "domains", "use_adaptive_time_step", False))),
)


def decomposed_errors(nml: Namelist) -> List[str]:
    """The model's refusals of a decomposed run of the namelist that the verified combinations do not name
    (DECOMPOSED_REFUSALS): what cppwrf-check --suggest --decomposed must not take as verified."""
    out = []
    for src, _, what, test in DECOMPOSED_REFUSALS:
        try:
            hit = test(nml)
        except (TypeError, ValueError):
            hit = False
        if hit:
            out.append(f"{what} in a decomposed run (run.tiles, MPI ranks): the model refuses it ({src})")
    return out


def start_date(nml: Namelist, dom: int = 0) -> str:
    """The namelist's start date of a domain, WRF's YYYY-MM-DD_hh:mm:ss."""
    g = lambda k, d=0: int(get(nml, "time_control", k, d, dom))  # noqa: E731
    # Registry defaults (start_year 1993, start_month 03, start_day 13, start_hour 12)
    return (f"{g('start_year', 1993):04d}-{g('start_month', 3):02d}-{g('start_day', 13):02d}_"
            f"{g('start_hour', 12):02d}:{g('start_minute'):02d}:{g('start_second'):02d}")


def stream_filename(pattern: str, dom: int, date: str) -> str:
    """WRF's construct_filename2a: <domain>, <date>, <year>, <month>, <day>, <hour> in a stream's file name; without
    leading blanks, which netCDF skips when it opens or creates the file."""
    return (pattern.lstrip().replace("<domain>", f"{dom:02d}").replace("<date>", date).replace("<year>", date[0:4])
            .replace("<month>", date[5:7]).replace("<day>", date[8:10]).replace("<hour>", date[11:13]))


# -----------------------------------------------------------------------------------------------------------------
# check: per option, ported / ignored / not ported

PORTED, IGNORED, NOT_PORTED = "ported", "ignored", "not ported"


@dataclass
class OptionStatus:
    group: str
    option: str
    values: List[Any]
    status: str  # PORTED, IGNORED or NOT_PORTED
    reason: str = ""
    suggestion: str = ""


@dataclass
class CheckResult:
    options: List[OptionStatus]
    general: List[str]  # errors about combinations of options (no single option to blame)
    translation: Translation

    @property
    def ok(self) -> bool:
        return not self.translation.errors

    def by_status(self, status: str) -> List[OptionStatus]:
        return [o for o in self.options if o.status == status]

    @property
    def combination(self) -> str:
        """The verified-combination verdict per build (the translator's; "" when not computed)."""
        return self.translation.combination

    @property
    def fp32_options(self) -> str:
        """The option values no suite case of an FP32 build runs (the translator's notice; "" when none)."""
        return self.translation.fp32_options

    @property
    def stopped_by_gate(self) -> bool:
        """The combination is verified in no build and &cppwrf allow_unverified is not set: every build's model stops
        on it (data/verified_combos.txt)."""
        c = self.combination
        return ": verified in no build;" in c and c.endswith("the model stops there unless &cppwrf allow_unverified "
                                                             "= .true.")


def _mentions(text: str, group: str, key: str) -> bool:
    return re.search(rf"(?<![A-Za-z0-9_]){re.escape(key)}(?![A-Za-z0-9_])", text) is not None


def _suggestion(t, group: str, key: str, message: str) -> str:
    if "is not a WRF 4.8.0 namelist option" in message:
        return "check the spelling and the group (wrf.exe stops on it too)"
    if key in t.SUPPORTED_OPTIONS:
        return "use one of " + ", ".join(str(k) for k in t.SUPPORTED_OPTIONS[key])
    if (group, key) in t.DEFAULT_ONLY_OPTIONS:
        return f"set {key} = {_fortran(t.DEFAULT_ONLY_OPTIONS[(group, key)][0])} (WRF's default) or remove it"
    if key in t.UNSUPPORTED_PHYSICS_SWITCHES or key in t.UNSUPPORTED_DYNAMICS_SWITCHES:
        return f"set {key} = 0 (off) or remove it"
    if key in getattr(t, "SUPPORTED_NOAHMP_OPTIONS", {}):
        return "use one of " + ", ".join(str(v) for v in t.SUPPORTED_NOAHMP_OPTIONS[key])
    reg = t.REGISTRY_DEFAULTS.get(key)
    if reg is not None and "is not supported by CPPWRF (WRF's default" in message:
        return f"remove it or set WRF's default {_fortran(reg[1])}"
    return "see docs/USER_GUIDE.md, 'Rejected Options and Why'"


def check(path: str, real_dir: Optional[str] = None, table_dir: Optional[str] = None,
          dropin: bool = True, vortex_following: bool = False) -> CheckResult:
    """What CPPWRF does with every option of a namelist.input, without running anything. dropin: as cppwrf-wrf
    runs it (restart = .true. resumes from the wrfrst files); vortex_following: as --vortex-following runs it."""
    t = translator()
    nml = read(path)
    restart = dropin and bool(get(nml, "time_control", "restart", False))
    tr = translate(nml, namelist_path=path, output_format="wrfout", real_dir=real_dir, table_dir=table_dir,
                   vortex_following=vortex_following, resuming=restart)
    if restart:
        tr.errors.extend(e for e in restart_errors(nml) if e not in tr.errors)
    blamed = set()
    opts = []
    for grp, kv in nml.items():
        for key, vals in kv.items():
            errs = [e for e in tr.errors if _mentions(e, grp, key)]
            note = next((n for n in tr.notices if f"&{grp}.{key} " in n or f"&{grp}.{key}=" in n), None)
            warn = next((w for w in tr.warnings if f"&{grp}.{key} " in w), None)
            if key == "restart" and restart:
                st = OptionStatus(grp, key, vals, PORTED, "cppwrf-wrf resumes from the wrfrst files of the start "
                                  "date (rst_inname)")
            elif errs:
                blamed.update(errs)
                st = OptionStatus(grp, key, vals, NOT_PORTED, " ".join(errs), _suggestion(t, grp, key, errs[0]))
            elif warn and ": verification tier " in warn:  # ported, below the verified tier (data/option_tiers.txt)
                st = OptionStatus(grp, key, vals, PORTED, warn.split(": ", 1)[-1])
            elif warn:
                st = OptionStatus(grp, key, vals, IGNORED, warn.split(": ", 1)[-1])
            elif note:
                why = note.split(": ", 1)[-1]
                if key in t.NO_EFFECT_OPTIONS:
                    st = OptionStatus(grp, key, vals, IGNORED, f"no effect in WRF either here: {why}")
                elif why.startswith("WRF's default"):
                    st = OptionStatus(grp, key, vals, PORTED, "WRF's default value")
                elif key in t.IGNORED_WRF_OPTIONS:
                    st = OptionStatus(grp, key, vals, PORTED if _read_elsewhere(why) else IGNORED, why)
                else:
                    st = OptionStatus(grp, key, vals, PORTED, why)
            else:
                st = OptionStatus(grp, key, vals, PORTED)
            opts.append(st)
    general = [e for e in tr.errors if e not in blamed]
    return CheckResult(opts, general, tr)


def _read_elsewhere(reason: str) -> bool:
    """IGNORED_WRF_OPTIONS whose value CPPWRF does use (read from the input files, the model's namelist read or
    combined into another key), as opposed to WRF's infrastructure options (logging, quilt servers)."""
    r = reason.lower()
    return not any(w in r for w in ("logging", "quilt", "real.exe", "metgrid", "slab lsm only", "always 1",
                                    "always reads"))


def format_check(res: CheckResult, verbose: bool = False, errors_only: bool = False) -> str:
    """The checker's report: one line per option (the ported ones only with verbose, the not ported ones only with
    errors_only), then the general errors."""
    lines = []
    w = max([len(f"&{o.group}.{o.option}") for o in res.options] + [10])
    for o in res.options:
        if (o.status == PORTED and not verbose) or (errors_only and o.status != NOT_PORTED):
            continue
        val = ", ".join(_fortran(v) for v in o.values[:6]) + (", ..." if len(o.values) > 6 else "")
        lines.append(f"{o.status.upper():11s} {f'&{o.group}.{o.option}':<{w}s} = {val}")
        if o.reason:
            lines.append(f"{'':11s}   {o.reason}")
        if o.suggestion:
            lines.append(f"{'':11s}   suggestion: {o.suggestion}")
    for g in res.general:
        lines.append(f"NOT PORTED  (combination) {g}")
    if res.ok and res.combination and not errors_only:
        lines.append(res.combination)
    if res.ok and res.fp32_options and not errors_only:
        lines.append(res.fp32_options)
    n = {s: len(res.by_status(s)) for s in (PORTED, IGNORED, NOT_PORTED)}
    if not res.ok:
        verdict = ": CPPWRF cannot run this namelist."
    elif res.stopped_by_gate:
        verdict = (": CPPWRF ports every option, but the combination is verified in no build: the model stops unless "
                   "&cppwrf allow_unverified = .true.")
    elif "; not in " in res.combination:
        verdict = ": CPPWRF runs this namelist in the builds where the combination is verified (above)."
    elif res.fp32_options and "runs there because" not in res.fp32_options:
        verdict = (": CPPWRF runs this namelist; the FP32 builds stop on the option values named above unless "
                   "&cppwrf allow_unverified = .true.")
    else:
        verdict = ": CPPWRF runs this namelist."
    lines.append(f"{len(res.options)} options: {n[PORTED]} ported, {n[IGNORED]} ignored, {n[NOT_PORTED]} not ported"
                 + (f", {len(res.general)} unsupported combinations" if res.general else "") + verdict)
    return "\n".join(lines)
