# SPDX-License-Identifier: GPL-3.0-or-later
"""Plan WRF reference variants against the suite registry."""
import configparser
import hashlib
import json
import os
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
VERIFY = ROOT / "tests/verify"
sys.path[:0] = [str(ROOT / "tools"), str(VERIFY)]
import wrf2cppwrf as wrf
from cases import CASES, DATA, _id_name

REPO = "Xassemblianist/cppwrf-data"
NETCDF_INPUTS = ("wrfinput_d01", "wrfbdy_d01")
BASE_INPUTS = {}
for line in (HERE / "inputs.sha256").read_text().splitlines():
    digest, filename = line.split()
    directory, member = filename.split("/")
    BASE_INPUTS[directory, member] = digest

IDEAL = {"EM_QUARTER_SS": ("fp32par1_qss", "ideal_quarter_ss_fp32_cpu_2h", "QSS"),
         "EM_SQUALL2D_X": ("fp32par2_sqx", "ideal_squall2d_x_fp32_cpu_10m", "SQX")}
BASES = {f"P{i}" for i in range(1, 10)} | IDEAL.keys() | {"N3", "N3T", "BP4", "G2"}
OBS = "tests/data/obs/OBS_DOMAIN101_P4"
TS = "tests/data/tslist/tslist_p4_latlon"
GUARDS = {
    "U87": "WRF zadvect_implicit > 0 (IEVA) with moist_adv_opt = 3 is not supported (not proven).",
    "U89": "WRF bl_pbl_physics = 5 (MYNN) with fractional_seaice = 1 is not supported by CPPWRF.",
    "U90": "WRF bl_pbl_physics = 5 (MYNN) with mp_physics = 2 (Lin) is not supported by CPPWRF (not proven against WRF).",
}
ADAPT = {"use_adaptive_time_step", "starting_time_step", "starting_time_step_den", "max_time_step",
         "min_time_step", "step_to_output_time", "target_hcfl", "target_cfl"}
NEST = {"max_dom", "feedback", "smooth_option", "parent_id", "vortex_interval", "max_vortex_speed", "track_level"}
GROUPS = {"physics", "dynamics", "noah_mp", "dfi_control", "stoch"}
OPTIONS = {("domains", k) for k in ADAPT | NEST | {"max_ts_locs"}}
OPTIONS.update(("time_control", k) for k in ("restart_interval", "nwp_diagnostics", "history_interval"))
OPTIONS.update(("fdda", k) for k, _ in wrf.OBS_DOM_OPTIONS + wrf.OBS_ONE_OPTIONS)
OPTIONS.add(("fdda", "obs_nudge_opt"))
BUILDS = {"cpu_dp": "cuda_dp", "cpu_sp": "cuda_sp_id"}
SCALAR = re.compile(r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[ed][+-]?\d+)?|\.(?:true|false)\.")
LICENSE = "# SPDX-License-Identifier: GPL-3.0-or-later\n"


def check_scheme(key, values):
    if key == "physics.bl_pbl_physics" and 11 in values:
        raise ValueError("Shin-Hong requires patched r8shfix and r4shfix builds and split restart refs")
    if key == "dynamics.gwd_opt" and 3 in values:
        raise ValueError("GSL drag requires special input preparation and split restart refs")
    if key == "fdda.grid_sfdda" and any(values):
        raise ValueError("SF1 and SF1S surface analysis require a resumed WRF reference")


def normalize(spec):
    if not isinstance(spec, dict) or spec.keys() - {
            "base", "name", "set", "builds", "dp", "observations", "compare", "preview_guard"}:
        raise ValueError("unknown spec fields or invalid spec")
    base = str(spec.get("base")).upper()
    if base in ("SF1", "SF1S"):
        raise ValueError("SF1 and SF1S surface analysis require a resumed WRF reference")
    if base not in BASES:
        raise ValueError(f"unknown base {base}, choose from {sorted(BASES)}")
    builds = spec.get("builds", list(BUILDS))
    if isinstance(builds, str):
        builds = [b.strip() for b in builds.split(",")]
    if not isinstance(builds, list) or not builds or any(not isinstance(b, str) or b not in BUILDS for b in builds):
        raise ValueError("builds must select cpu_dp and/or cpu_sp (GPU twins automatic)")
    dp = spec.get("dp", "auto")
    if dp not in ("auto", "r8", "r8d8"):
        raise ValueError("dp must be auto, r8 or r8d8")
    items = spec.get("set")
    if isinstance(items, dict):
        items = [f"{k}={'.true.' if v is True else '.false.' if v is False else v}" for k, v in items.items()]
    if not isinstance(items, list) or not items:
        raise ValueError("provide at least one section.key=value")
    changes = {}
    nested = base in ("N3", "N3T")
    count = 3 if base == "N3T" else 2 if nested else 1
    for item in items:
        key, _, value = str(item).lower().partition("=")
        group, _, opt = key.partition(".")
        pair = group, opt
        if key == "time_control.run_seconds":
            valid = base == "P8" and value == "600"
        elif key == "run.tiles":
            valid = re.fullmatch(r"[1-9]\d?x[1-9]\d?", value) and value != "1x1"
        elif key == "output.tslist":
            valid = value == TS and base == "P4"
        else:
            if key == "fdda.grid_sfdda":
                raise ValueError("SF1 and SF1S surface analysis require a resumed WRF reference")
            if key == "time_control.restart_interval" and base in IDEAL:
                raise ValueError("ideal restarts cannot stage wrfrst inputs")
            allowed = (group == "bdy_control" if base in IDEAL else group in GROUPS or pair in OPTIONS)
            if group == "domains" and opt in NEST:
                allowed = nested
            reg_group, default, entries = wrf.REGISTRY_DEFAULTS.get(opt, (None, None, None))
            parts = value.split(",")
            domain = nested and reg_group == group and entries == "max_domains"
            valid = (allowed and pair in wrf.WRF_NAMELIST_OPTIONS
                     and (len(parts) == 1 or domain and len(parts) == count)
                     and all(SCALAR.fullmatch(v) for v in parts))
            if valid:
                parsed = [wrf._parse_scalar_value(v) for v in parts]
                if key == "domains.max_dom" and parsed != [count]:
                    raise ValueError("sibling layout unsupported, use the base domain count")
                check_scheme(key, parsed)
                if reg_group == group and type(default) in (int, bool):
                    valid = all(type(v) is type(default) for v in parsed)
                    if valid and type(default) is int:
                        value = ",".join(map(str, parsed))
                if key == "time_control.restart_interval":
                    valid = valid and parsed == [30]
                if key == "time_control.history_interval":
                    valid = valid and all(v == 10 for v in parsed)
        if not valid or key in changes:
            raise ValueError(f"invalid, duplicate or unsupported setting {item!r}")
        changes[key] = value
    if "preview_guard" in spec and (not isinstance(spec["preview_guard"], str) or spec["preview_guard"] not in GUARDS):
        raise ValueError("unknown preview_guard")
    if base in IDEAL and builds != ["cpu_sp"]:
        raise ValueError("ideal inputs require cpu_sp")
    if any(k.startswith("stoch.") for k in changes) and "cpu_dp" in builds:
        raise ValueError("stochastic references require cpu_sp")
    if any(k.startswith("dfi_control.") for k in changes) and "cpu_sp" in builds:
        raise ValueError("DFI requires cpu_dp")
    if any(k.startswith("fdda.") for k in changes) or "observations" in spec:
        if base != "P4" or spec.get("observations") != OBS or int(changes.get("fdda.obs_nudge_opt", 0)) != 1:
            raise ValueError(f"obs_nudge_opt=1 requires P4 and observations: {OBS}")
        for k in ("obs_rinxy", "obs_twindo", "fdda_end", "max_obs"):
            if float(changes.get("fdda." + k, "0").replace("d", "e")) <= 0:
                raise ValueError(f"observation nudging requires positive fdda.{k}")
    if ("domains.max_ts_locs" in changes) != ("output.tslist" in changes):
        raise ValueError("specify output.tslist and domains.max_ts_locs together")
    if "output.tslist" in changes and changes["domains.max_ts_locs"] != "8":
        raise ValueError("TS1 requires domains.max_ts_locs=8")
    if "output.tslist" in changes and (set(builds) != {"cpu_dp"} or "run.tiles" in changes):
        raise ValueError("TS1 requires untiled FP64 (builds: cpu_dp)")
    compare = spec.get("compare", [])
    if not isinstance(compare, list) or any(not isinstance(k, str) or not re.fullmatch("[A-Z][A-Z0-9_]*", k)
                                            for k in compare):
        raise ValueError("compare must list history field names")
    identity = json.dumps([base, changes, dp], sort_keys=True)
    name = str(spec.get("name", "RF" + base.replace("_", "") + hashlib.sha256(identity.encode()).hexdigest()[:8])).upper()
    if not re.fullmatch("[A-Z][A-Z0-9]{1,31}", name):
        raise ValueError("name must be 2-32 alphanumeric characters starting with a letter")
    return name, base, changes, [b for b in BUILDS if b in builds], dp


# Identical normalized snapshots share a file.
ALIASES = {**{f"run_P{i}": f"run_P{i}_r8" for i in (1, 2, 3, 9)},
           "run_P4_cpu_sp": "P4", "run_P4_r8": "P4"}


def snapshot(base, directory, notices):
    if base in IDEAL:
        return (VERIFY / f"refs/{IDEAL[base][0]}_namelist.input").read_text()
    name = Path(directory).name
    path = HERE / "bases" / (ALIASES.get(name, name) + ".input")
    if path.is_file():
        return path.read_text()
    if os.getenv("CPPWRF_WRF_RUNS"):
        external = Path(os.environ["CPPWRF_WRF_RUNS"]) / name / "namelist.input"
        if external.is_file():
            reviewed = HERE / "bases/run_G2_r8.input"
            if name != "run_G2_cpu_sp" or external.read_bytes() != reviewed.read_bytes():
                raise ValueError(f"unreviewed snapshot for {name}")
            return reviewed.read_text()
    notices.append(f"{name} snapshot unavailable, approximate preview only. Supply CPPWRF_WRF_RUNS.")
    if base == "BP4":
        return variant((HERE / "bases/P4.input").read_text(),
                       {"physics.sf_urban_physics": "2", "time_control.restart_interval": "30"})
    if name == "run_G2_cpu_sp":
        return (HERE / "bases/run_G2_r8.input").read_text()
    raise ValueError(f"missing snapshot for {name}")


def variant(text, changes):
    """Mirror wrf_ref_run.py's long run, preserving one assignment per line."""
    text = re.sub(r"^[ \t]*history_interval\s*=.*\n", "", text, flags=re.M | re.I)
    fixed = dict(run_days=0, run_hours=0, run_minutes=0, frames_per_outfile=10000, restart=".false.",
                 run_seconds=3600, history_interval_s=600)
    for setting, value in {**{"time_control." + k: v for k, v in fixed.items()}, **changes}.items():
        group, key = setting.split(".")
        line = f" {key} = {value},"
        part = re.search(rf"^[ \t]*&{group}[ \t]*\n(.*?)^[ \t]*/", text, re.M | re.S)
        if not part:
            text += f"\n&{group}\n{line}\n/\n"
            continue
        body, n = re.subn(rf"^[ \t]*{key}\s*=.*$", line, part[1], flags=re.M | re.I)
        text = text[:part.start(1)] + (body if n else body + line + "\n") + text[part.end(1):]
    return text


def translate(text, base="P4", guard=None, moving=False, messages=None):
    tr = wrf.WrfTranslator(wrf.parse_namelist(text), override_case=base.lower() if base in IDEAL else "real",
                           real_dir=".", vortex_following=moving)
    sections = tr.translate()
    if messages is not None:
        messages.extend("warning: " + msg for msg in tr.warnings)
        messages.extend("notice: " + msg for msg in tr.notices)
    if guard is not None:
        if guard not in GUARDS or tr.errors != [GUARDS[guard]]:
            raise ValueError(f"expected exactly one matching preview guard {guard}: {tr.errors}")
    elif tr.errors:
        raise ValueError("\n".join(tr.errors))
    return {f"{sec}.{k}": wrf._format_num(v) for sec, opts in sections.items() for k, v in opts.items()}


def precision(cfg):
    # docs/PHYSICS_SUITE.md, DOUBLE PRECISION locals and WENO.
    special = {"phys.mp_physics": (8, 17, 18, 28, 50, 51), "phys.cu_physics": (3, 16),
               "phys.bl_pbl_physics": (5,), "phys.sf_sfclay_physics": (5,), "phys.do_radar_ref": (1,)}
    if any(cfg.get(k) in map(str, values) for k, values in special.items()):
        return "r8d8"
    return "r8d8" if any(k.endswith("_adv_opt") and v in ("3", "4") for k, v in cfg.items()) else "r8"


@dataclass
class Plan:
    name: str
    namelist: str
    refs: list
    data: list
    cpu: list
    gpu: list
    source: str
    outputs: list
    inputs: tuple
    restrictions: list
    restart: bool
    compare: tuple
    base_dirs: dict = field(default_factory=dict)
    builds: dict = field(default_factory=dict)
    namelists: dict = field(default_factory=dict)
    messages: list = field(default_factory=list)
    output_digests: dict = field(default_factory=dict)

    @property
    def tar(self):
        return self.name.lower() + "_data.tar"

    def files(self):
        slug = self.name.lower()
        return {Path(f"tests/verify/cases/91_{slug}.py"): self.source,
                Path(f"tests/verify/refs/{slug}_refs.txt"): LICENSE + "\n".join(self.refs) + "\n"}


def comparisons(cfg, extra):
    fields = ["U", "W", "THM", "QV", *extra]
    if cfg.get("phys.do_radar_ref") == "1":
        fields.append("REFL_10CM")
    if cfg.get("phys.nwp_diagnostics") == "1":
        fields.extend("WSPD10MAX UP_HELI_MAX W_UP_MAX W_DN_MAX W_MEAN GRPL_MAX REFD_MAX HAIL_MAXK1 HAIL_MAX2D".split())
    lightning = cfg.get("phys.lightning_option", "0")
    if lightning != "0":
        fields.extend(["LPI"] if lightning == "3" else ["IC_FLASHCOUNT", "CG_FLASHCOUNT"])
    if "dfi.opt" in cfg:
        fields.extend("V PH MU QCLOUD QRAIN QICE TSK HFX T2 RAINC RAINNC".split())
    if "fdda.obs_nudge_opt" in cfg or "stoch.sppt" in cfg:
        fields.extend(["V", "MU", "PH"])
    if "domains.vortex_following" in cfg:
        fields.extend(["HGT", "XLAT", "XLONG"])
    return dict.fromkeys(fields, 0.0)


def plan(spec):
    name, base, changes, builds, dp = normalize(spec)
    slug = name.lower()
    ideal = base in IDEAL
    nested = base in ("N3", "N3T")
    count = 3 if base == "N3T" else 2 if nested else 1
    moving = "domains.vortex_interval" in changes
    guard = spec.get("preview_guard")
    restrictions = []
    # Keep renamed variants subject to the same mutation requirement.
    unconfirmed = {"physics.bl_mynn_edmf_mom": 0, "physics.clos_choice": 2, "physics.mp_tend_lim": 0.01}
    if name in {"MYNNM0", "GFC2", "G3C2", "MPLIM01"} or any(
            wrf._parse_scalar_value(changes[k]) == unconfirmed[k] for k in changes.keys() & unconfirmed.keys()):
        restrictions.append("activation unconfirmed pending mutation evidence")
    tiles = changes.pop("run.tiles", None)
    stations = changes.pop("output.tslist", None)
    restart = "time_control.restart_interval" in changes
    inputs = ["wrfinput_d01", "input_sounding" if ideal else "wrfbdy_d01"]
    runner = ["run.steps=0"]
    copies = []
    for src, dest in [(stations, "tslist"), (spec.get("observations"), "OBS_DOMAIN101")]:
        if src:
            if not (ROOT / src).is_file():
                raise ValueError(f"missing {src}")
            copies.append(f"{src}:{dest}")
            inputs.append(dest)
    if copies:
        runner.append("run.copy=" + ",".join(copies))
    if nested:
        if "domains.max_dom" not in changes:
            raise ValueError(f"{base} requires domains.max_dom={count}")
        parents = tuple(map(int, changes["domains.parent_id"].split(","))) if "domains.parent_id" in changes else None
        if parents and parents not in ((0, *range(1, count)), (1, *range(1, count))):
            raise ValueError("sibling layout needs two nonoverlapping child inputs; N3 and N3T only provide a chain")
        if moving and restart:
            raise ValueError("CPPWRF cannot resume a vortex-following nest")
        if moving:
            restrictions.append("moving nest requires a vortex-following WRF build")
        restrictions.append(f"{base} nested references are preview only")
        inputs.extend(f"wrfinput_d{d:02d}" for d in range(2, count + 1))
    elif base == "EM_SQUALL2D_X":
        runner.append("run.wrf=/w/wrf/WRF-4.8.0-r4-ideal0/wrf_em_squall2d_x.exe")
    duration = changes.setdefault("time_control.run_seconds", "3600")
    if restart and duration != "3600":
        raise ValueError("restart requires a one-hour forecast")
    if spec.get("compare") and (restart or nested):
        raise ValueError("compare requires a straight single-domain run")
    label = "10m" if duration == "600" else "1h"
    changes["time_control.history_interval_s"] = "0" if "time_control.history_interval" in changes else "600"
    if restart:
        changes["time_control.restart_interval_s"] = "0"
    if nested:
        changes["time_control.frames_per_outfile"] = "10000"
        for key, value in changes.items():
            group, opt = key.split(".")
            section, _, entries = wrf.REGISTRY_DEFAULTS[opt]
            if section == group and entries == "max_domains" and "," not in value:
                changes[key] = ",".join([value] * count)
    if guard:
        restrictions.append(f"{guard} {GUARDS[guard]}")
    p = Plan(name, "", [], [], [], [], LICENSE + '"""WRF 4.8.0 variant of ' + base +
             ' (tools/reffactory)."""\nfrom cases.common import WR\n\nCASES = [\n', [], tuple(inputs), restrictions,
             restart, tuple(spec.get("compare", ())))
    names = []
    prefix = "ideal" if ideal else "real"
    for build in builds:
        suffix = "r8_fp64_cpu_1h" if build == "cpu_dp" else "fp32_cpu_1h"
        template = IDEAL[base][1] if ideal else f"real_{base.lower()}_{suffix}"
        if template in ("real_p3_r8_fp64_cpu_1h", "real_g2_r8_fp64_cpu_1h"):
            template = template.replace("_cpu_", "_cuda_")
        # N3T20 r4 also reads the N3T r8 inputs, here with the original 60 s clock.
        if base == "N3T":
            template = "real_n3t_r8_fp64_cpu_1h"
        row = next((c for c in CASES if c[0] == template), None)
        if not row:
            raise ValueError(f"no {build} base for {base}")
        _, _, cfg, sets, output, seconds, tol = row
        ini = configparser.ConfigParser(interpolation=None)
        ini.read(ROOT / cfg)
        if ini.get("run", "case") != (base.lower() if ideal else "real") or (
                not ideal and (seconds != 3600 or ini.getint("time", "dt") != 60)):
            raise ValueError(f"unexpected base configuration {cfg}")
        if ideal:
            base_dir = f"/w/wrf_runs/base_{IDEAL[base][2]}R4"
        else:
            base_dir = "wrf_runs/" + Path(output["d01"] if nested else output).parent.name
            p.data.extend(t for t in DATA[template].split(",") if t != "v05_suite_refs.tar")
        raw = snapshot(base, base_dir, restrictions)
        text = variant(raw, changes)
        parsed = wrf.parse_namelist(text)
        for group, opt in (("physics", "bl_pbl_physics"), ("dynamics", "gwd_opt"), ("fdda", "grid_sfdda")):
            check_scheme(f"{group}.{opt}", parsed.get(group, {}).get(opt, []))
        if base == "G2" and parsed["dynamics"].get("gwd_opt") != [1]:
            raise ValueError("G2 requires gwd_opt=1")
        physics = parsed.get("physics", {})
        domains = parsed["domains"]
        adaptive = any(domains.get("use_adaptive_time_step", []))
        if 5 in physics.get("cu_physics", []) and 16 in physics.get("clos_choice", []):
            raise ValueError("WRF cu_physics=5 with clos_choice=16 is undefined")
        if tiles and any(parsed.get("fdda", {}).get("obs_nudge_opt", [])):
            raise ValueError("run.tiles is unsupported with observation nudging")
        if any(parsed["time_control"].get("nwp_diagnostics", [])):
            if adaptive and -1 in domains.get("max_time_step", [-1]):
                raise ValueError("blocked: max_time_step=-1 not resolved in NWP diagnostics, see AUD backlog")
            if build == "cpu_sp" and set(physics.get("mp_physics", [])) != {6}:
                raise ValueError("FP32 NWP diagnostics require mp_physics=6")
        if adaptive and not all(domains.get("step_to_output_time", [True])):
            raise ValueError("adaptive plans require step_to_output_time=.true. for exact history alarms")
        urban = physics.get("sf_urban_physics", [0])
        lightning = physics.get("lightning_option", [])
        if tiles and (any(u in (2, 3) for u in urban) or any(lightning)):
            raise ValueError("run.tiles is unsupported with BEP, BEP+BEM or lightning")
        if set(urban) != ({2} if base == "BP4" else {0}):
            raise ValueError("sf_urban_physics must match urban-prepared inputs (only BP4 supports mode 2)")
        # Match BP4R, OB1R and IEVR. Observation tendencies are recomputed on every restart.
        segment = restart and (base == "BP4" or adaptive or 2 in lightning
                               or any(parsed.get("fdda", {}).get("obs_nudge_opt", []))
                               or any(parsed.get("dynamics", {}).get("zadvect_implicit", [])))
        if segment and "time_control.history_interval" in changes:
            raise ValueError("omit history_interval for segmented runs: overlap requires history_interval_s=600")
        original = translate(variant(raw, {}), base)
        updated = translate(text, base, guard, moving, p.messages)
        overrides = {k: v for k, v in updated.items() if original.get(k) != v}
        if tiles:
            overrides["run.tiles"] = tiles
        if stations:
            overrides["output.max_ts_locs"] = changes["domains.max_ts_locs"]
        if restart:
            overrides.pop("restart.interval", None)
            overrides["suite.restart_at"] = "1800"
        if not overrides:
            raise ValueError(f"{name}: no effective CPPWRF change")
        for key in original.keys() - updated.keys():
            if ini.has_option(*key.split(".", 1)):
                raise ValueError(f"{name}: cannot remove inherited {key} with --set")
        flavor = "r4" if build == "cpu_sp" else precision(updated) if dp == "auto" else dp
        run = f"run_{name}_{flavor}"
        p.namelist = p.namelist or text
        p.namelists[run] = text
        p.builds[run] = build
        p.base_dirs[run] = Path(base_dir).name
        if not nested and any((p.base_dirs[run], n) not in BASE_INPUTS for n in inputs if n in NETCDF_INPUTS):
            restrictions.append(f"{p.base_dirs[run]} has no trusted input digests")
        p.refs.append(" ".join([f"{name}_{flavor}", base_dir, flavor,
                                *(f"{k}={v}" for k, v in changes.items()), *runner, *(["run.segment=1800"] if segment else [])]))
        refs = output if nested else {"d01": output}
        paths = {d: f"{run}/{Path(o).name}" for d, o in refs.items()}
        p.outputs.extend(paths.values())
        reference = (f'{{d: f"{{WR}}/{run}/wrfout_{{d}}_2026-10-12_00:00:00" for d in {tuple(paths)!r}}}'
                     if nested else f'f"{{WR}}/{paths["d01"]}"')
        fields = comparisons(updated, spec.get("compare", []))
        if ideal:
            fields.update(tol)
        if nested:
            fields = {f"{d}.{k}": v for d in paths for k, v in fields.items()}
        paths_set = ["case.sounding_file={WR}/" + run + "/input_sounding"] if ideal else ["real.dir={WR}/" + run]
        if nested or ini.has_option("phys", "table_dir"):
            paths_set.append("phys.table_dir={WR}/" + run)
        if stations:
            paths_set.append("output.tslist={WR}/" + run + "/tslist")
        extras = {k: v for k, v in (s.split("=", 1) for s in sets)
                  if k not in ("real.dir", "phys.table_dir", "case.sounding_file")}
        if spec.get("compare"):
            if any(fields.values()):
                raise ValueError("compare requires zero tolerances")
            extras["suite.require_vars"] = ",".join(dict.fromkeys(spec["compare"]))
        extras.update({"run.run_time": duration, "output.out_interval": updated["output.out_interval"],
                       "output.diag_interval": updated["output.diag_interval"], **overrides})
        args = [f'f"{s}"' for s in paths_set] + [repr(f"{k}={v}") for k, v in extras.items()]
        cpu = f"{prefix}_{slug}_{flavor}_fp64_cpu_{label}" if build == "cpu_dp" else f"{prefix}_{slug}_fp32_cpu_{label}"
        gpu = cpu.replace("_cpu", "_cuda") if build == "cpu_dp" else _id_name(cpu)
        p.cpu.append(cpu)
        p.gpu.append(gpu)
        for case, binary in [(cpu, build), (gpu, BUILDS[build])]:
            if binary == "cuda_sp_id":
                p.source += f"    # {case} (cuda_sp_id) derived by the suite\n"
                continue
            names.append(case)
            p.source += (f'    ("{case}", "{binary}", "{cfg}",\n'
                         f'     [{", ".join(args)}],\n'
                         f'     {reference}, {duration}, {fields!r}),\n')
    p.source += "]\n\n# the data tars (tests/verify/vm_data.txt) each case reads\nDATA = {\n"
    p.source += "".join(f"    {n!r}: {p.tar!r},\n" for n in names) + "}\n"
    if any(c[0].startswith(f"{prefix}_{slug}_") for c in CASES) or p.tar in (VERIFY / "vm_data.txt").read_text().splitlines():
        raise ValueError(f"existing suite tag or data tar for {name}")
    return p
