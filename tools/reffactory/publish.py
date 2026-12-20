# SPDX-License-Identifier: GPL-3.0-or-later
"""Stage portable wrfref assets and manage data-v3 publication and recovery."""
import fcntl
import gzip
import hashlib
import importlib.util
import io
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
from contextlib import ExitStack, contextmanager
from datetime import datetime, timedelta
from pathlib import Path
from types import SimpleNamespace

from . import BASE_INPUTS, HERE, NETCDF_INPUTS, OBS, REPO, ROOT, TS, VERIFY, wrf

SCRATCH = Path.home() / "cppwrf_scratch"
META = ("INDEX.tsv.gz", "TARS.txt", "SHA256SUMS")
GENERATORS = {
    "verified_combos": ("data/verified_combos.txt",),
    "verified_options": ("data/verified_options.txt",),
    "claims": ("docs/STATUS.md", "docs/USER_GUIDE.md"),
}


def run(cmd):
    subprocess.run(cmd, cwd=ROOT, check=True)


def download(tag, target, patterns):
    return ["gh", "release", "download", tag, "-R", REPO, "-D", str(target),
            *(x for p in patterns for x in ("-p", p))]


def metadata(folder):
    run(download("data-v3", folder, META))
    return read_metadata(folder)


def read_metadata(folder):
    return [gzip.decompress((folder / META[0]).read_bytes()).decode(),
            *((folder / n).read_text() for n in META[1:])]


@contextmanager
def locked(locks):
    with ExitStack() as stack:
        for tag in ("data-v1", "data-v3"):
            lock = stack.enter_context((locks / (tag + ".lock")).open("a"))
            fcntl.flock(lock, fcntl.LOCK_EX)
        yield


def asset_ids():
    """Pin the identities before reading the bytes. Replacements get new IDs."""
    api = f"repos/{REPO}/releases"
    release = subprocess.check_output(["gh", "api", api + "/tags/data-v3", "--jq", ".id"], text=True)
    lines = subprocess.check_output(["gh", "api", "--paginate", f"{api}/{int(release)}/assets",
                                     "--jq", ".[] | [.name,.id] | @tsv"], text=True)
    return {name: int(asset) for name, asset in (line.split("\t") for line in lines.splitlines())
            if name in META}


def preserve(asset, name, suffix):
    # Never delete or overwrite by name, even if another publisher ignores our locks.
    run(["gh", "api", "--method", "PATCH", f"repos/{REPO}/releases/assets/{asset}",
         "-f", f"name={name}.{suffix}", "--silent"])


def upload(*paths):
    run(["gh", "release", "upload", "data-v3", "-R", REPO, *map(str, paths)])


def validate_metadata(index, tars, sums):
    """Check the relationships available without downloading all existing parts."""
    if not all(text.endswith("\n") for text in (index, tars, sums)):
        raise ValueError("unexpected data-v3 metadata layout")
    parts = {}
    for line in sums.splitlines():
        digest, part = line.split()
        if part in parts or not re.fullmatch("[0-9a-f]{64}", digest):
            raise ValueError("duplicate or invalid SHA256SUMS entry")
        parts[part] = digest
    archives = set()
    for line in tars.splitlines():
        name, size, digest, count = line.split()
        size, count = int(size), int(count)
        if (name in archives or not re.fullmatch(r"[A-Za-z0-9_.-]+\.tar", name)
                or not re.fullmatch("[0-9a-f]{64}", digest) or size <= 0
                or not 1 <= count <= 1000 or (size - 1) // (512 * 1024**2) + 1 != count):
            raise ValueError("duplicate or invalid TARS entry")
        archives.add(name)
        for i in range(count):
            piece = parts.pop(f"{name}.part{i:03d}", None)
            if not piece or count == 1 and piece != digest:
                raise ValueError("TARS and SHA256SUMS disagree")
    indexed, members = set(), set()
    for line in index.splitlines():
        name, kind, path, link = line.split("\t")
        if (not path or (name, path) in members or kind not in ("0", "1", "2", "5")
                or bool(link) != (kind in ("1", "2"))):
            raise ValueError("duplicate or invalid INDEX entry")
        indexed.add(name)
        members.add((name, path))
    if parts or indexed != archives:
        raise ValueError("inconsistent data-v3 metadata, recover first")
    return archives


def sync_directory(folder):
    fd = os.open(folder, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def sync_backup(backup):
    def sync_tree(folder):
        for path in folder.iterdir():
            if path.is_dir():
                sync_tree(path)
            else:
                with path.open("rb") as stream:
                    os.fsync(stream.fileno())
        sync_directory(folder)

    sync_tree(backup)
    sync_directory(backup.parent)


def clear_pending(pending):
    pending.unlink()
    sync_directory(pending.parent)


def mark_pending(backup, pending):
    # Publish the key atomically before the first live rename, including during
    # recovery of a transaction from an older version of the tool.
    key = backup / "key"
    key.write_text(backup.name)
    sync_backup(backup)
    os.link(key, pending)
    sync_directory(pending.parent)


def recover(key, locks):
    """Restore only absent assets or the exact candidates from this transaction."""
    if not re.fullmatch(r"rf-backup-[a-z0-9_]+", key):
        raise ValueError("invalid backup key")
    backup = locks / key
    with locked(locks), tempfile.TemporaryDirectory(dir=backup) as tmp:
        pending = locks / "rf-pending"
        if pending.exists() and pending.read_text() != key:
            raise ValueError("another recovery is pending")
        original_rows = read_metadata(backup / "live")
        candidates = read_metadata(backup)
        validate_metadata(*original_rows)
        validate_metadata(*candidates)
        if not all(new.startswith(old) for old, new in zip(original_rows, candidates)):
            raise ValueError("backup metadata does not match candidate baseline")
        work = Path(tmp)
        ids = asset_ids()
        replace = []
        for name in META:
            original = (backup / "live" / name).read_bytes()
            candidate = (backup / name).read_bytes()
            if name in ids:
                run(download("data-v3", work, [name]))
                current = (work / name).read_bytes()
                if current == original:
                    continue
                if current != candidate:
                    raise ValueError(f"unrelated edit to {name}, reconcile manually")
            replace.append(name)
        if not pending.exists():
            mark_pending(backup, pending)
        for name in replace:
            if name in ids:
                preserve(ids[name], name, "failed-" + work.name)
            upload(backup / "live" / name)
        validate_metadata(*metadata(work / "check"))
        if any((work / "check" / n).read_bytes() != (backup / "live" / n).read_bytes() for n in META):
            raise ValueError("restoration read-back differs")
        clear_pending(pending)


def register(work, rows, locks):
    """Merge new rows only, under both the shared and release-specific locks."""
    with locked(locks):
        pending = locks / "rf-pending"
        if pending.exists():
            raise ValueError(f"recovery pending: {pending.read_text()}, review backup before restoring")
        ids = asset_ids()
        if ids.keys() != set(META):
            raise ValueError("missing data-v3 metadata, recover first")
        live = metadata(work / "live")
        archives = validate_metadata(*live)
        duplicates = archives.intersection(rows)
        if duplicates:
            raise ValueError(f"already registered: {sorted(duplicates)}")
        merged = [old + "".join(row[i] for row in rows.values()) for i, old in enumerate(live)]
        validate_metadata(*merged)
        for i, filename in enumerate(META):
            payload = merged[i].encode()
            (work / filename).write_bytes(gzip.compress(payload, mtime=0) if i == 0 else payload)
        parts = sorted(work / line.split()[1] for _, _, sums in rows.values() for line in sums.splitlines())
        if not parts or parts != sorted(work.glob("*.tar.part*")) or any(p.is_symlink() for p in parts):
            raise ValueError("staged parts do not match reviewed archives")
        upload(*parts)
        if metadata(work / "before") != live or asset_ids() != ids:
            raise ValueError("data-v3 changed during upload, inspect unregistered parts")
        backup = Path(tempfile.mkdtemp(dir=locks, prefix="rf-backup-"))
        shutil.copytree(work / "live", backup / "live")
        for name in META:
            shutil.copyfile(work / name, backup / name)
        hint = f"Recovery after review: python3 -m tools.reffactory.recover {backup.name} --go"
        print(hint, flush=True)
        mark_pending(backup, pending)
        try:
            expected = live.copy()
            for i, name in enumerate(META):  # publish SHA256SUMS last
                if i and metadata(work / f"check-{i}") != expected:
                    raise ValueError("concurrent metadata change")
                preserve(ids[name], name, backup.name)
                upload(work / name)
                expected[i] = merged[i]
            if metadata(work / "after") != merged:
                raise ValueError("data-v3 read-back differs")
            clear_pending(pending)
        except Exception as exc:
            raise ValueError(f"partial data-v3 publication possible. {hint}") from exc


def materialize(runs):
    """Portable archives use direct relative links to regular files in sibling bases."""
    regular, links = set(), {}
    for path in runs.rglob("*"):
        if path.is_symlink():
            target = path.readlink()
            if target.is_absolute():
                raise ValueError("absolute portable link")
            # Accept ../base_*/file but never walk above the extraction root,
            # even if a later component would lead back into it.
            dest = path.parent
            for part in target.parts:
                if part == ".." and dest == runs:
                    raise ValueError("escaping portable link")
                dest = dest.parent if part == ".." else dest / part
            if target != Path(os.path.relpath(dest, path.parent)):
                raise ValueError("indirect portable link")
            links[path] = dest
        elif path.is_file():
            regular.add(path)
    if not regular.issuperset(links.values()):
        raise ValueError("portable link must target an extracted regular file")
    for path, dest in links.items():
        path.unlink()
        shutil.copyfile(dest, path)


def inventory(output, parsed, restart):
    """History alarms and restart seed consumed by this case, in filename order."""
    path = Path(output)
    start = datetime.fromisoformat(path.name.split("_", 2)[2])
    seconds, = parsed["time_control"]["run_seconds"]

    def stamp(offset):
        return (start + timedelta(seconds=offset)).isoformat(sep="_")

    frames = [stamp(t) for t in range(0, seconds + 1, 600)]
    files = {path: frames}
    if restart:
        files[path.with_name("wrfrst_" + path.name.split("_")[1] + "_" + stamp(1800))] = [stamp(1800)]
        if any(parsed["domains"].get("use_adaptive_time_step", [])):
            files[path] = frames[:4]
            files[path.with_name(path.name[:-19] + frames[4])] = frames[4:]
    return files


Z, Y, X = "bottom_top", "south_north", "west_east"
ZS, YS, XS = Z + "_stag", Y + "_stag", X + "_stag"
WINDS = {"U": (Z, Y, XS), "V": (Z, YS, X), "W": (ZS, Y, X)}


def check_times(nc, name, stamps):
    times = nc.variables[name]
    if (times.dimensions != ("Time", "DateStrLen") or times.shape != (len(stamps), 19)
            or times.dtype != "S1" or times[:].tobytes() != "".join(stamps).encode("ascii")):
        raise ValueError(f"unexpected {name}")


def check_fields(nc, names, dims, kinds="f"):
    for name in names.split():
        var = nc.variables[name]
        if var.dimensions != ("Time", *dims) or var.dtype.kind not in kinds:
            raise ValueError(f"unexpected field {name}")


def check_written(nc):
    import numpy as np

    # Keep memory bounded to one record, including for split histories.
    for name, var in nc.variables.items():
        if var.dtype.kind not in "fiu":
            continue
        records = range(var.shape[0]) if var.ndim else [()]
        for index in records:
            values = var[index]
            if np.ma.is_masked(values) or not np.isfinite(values).all():
                raise ValueError(f"incomplete field {name}")


def check_grid(nc, domains):
    for dim, key in ((Z, "e_vert"), (Y, "e_sn"), (X, "e_we")):
        size = domains[key][0]
        attr = dim.upper().replace("_", "-") + "_GRID_DIMENSION"
        if (len(nc.dimensions[dim]) != size - 1 or len(nc.dimensions[dim + "_stag"]) != size
                or nc.getncattr(attr) != size):
            raise ValueError(f"unexpected {dim} grid")
    for key in ("dx", "dy"):
        if nc.getncattr(key.upper()) != domains[key][0]:
            raise ValueError(f"unexpected {key}")


def check_initial(nc, parsed):
    import numpy as np

    if nc.GWD_OPT != parsed["dynamics"].get("gwd_opt", [0])[0]:
        raise ValueError("unexpected input GWD_OPT")
    surface = parsed["physics"]["sf_surface_physics"][0]
    # real_case.cpp accepts Noah and Noah-MP inputs interchangeably.
    if nc.SF_SURFACE_PHYSICS != surface and {surface, nc.SF_SURFACE_PHYSICS} != {2, 4}:
        raise ValueError("unexpected input SF_SURFACE_PHYSICS")

    # Required state in wrf_readers.cpp, real_case.cpp and real_physics.cpp.
    check_fields(nc, "T00 P00 TLP TISO TLP_STRAT P_STRAT P_TOP CF1 CF2 CF3 CFN CFN1", ())
    if not (nc["P_TOP"][0] == parsed["domains"]["p_top_requested"][0]
            and nc["T00"][0] >= 100 and nc["P00"][0] >= 10000):
        raise ValueError("unexpected base state")
    check_fields(nc, "ZNW C1F C2F C3F C4F", (ZS,))
    if (nc["C1F"][0, 0] != 1 or getattr(nc, "USE_THETA_M", 1) != 1
            or getattr(nc, "MAP_PROJ", None) == 6
            or any(key in nc.variables and nc[key][0] != 0 for key in ("U_FRAME", "V_FRAME"))):
        raise ValueError("unsupported real initialization")
    if nc["TISO"][0] != parsed["dynamics"].get("iso_temp", [200])[0]:
        raise ValueError("unexpected TISO")
    categories = getattr(nc, "NUM_LAND_CAT", 0)
    if not 1 <= categories <= 1000:
        categories = 20 if getattr(nc, "MMINLU", "").startswith("MODIFIED_IGBP_MODIS_NOAH") else 24
    if categories != parsed["physics"].get("num_land_cat", [21])[0]:
        raise ValueError("unexpected NUM_LAND_CAT")
    check_fields(nc, "ZNU DN DNW RDN RDNW FNM FNP C1H C2H C3H C4H", (Z,))
    check_fields(nc, "MUB MU HGT XLAT XLONG F E SINALPHA COSALPHA MAPFAC_MX MAPFAC_MY "
                     "LU_INDEX SEAICE SNOW SNOWC SNOALB TSK TMN VEGFRA SHDMAX SHDMIN LAI", (Y, X))
    check_fields(nc, "ISLTYP", (Y, X), "i")
    soil = nc["ISLTYP"][0]
    land = nc["LU_INDEX"][0]
    # LANDUSE rounds to the nearest category, with zero mapped to water.
    if ((land <= -0.5) | (land >= categories + 0.5)).any():
        raise ValueError("out of range LU_INDEX")
    if ((soil < 1) | (soil > parsed["physics"].get("num_soil_cat", [16])[0])).any():
        raise ValueError("out of range ISLTYP")
    check_fields(nc, "MAPFAC_UX MAPFAC_UY", (Y, XS))
    check_fields(nc, "MAPFAC_VX MAPFAC_VY MF_VX_INV", (YS, X))
    check_fields(nc, "T THM P PB ALB QVAPOR", (Z, Y, X))
    check_fields(nc, "PH PHB", (ZS, Y, X))
    if len(nc.dimensions["soil_layers_stag"]) != parsed["physics"]["num_soil_layers"][0]:
        raise ValueError("unexpected soil layers")
    check_fields(nc, "TSLB SMOIS", ("soil_layers_stag", Y, X))
    physics = parsed["physics"]
    check_fields(nc, "DZS", ("soil_layers_stag",))
    if physics["sf_surface_physics"][0] in (1, 3):
        check_fields(nc, "ZS", ("soil_layers_stag",))
    if physics.get("usemonalb", [False])[0]:
        check_fields(nc, "ALBBCK", (Y, X))
    if physics["sf_surface_physics"][0] == 7 or any(
            physics.get(key, [0])[0] == 1 for key in ("fractional_seaice", "sst_update", "sst_skin")):
        check_fields(nc, "SST", (Y, X))
    if parsed["dynamics"].get("gwd_opt", [0])[0] == 1:
        check_fields(nc, "CON OA1 OA2 OA3 OA4 OL1 OL2 OL3 OL4 VAR ELVMAX", (Y, X))
        var, peak = nc["VAR"][0], nc["ELVMAX"][0]
        if not np.array_equal(peak, nc["HGT"][0] + 3 * var):
            raise ValueError("expected ELVMAX = HGT + 3 VAR")
        if not ((var > 0) & (peak > 50)).any():
            raise ValueError("ineffective GWDO terrain")


def check_boundary(nc, parsed, start):
    tc = parsed["time_control"]
    interval = tc["interval_seconds"][0]
    count = len(nc.dimensions["Time"])
    if interval <= 0 or count * interval < tc["run_seconds"][0]:
        raise ValueError("insufficient boundary coverage")
    if len(nc.dimensions["bdy_width"]) != parsed["bdy_control"]["spec_bdy_width"][0]:
        raise ValueError("unexpected boundary width")
    # A single record can span the whole run. Times alone cannot prove its interval.
    stamps = [(start + timedelta(seconds=i * interval)).isoformat(sep="_") for i in range(count + 1)]
    check_times(nc, "Times", stamps[:-1])
    check_times(nc, "md___thisbdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_", stamps[:-1])
    check_times(nc, "md___nextbdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_", stamps[1:])
    if "BDYFRQ" in nc.ncattrs() and nc.BDYFRQ != interval:
        raise ValueError("unexpected BDYFRQ")
    state = {**WINDS, "PH": (ZS, Y, X), "T": (Z, Y, X), "MU": (Y, X), "QVAPOR": (Z, Y, X)}
    for name, dims in state.items():
        for axis, along in (("X", dims[-2]), ("Y", dims[-1])):
            fields = " ".join(f"{name}_{prefix}{axis}{side}" for prefix in ("B", "BT") for side in "SE")
            check_fields(nc, fields, ("bdy_width", *dims[:-2], along))


def check_history(nc, parsed, start, stamps, build, compare, real):
    domains = parsed["domains"]
    dt = (domains["time_step"][0] + domains.get("time_step_fract_num", [0])[0]
          / domains.get("time_step_fract_den", [1])[0])
    if nc.DT != dt:
        raise ValueError("unexpected DT")
    title = nc.TITLE.upper()
    if "CPPWRF" in title or not re.search(r"\bWRF\b", title):
        raise ValueError("expected WRF history TITLE")
    size = {"cpu_dp": 8, "cpu_sp": 4}[build]
    for name, var in nc.variables.items():
        if var.dtype.kind == "f" and var.dtype.itemsize != size:
            raise ValueError(f"unexpected history precision for {name}")
    for name in compare:
        if name not in nc.variables:
            raise ValueError(f"missing comparison field {name}")
    check_fields(nc, "T THM P PB", (Z, Y, X))
    if real:
        check_fields(nc, "QVAPOR", (Z, Y, X))
    check_fields(nc, "PH PHB", (ZS, Y, X))
    check_fields(nc, "MU MUB", (Y, X))
    xtime = nc.variables["XTIME"]
    minutes = [(datetime.fromisoformat(t) - start).total_seconds() / 60 for t in stamps]
    if (xtime.dimensions != ("Time",) or xtime.dtype.kind != "f"
            or xtime[:].tolist() != minutes):
        raise ValueError("unexpected XTIME")
    if parsed["dynamics"].get("gwd_opt") == [1]:
        check_fields(nc, "DUSFCG DVSFCG", (Y, X))
        if not any(nc[name][i].any() for i, minute in enumerate(minutes) if minute > 0
                   for name in ("DUSFCG", "DVSFCG")):
            raise ValueError("no post-initial GWDO stress")
    for group, keys in (
        ("physics", "mp_physics ra_lw_physics ra_sw_physics sf_sfclay_physics sf_surface_physics "
                    "bl_pbl_physics cu_physics sf_urban_physics radt bldt cudt"),
        ("dynamics", "diff_opt km_opt gwd_opt tke_adv_opt"),
    ):
        for key in keys.split():
            if key in parsed[group] and nc.getncattr(key.upper()) != parsed[group][key][0]:
                raise ValueError(f"unexpected {key.upper()}")


def validate_records(path, stamps, parsed, *, real, build, compare):
    import netCDF4

    tc = parsed["time_control"]
    start = datetime(*(tc.get("start_" + key, [0])[0]
                       for key in ("year", "month", "day", "hour", "minute", "second")))
    origin = start.isoformat(sep="_")
    try:
        with netCDF4.Dataset(path, "r") as nc:
            nc.set_auto_chartostring(False)
            check_grid(nc, parsed["domains"])
            history = path.name.startswith("wrfout_")
            if (history or path.name in NETCDF_INPUTS) and nc.START_DATE != origin:
                raise ValueError("unexpected START_DATE")
            if (history or "SIMULATION_START_DATE" in nc.ncattrs()) and nc.SIMULATION_START_DATE != origin:
                raise ValueError("unexpected SIMULATION_START_DATE")
            if path.name == "wrfbdy_d01":
                check_boundary(nc, parsed, start)
                check_written(nc)
                return
            check_times(nc, "Times", [origin] if path.name == "wrfinput_d01" else stamps)
            for wind, dims in WINDS.items():
                for suffix in ("_1", "_2") if path.name.startswith("wrfrst_") else ("",):
                    check_fields(nc, wind + suffix, dims)
            if history:
                check_history(nc, parsed, start, stamps, build, compare, real)
            elif path.name.startswith("wrfrst_") and real:
                check_fields(nc, "THM_1 THM_2 QVAPOR", (Z, Y, X))
                check_fields(nc, "PH_1 PH_2", (ZS, Y, X))
                check_fields(nc, "MU_1 MU_2", (Y, X))
            elif path.name == "wrfinput_d01" and real:
                check_initial(nc, parsed)
            check_written(nc)
    except (OSError, RuntimeError, AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"invalid NetCDF inventory or clock for {path.name}") from exc


def check_input_digest(plan, path, digest):
    if path.name in NETCDF_INPUTS:
        base = plan.base_dirs[path.parent.name]
        if BASE_INPUTS.get((base, path.name)) != digest:
            raise ValueError(f"untrusted base input {base}/{path.name}")


def stage(plans, tag, work, checkout):
    # Use the data repo's portable-refs primitives. Its CLI only knows a fixed set of port names.
    spec = importlib.util.spec_from_file_location("stage_port_refs", checkout / "ci/stage_port_refs.py")
    port = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(port)
    assets, runs = work / "assets", work / "wrf_runs"
    runs.mkdir()
    run(download("wrfref", assets, [tag + "-refs.tar.part*", tag + "-refs_md5.txt"]))
    parts, manifest = port.inputs(assets, tag)
    port.unpack(parts, manifest, runs)
    materialize(runs)
    checked = {line.split()[1] for line in manifest.read_text().splitlines()}
    for plan in plans:
        plan.output_digests.clear()
        for output in plan.outputs:
            folder = (runs / output).parent
            if output not in checked or not all((folder / n).is_file() for n in plan.inputs):
                raise ValueError(f"missing checked output or inputs for {output}")
            actual = wrf.parse_namelist((folder / "namelist.input").read_text())
            preview = plan.namelists[folder.name]
            parsed = wrf.parse_namelist(preview)
            if actual != parsed or "!" in preview or "#" in preview:
                raise ValueError(f"unexpected namelist for {output}, check base snapshot")
            files = inventory(output, parsed, plan.restart)
            # WRF may also leave a final restart which the suite does not pack.
            if plan.restart:
                final = Path(output.replace("wrfout_", "wrfrst_")[:-8] + "01:00:00")
                if (runs / final).exists():
                    files[final] = [final.name[-19:]]
            present = {p.relative_to(runs) for p in folder.iterdir()
                       if p.name.startswith(("wrfout_", "wrfrst_"))}
            if present != files.keys() or any(str(p) not in checked for p in files):
                raise ValueError(f"incomplete manifest or unexpected output inventory for {output}")
            files.update({Path(output).with_name(n): None for n in plan.inputs if n in NETCDF_INPUTS})
            for rel, stamps in files.items():
                validate_records(runs / rel, stamps, parsed, real="wrfbdy_d01" in plan.inputs,
                                 build=plan.builds[folder.name], compare=plan.compare)
                with (runs / rel).open("rb") as stream:
                    digest = hashlib.file_digest(stream, "sha256").hexdigest()
                check_input_digest(plan, rel, digest)
                plan.output_digests[str(rel)] = digest
            # Never publish free text from a remote namelist. Break hard links
            # before installing the reviewed preview, even for shared inputs.
            nl = folder / "namelist.input"
            nl.unlink()
            nl.write_text(preview)
    return runs, port


# WRF 4.8.0 run tables, ideal soundings and suite myoutfields variants.
ANCILLARY = {}
for line in (HERE / "ancillary.sha256").read_text().splitlines():
    digest, filename = line.split()
    ANCILLARY.setdefault(filename, set()).add(digest)
# The FP32 run_P9 and FP64 run_P9_r8 use different output lists.
OUTFIELDS = {variant: ANCILLARY.pop("myoutfields.txt." + variant) for variant in ("standard", "P56", "P9", "G2")}
OUTPUT_VARIANTS = {"run_G2_r8": "G2", "run_G2_cpu_sp": "G2",
                   "run_P5_r8_1h": "P56", "run_P6_r8": "P56", "run_P9_r8": "P9"}
TABLES = ANCILLARY.keys() - {"input_sounding"}


def expected_digests(plan, path):
    if path.name in NETCDF_INPUTS or path.name.startswith(("wrfout_", "wrfrst_")):
        digest = plan.output_digests.get(str(path.relative_to("wrf_runs")))
        if not digest:
            raise ValueError("missing staged NetCDF digest")
        check_input_digest(plan, path, digest)
        return {digest}
    if path.name == "myoutfields.txt":
        return OUTFIELDS[OUTPUT_VARIANTS.get(plan.base_dirs[path.parent.name], "standard")]
    if path.name in ("RRTMG_LW_DATA", "RRTMG_SW_DATA"):
        suffix = {"cpu_dp": "_DBL", "cpu_sp": ""}[plan.builds[path.parent.name]]
        return ANCILLARY[path.name + suffix]
    if path.name == "namelist.input":
        return {hashlib.sha256(plan.namelists[path.parent.name].encode()).hexdigest()}
    if path.name in ("tslist", "OBS_DOMAIN101"):
        src = ROOT / (TS if path.name == "tslist" else OBS)
        return {hashlib.sha256(src.read_bytes()).hexdigest()}
    return ANCILLARY.get(path.name)


class Parts(io.RawIOBase):
    """Stream the exact split archive without collecting model files in memory."""
    def __init__(self, paths, stack):
        self.files = (stack.enter_context(path.open("rb")) for path in paths)
        self.current = next(self.files, None)

    def readable(self):
        return True

    def readinto(self, buffer):
        while self.current:
            n = self.current.readinto(buffer)
            if n:
                return n
            self.current.close()
            self.current = next(self.files, None)
        return 0


def required_tables(physics):
    """Run-directory inputs for the selected real-data schemes."""
    tables = {"LANDUSE.TBL"}
    land = set(physics["sf_surface_physics"])
    if land & {2, 3, 7}:  # Noah, RUC, Pleim-Xiu (Noah LSMINIT)
        tables.update(("GENPARM.TBL", "SOILPARM.TBL", "VEGPARM.TBL"))
    if 4 in land:
        tables.add("NoahmpTable.TBL")
    if any(physics.get("sf_urban_physics", [])):
        tables.add("URBPARM.TBL")  # BP4
    mp = set(physics["mp_physics"])
    if 5 in mp:
        tables.add("ETAMPNEW_DATA.expanded_rain")
    if mp & {8, 28}:
        tables.update(("freezeH2O.dat", "qr_acr_qg_V4.dat", "qr_acr_qsV2.dat"))
    if 28 in mp:
        tables.add("CCN_ACTIVATE.BIN")
    if mp & {50, 51}:
        tables.add("p3_lookupTable_1.dat-v5.4_2momI")
    lw, sw = physics["ra_lw_physics"], physics["ra_sw_physics"]
    if 1 in lw:
        tables.add("RRTM_DATA")
    if 4 in lw:
        tables.add("RRTMG_LW_DATA")
    if 4 in sw:
        tables.add("RRTMG_SW_DATA")
    if (any(lw) or any(sw)) and 1 in physics.get("ghg_input", [1]):
        tables.add("CAMtr_volume_mixing_ratio")
    if (4 in lw or 4 in sw) and 2 in physics.get("o3input", [2]):
        tables.update(("ozone.formatted", "ozone_lat.formatted", "ozone_plev.formatted"))
    if 1 in physics.get("aer_opt", []):
        tables.update(("aerosol.formatted", "aerosol_lat.formatted", "aerosol_lon.formatted",
                       "aerosol_plev.formatted"))
    return tables


def audit(plan, work, members):
    required = set()
    allowed = set()
    for output in plan.outputs:
        path = Path("wrf_runs") / output
        parsed = wrf.parse_namelist(plan.namelists[path.parent.name])
        required.update(str(Path("wrf_runs") / rel) for rel in inventory(output, parsed, plan.restart))
        # stage_data packs the sounding alone for ideal initialization.
        inputs = ("input_sounding",) if "input_sounding" in plan.inputs else plan.inputs
        required.update(str(path.with_name(n)) for n in (*inputs, "namelist.input"))
        if parsed["time_control"].get("iofields_filename"):
            if parsed["time_control"]["iofields_filename"] != ["myoutfields.txt"]:
                raise ValueError("unexpected iofields_filename")
            required.add(str(path.with_name("myoutfields.txt")))
        if "input_sounding" not in inputs:
            required.update(str(path.with_name(n)) for n in required_tables(parsed["physics"]))
            allowed.update(str(path.with_name(n)) for n in TABLES)
            if "tslist" in inputs:
                # TS1's seventh station (Cairo) is outside P4.
                required.update(str(path.with_name(f"{sta}.d01.{ext}"))
                                for sta in ("ank", "ayt", "ist", "erz", "tzx", "izm")
                                for ext in ("TS", "UU", "VV", "WW", "PH", "TH", "QV", "PR"))
    if required - members.keys():
        raise ValueError(f"missing packed inputs or references: {sorted(required - members.keys())}")
    if members.keys() - required - allowed:
        raise ValueError("unreviewed archive listing")
    paths = sorted(work.glob(plan.tar + ".part*"))
    if not paths or any(p.name != f"{plan.tar}.part{i:03d}" or p.is_symlink() for i, p in enumerate(paths)):
        raise ValueError("missing or invalid archive parts")
    seen = set()
    with ExitStack() as stack:
        stream = stack.enter_context(io.BufferedReader(Parts(paths, stack), 1024 * 1024))
        # Only short, ordinary GNU file headers. Reject extended headers, links,
        # concatenated archives and hidden payloads beyond the end marker.
        while True:
            block = stream.read(512)
            if block == bytes(512):
                break
            try:
                m = tarfile.TarInfo.frombuf(block, "utf-8", "strict")
            except tarfile.HeaderError as exc:
                raise ValueError("invalid tar header") from exc
            if (m.type != tarfile.REGTYPE or m.linkname or m.size < 0 or m.name in seen
                    or (m.uid, m.gid, m.uname, m.gname) != (0, 0, "", "")
                    or m.name not in required and m.name not in allowed
                    or members.get(m.name) != ("0", "")):
                raise ValueError("unsafe or unreviewed archive member")
            seen.add(m.name)
            expected = expected_digests(plan, Path(m.name))
            digest = hashlib.sha256() if expected else None
            remaining = m.size
            while remaining:
                chunk = stream.read(min(remaining, 1024 * 1024))
                if not chunk:
                    raise ValueError("truncated archive")
                if digest:
                    digest.update(chunk)
                remaining -= len(chunk)
            if digest and digest.hexdigest() not in expected:
                raise ValueError(f"unreviewed archive payload: {m.name}")
            if stream.read(-m.size % 512).strip(b"\0"):
                raise ValueError("invalid tar padding")
        if (seen != members.keys() or stream.read(512) != bytes(512)
                or stream.read(10240).strip(b"\0") or stream.read(1)):
            raise ValueError("archive listing or padding mismatch")


def pack(plans, work, runs, port):
    import cases
    from case_data import derive

    rows = {}
    for plan in plans:
        # The planner loaded the registry before we installed the new group.
        group = cases._load(str(ROOT / next(iter(plan.files()))))
        cmd = ["tools/colab/stage_data.py", "--whole", "--only", ",".join(plan.cpu)]
        sums, whole, members = port.pack(cmd, plan.tar, work, SimpleNamespace(src=ROOT),
                                        dict(os.environ, CPPWRF_WRF_RUNS=str(runs)))
        audit(plan, work, members)
        listing = {p: (0, "") for p in members}
        start = len(cases.CASES)
        cases.CASES.extend(group.CASES)
        try:
            for name in plan.cpu:
                _, problems = derive(name, {plan.tar: listing}, [plan.tar])
                if problems:
                    raise ValueError(f"{name}: {problems}")
        finally:
            del cases.CASES[start:]
        index = "".join(f"{plan.tar}\t{k}\t{p}\t{link}\n" for p, (k, link) in sorted(members.items()))
        rows[plan.tar] = (index, whole, "".join(sums))
    return rows


@contextmanager
def worktree_lock():
    fd = os.open(ROOT, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        yield
    finally:
        os.close(fd)


def generate(shadow, expected):
    """Generate privately so rollback never learns output bytes from the live tree."""
    for folder in ("tools", "data", "docs"):
        (shadow / folder).mkdir(parents=True)
    for folder in ("tests", "src", "configs"):
        (shadow / folder).symlink_to(ROOT / folder, target_is_directory=True)
    (shadow / "data/claims.tsv").write_bytes(expected[ROOT / "data/claims.tsv"])
    for generator, files in GENERATORS.items():
        script = shadow / "tools" / f"{generator}.py"
        shutil.copyfile(HERE.parent / script.name, script)
        for rel in files:
            (shadow / rel).write_bytes(expected[ROOT / rel])
        run([sys.executable, str(script)])
        for rel in files:
            yield ROOT / rel, (shadow / rel).read_bytes()


def publish(plans, tag, checkout):
    for plan in plans:
        if plan.restrictions:
            raise ValueError(f"preview only: {plan.name}: {', '.join(plan.restrictions)}")
    with tempfile.TemporaryDirectory(dir=ROOT, prefix=".reffactory-") as tmp, worktree_lock(), ExitStack() as stack:
        work = Path(tmp)
        locks = SCRATCH / "locks"
        runs, port = stage(plans, tag, work, checkout)
        vm, claims = VERIFY / "vm_data.txt", ROOT / "data/claims.tsv"
        paths = [vm, claims, *(ROOT / f for files in GENERATORS.values() for f in files)]
        backup = Path(tempfile.mkdtemp(dir=locks, prefix="rf-worktree-"))
        originals, expected = {}, {}
        for path in paths:
            if path.is_symlink():
                raise ValueError(f"refusing linked generated file {path}")
            saved = backup / path.relative_to(ROOT)
            saved.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, saved)
            originals[path] = saved
            expected[path] = saved.read_bytes()
        sync_backup(backup)
        print(f"Worktree originals: {backup.name}", flush=True)

        # Reserve independent copies on each destination filesystem before
        # any live change. Packing may leave no space for even a new inode.
        original_bytes = expected.copy()
        restores = {}
        for path, saved in originals.items():
            folder = stack.enter_context(tempfile.TemporaryDirectory(dir=path.parent, prefix=".reffactory-"))
            restore = Path(folder) / "original"
            shutil.copy2(saved, restore)
            with restore.open("rb") as stream:
                os.fsync(stream.fileno())
            restores[path] = restore

        def unchanged(path):
            return not path.is_symlink() and path.is_file() and path.read_bytes() == expected[path]

        def install(path, content):
            # Keep incomplete bytes private.
            with tempfile.TemporaryDirectory(dir=path.parent, prefix=".reffactory-") as folder:
                staged = Path(folder) / path.name
                with staged.open("xb") as stream:
                    if stream.write(content) != len(content):
                        raise OSError(f"short write to {staged}")
                    stream.flush()
                    if path in originals:
                        shutil.copymode(originals[path], staged)
                    os.fsync(stream.fileno())
                    identity = os.fstat(stream.fileno())
                if path in originals and not unchanged(path):
                    raise ValueError(f"concurrent edit to {path}")
                try:
                    if path in originals:
                        os.replace(staged, path)
                    else:
                        os.link(staged, path)  # Atomic create without clobbering another case.
                    expected[path] = content
                except BaseException:
                    # A signal can arrive after the syscall but before bookkeeping.
                    # Only claim our own inode. Rollback still checks its bytes.
                    try:
                        if os.path.samestat(identity, path.lstat()):
                            expected[path] = content
                    except FileNotFoundError:
                        pass
                    raise
            sync_directory(path.parent)

        try:
            for plan in plans:
                for rel, content in plan.files().items():
                    install(ROOT / rel, content.encode())
                for path, row in ((vm, f"\n# wrfref {tag} on data-v3\n{plan.tar}\n"),
                                  (claims, f"\npending\t{','.join(plan.gpu)}\t{tag} awaiting GPU proof\n")):
                    install(path, expected[path] + row.encode())
            rows = pack(plans, work, runs, port)
            for path, content in generate(work / "generate", expected):
                install(path, content)
            if not all(unchanged(path) for path in expected):
                raise ValueError("worktree changed before publication")
            register(work, rows, locks)
        except BaseException:
            for part in work.glob("*.tar.part*"):
                try:
                    part.unlink(missing_ok=True)
                except OSError as exc:
                    # TemporaryDirectory retries cleanup after metadata recovery.
                    print(f"Could not remove {part.name}: {exc.strerror}", file=sys.stderr)
            for path, content in expected.items():
                if not unchanged(path):
                    print(f"Preserved concurrent edit to {path.relative_to(ROOT)}, inspect {backup.name}", file=sys.stderr)
                elif path not in originals:
                    path.unlink()
                    sync_directory(path.parent)
                elif content != original_bytes[path]:
                    os.replace(restores[path], path)
                    sync_directory(path.parent)
            raise
