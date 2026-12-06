# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the references of snow under a Noah-MP nest and of lake ice on nested domains
# (tests/verify/refs/nestice_refs.txt), run in /w/wrf_runs. The N3 references start on 12 Oct 2026 with no snow under
# the nest and no sea ice, so the inputs are edited (as SU2 edits its wrflowinp and LKN3M the nest's LAKEMASK). BASES
# (set by a line before this script in the dispatch's prep) names the bases; every base holds copies (cp -L) of its
# source run's inputs, namelist and tables:
#   NMPS / NMPS4: base_NMPSN / base_NMPSNR4 = run_NMPN3_r8 / run_NMPN3_r4 with snow on the land points of the nest and
#        of the parent's points under the nest (wrfinput_d02, wrfinput_d01): SNOWH from 1.5 to 13 cm in three bands of
#        the nest (zero, one and two Noah-MP snow layers at the start: the layer limits are 2.5 and 5 cm) with a fine
#        saw-tooth, SNOW = 100 kg m-3 x SNOWH, SNOWC = 1; the parent's point takes the value of the nest point at its
#        centre. The ground is above freezing: the layers thin and melt within the hour, so the layer count changes at
#        different steps on the two grids.
#   NMPZ / NMPZ4: base_NMPSZ / base_NMPSZR4 = base_NMPSN / base_NMPSNR4 (the same snow) with ZSNSO in both wrfinput
#        files and SF_SURFACE_PHYSICS = 4, as real.exe / cppwrf-real write them for Noah-MP (input stream): the nest's
#        input_input then reads ZSNSO over med_interp_domain's values, and NoahmpSnowInit keeps its slots above the top
#        snow layer. real.exe writes zeros there; the values here are not zero (depths from -2 to -17.5 cm with a
#        saw-tooth), so the slots that WRF keeps show that they come from the files
#   LKI / LKI4:   base_LKIN / base_LKINR4 = run_LKN3_r8 / run_LKN3_r4 with SEAICE between 0.55 and 1 at two of three
#        lake points (LAKEMASK = 1) of the nest and at one of four of the parent (under the nest and outside it)
set -e
D=/w/data/wrf_runs
copy_base() {  # copy_base SRC DEST: the run directory's files but outputs, logs, executables and steps/
  rm -rf "$2"; mkdir "$2"
  for f in "$1"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe|auxhist*|namelist.output) ;; *) if [ -f "$f" ]; then cp -L "$f" "$2"/; fi ;; esac
  done
}
snow() {  # snow BASE
  python3 - "$1" <<'PY'
import sys
import netCDF4
import numpy as np
base = sys.argv[1]
with netCDF4.Dataset(f"{base}/wrfinput_d02", "a") as n, netCDF4.Dataset(f"{base}/wrfinput_d01", "a") as p:
    ip, jp, r = int(n.I_PARENT_START) - 1, int(n.J_PARENT_START) - 1, int(n.PARENT_GRID_RATIO)
    ny, nx = n["SNOWH"].shape[1:]
    j, i = np.mgrid[0:ny, 0:nx]
    saw = ((i * 7 + j * 13) % 97) / 97.0
    third = ny // 3
    h = np.where(j < third, 0.0255 + 0.008 * saw,                      # one layer, near the 2.5 cm limit
        np.where(j < 2 * third, 0.0505 + 0.0115 * saw,                 # two layers, near the 5 cm limit
        np.where((i // 6) % 2 == 0, 0.015 + 0.009 * saw, 0.10 + 0.03 * saw)))  # no layer / two layers
    def put(f, depth, where):
        t = f["SNOWH"].dtype
        land = np.asarray(f["LANDMASK"][0]) == 1
        m = land & where
        for name, val in (("SNOWH", depth), ("SNOW", 100.0 * depth), ("SNOWC", np.ones_like(depth))):
            a = np.asarray(f[name][0]).copy()
            a[m] = val.astype(t)[m] if name != "SNOW" else (np.asarray(100.0, t) * depth.astype(t))[m]
            f[name][0] = a
        return int(m.sum())
    cn = put(n, h, np.ones((ny, nx), bool))
    pny, pnx = p["SNOWH"].shape[1:]
    hp = np.zeros((pny, pnx))
    under = np.zeros((pny, pnx), bool)
    cy, cx = ny // r, nx // r
    hp[jp:jp + cy, ip:ip + cx] = h[r // 2::r, r // 2::r][:cy, :cx]
    under[jp:jp + cy, ip:ip + cx] = True
    cp = put(p, hp, under)
    print(base, "snow points nest", cn, "parent", cp, "SNOWH nest", float(n["SNOWH"][0].min()), float(n["SNOWH"][0].max()),
          "TSK at the nest's snow min / max", float(np.asarray(n["TSK"][0])[np.asarray(n["SNOWH"][0]) > 0].min()),
          float(np.asarray(n["TSK"][0])[np.asarray(n["SNOWH"][0]) > 0].max()))
PY
}
zsnso() {  # zsnso BASE
  python3 - "$1" <<'PY'
import sys
import netCDF4
import numpy as np
base = sys.argv[1]
for dom in ("d01", "d02"):
    with netCDF4.Dataset(f"{base}/wrfinput_{dom}", "a") as f:
        assert "ZSNSO" not in f.variables
        t = f["TSLB"]
        ny, nx = t.shape[2:]
        if "snso_layers_stag" not in f.dimensions:
            f.createDimension("snso_layers_stag", 7)
        z = f.createVariable("ZSNSO", t.dtype, ("Time", "snso_layers_stag", "south_north", "west_east"))
        for a, v in (("FieldType", t.FieldType), ("MemoryOrder", "XYZ"), ("description", "layer-bottom depth from snow surf"),
                     ("units", "m"), ("stagger", "Z"), ("coordinates", t.coordinates)):
            z.setncattr(a, v)
        j, i = np.mgrid[0:ny, 0:nx]
        saw = ((i * 11 + j * 5) % 89) / 89.0
        z[0] = np.stack([-(0.02 * (k + 1)) * (1.0 + 0.25 * saw) for k in range(7)]).astype(t.dtype)
        f.SF_SURFACE_PHYSICS = np.int32(4)
        print(base, dom, "ZSNSO", z.dtype, z.shape, float(z[0].min()), float(z[0].max()))
PY
}
ice() {  # ice BASE
  python3 - "$1" <<'PY'
import sys
import netCDF4
import numpy as np
base = sys.argv[1]
for dom, pick in (("d02", lambda i, j: (i + j) % 3 != 0), ("d01", lambda i, j: (3 * i + j) % 4 == 0)):
    with netCDF4.Dataset(f"{base}/wrfinput_{dom}", "a") as f:
        lake = np.asarray(f["LAKEMASK"][0]) == 1
        lu = np.rint(np.asarray(f["LU_INDEX"][0])).astype(int)
        assert (lu[lake] == int(f.ISWATER)).all(), "a lake point's LU_INDEX is not ISWATER"
        ny, nx = lake.shape
        j, i = np.mgrid[0:ny, 0:nx]
        m = lake & pick(i, j)
        a = np.asarray(f["SEAICE"][0]).copy()
        assert a.max() == 0
        val = 0.55 + 0.45 * (((i * 5 + j * 11) % 10) / 9.0)
        a[m] = val.astype(a.dtype)[m]
        f["SEAICE"][0] = a
        if dom == "d02":
            r = int(f.PARENT_GRID_RATIO)
            inner = m[5 * r:ny - 5 * r, 5 * r:nx - 5 * r].sum()
            print(base, dom, "ice points inside the fed-back area", int(inner))
        print(base, dom, "lake points", int(lake.sum()), "with ice", int(m.sum()), "SEAICE min / max at them",
              float(a[m].min()), float(a[m].max()), "TSK there", float(np.asarray(f["TSK"][0])[m].min()),
              float(np.asarray(f["TSK"][0])[m].max()))
PY
}
for b in $BASES; do
  case $b in
    NMPS) copy_base $D/run_NMPN3_r8 base_NMPSN; snow base_NMPSN ;;
    NMPS4) copy_base $D/run_NMPN3_r4 base_NMPSNR4; snow base_NMPSNR4 ;;
    NMPZ) copy_base $D/run_NMPN3_r8 base_NMPSZ; snow base_NMPSZ; zsnso base_NMPSZ ;;
    NMPZ4) copy_base $D/run_NMPN3_r4 base_NMPSZR4; snow base_NMPSZR4; zsnso base_NMPSZR4 ;;
    LKI) copy_base $D/run_LKN3_r8 base_LKIN; ice base_LKIN ;;
    LKI4) copy_base $D/run_LKN3_r4 base_LKINR4; ice base_LKINR4 ;;
    *) echo "unknown base $b"; exit 1 ;;
  esac
done
ls -la base_* | head -300
