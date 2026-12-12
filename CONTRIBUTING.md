# Contributing to CPPWRF

The project checks changes against pinned WRF v4.8.0 reference builds. See [STATUS.md](docs/STATUS.md) for
the verified configurations and how to reproduce comparisons.

Use the issue templates for questions, bugs and feature requests. Report vulnerabilities through
[GitHub private vulnerability reporting](https://github.com/Xassemblianist/CPPWRF/security/advisories/new) or email [omer@cppwrf.org](mailto:omer@cppwrf.org). See [SECURITY.md](SECURITY.md)
and the [Code of Conduct](CODE_OF_CONDUCT.md).

## What helps most

- **Bug reports with a small case.** A namelist and a few steps that show the problem; `cppwrf-check` and
  `cppwrf-compare` output (docs/TOOLS.md).
- **Ports of WRF options.** Schemes and options outside the ported list (docs/MIGRATING_FROM_WRF.md, docs/STATUS.md).
  Open an issue first. A port is verified with a WRF reference run that the suite compares with; until then it can
  be merged at a lower verification tier (below).
- **Tools, documentation, packaging and translations** (docs/tr/ has the Turkish pages).

## Building and testing

docs/INSTALL.md has the build. Before a pull request:

```bash
cmake -S . -B build-cpu -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=ON
cmake --build build-cpu -j "$(nproc)"
ctest --test-dir build-cpu -L unit --output-on-failure      # unit tests, the tools, the Python package, lints
examples/selftest/run.sh cpu-fp64                             # must print the reference hash
```

Changes to the model (src/dyn, src/phys, the kernels, the math functions, src/core numerics) also need the WRF
identity suite, `tests/verify/wrf_suite.py`. It compares CPPWRF with WRF v4.8.0 reference runs at tolerance 0 in
FP64. The reference data are large, and the maintainers run the suite on every pull request that touches the model;
say in the pull request which cases you ran.

### Development runs on the CI for maintainers

Maintainers submit the full comparison suite. Contributors can use the local checks above.

The CPU suite runs on GitHub-hosted runners (`tools/ci/ci_submit.sh`), a pool shared by everyone. While a change is
being developed, run only the cases it can affect:

```bash
tools/ci/affected_cases.py origin/main HEAD            # which cases, and why (stderr)
tools/ci/ci_submit.sh HEAD --affected origin/main       # submit just those
```

`affected_cases.py` maps each changed file through `tools/ci/affected_map.txt`. A physics scheme's files select the
cases that use that scheme, including their 1 h versions. A scheme that most cases use, such as WSM6 or YSU, keeps
all its short cases but only 6 of its long ones. The dynamics, core, I/O, driver and build files select a
fixed core sample: the R1/T1 dycore, P4 for 3 steps and 1 h, the N3 nest, a restart, an ideal case and Straka.
Documentation, tools and tests outside the suite select no case, and `--affected` then submits nothing.
A file the table does not cover selects the core sample and prints a warning. When you add a scheme directory under
src/phys, give it a line in that table (`ctest -R affected_cases` checks this).

**`--affected` is for development feedback only.** Before pushing to `main`, run the full CPU suite with
`tools/ci/ci_submit.sh <commit> --full` and verify that it passes on the exact commit being pushed.

## Rules for model code

- **FP64 results must not change.** Changing a bit in a verified FP64 comparison is a bug, even if it is "more accurate". This includes the order of
  sums, the constants and the math functions.
- **FP32 output must not change either** unless the pull request is about FP32 and says so.
- **No value-changing compiler flags.** `-ffast-math`, `-Ofast` and `--use_fast_math` are rejected by the
  configuration.
- **WRF's source is the specification.** Comments name the WRF routine a function ports (file and subroutine), and
  differences from WRF are explained where they are.
- **Every kernel launch that can raise a WRF fatal stop is followed by `fatal_check()`** (`ctest -R lint_fatal_check`).
- **Configuration keys** are registered from their string literals in src/ (src/cases/config_keys.cpp); document new
  ones in docs/USER_GUIDE.md.
- **Register a new option's tier** in `data/option_tiers.txt` when it is merged before its whole-model WRF
  comparison (the one table: the model, cppwrf_real and tools/wrf2cppwrf.py read it; do not add another mechanism).
  One row per option value, e.g.

  ```
  phys.mp_physics   physics.mp_physics   4   column_verified   WSM5 (tests/phys/mp_wsm5)
  ```

  `column_verified` needs a column driver that matches WRF's Fortran bit for bit (tests/phys/<scheme>), the minimum
  for a new scheme; `unverified` (ported only) is for options where no column driver is possible, with the reason in
  the note. Options without a row are verified. Such an option runs only with `[cppwrf] allow_unverified = true`;
  list its tier in CHANGELOG.md and docs/STATUS.md, and delete the row when the suite proves it against WRF.

## Style

- C++20 and CUDA in the style of the surrounding code: 2-space indent, lines of about 120 columns, names as in WRF
  where a variable ports a WRF one.
- Python 3.9+, 120 columns, the standard library plus `numpy` and `netCDF4` (`xarray` optional).
- Every new source file starts with `SPDX-License-Identifier: GPL-3.0-or-later`.
- docs/MIGRATING_FROM_WRF.md's option tables are generated: after changing tools/wrf2cppwrf.py's tables, run
  `python3 tools/gen_option_docs.py` (ctest `docs_options_current` checks it).

## Pull requests

- One topic per pull request, on a branch of your fork, with the template's checklist filled in.
- Commits with a clear message: what changed and why.
- An external contribution can be merged only after its contributors have accepted the
  [Contributor License Agreement](#contributor-license-agreement) (CLA.md); it stays available under the
  GPL-3.0-or-later, CPPWRF's licence.

## Contributor License Agreement

Every external contributor must accept the [Contributor License Agreement](CLA.md) (version 1.0) before their contribution can be merged. You keep the copyright to your work; the CLA is a license grant, not a copyright assignment.

The CLA allows the project maintainer, Ömer Kaan Yılmaz, to use, modify, distribute and sublicense your contribution under any terms, including commercial or proprietary licenses, in CPPWRF and other products. Contributions included in CPPWRF remain publicly available under GPL-3.0-or-later.

If your employer has rights to your work, make sure you meet the requirements in Section 3(c) of the CLA. Submit third-party material separately and identify its source, license and restrictions as described in Section 3(d).

To sign, post a separate comment on the pull request, from your own GitHub account, containing only the following text:

```text
I have read the CLA Document version 1.0 and I hereby sign the CLA
```

The CLA check records your signature (your GitHub username and numeric user ID, the CLA version and the SHA-256 checksum of its text, the pull request, the comment and its timestamps) in `signatures/cla-1.0.json` on the repository's public `cla-signatures` branch, and updates the pull request's `CLA` status. Every author of the pull request's commits needs a GitHub account linked to the commit e-mail address, including co-authors named in `Co-authored-by:` trailers, and each of them signs. You only need to sign once per repository for this version of the CLA. If you have already signed and another pull request still shows a failing CLA check, comment `/cla recheck` on that pull request. If you are contributing on behalf of an employer or organization, email [omer@cppwrf.org](mailto:omer@cppwrf.org) before submitting.
