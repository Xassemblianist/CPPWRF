# SPDX-License-Identifier: GPL-3.0-or-later
# tools/wrf2cppwrf.py (WRF namelist -> CPPWRF configuration): ctest -L unit; the 2-step runs use this build's cppwrf
add_test(NAME wrf2cppwrf_translator COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/run_test.sh WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(wrf2cppwrf_translator PROPERTIES LABELS unit SKIP_RETURN_CODE 77)
if(TARGET cppwrf)
  set_tests_properties(wrf2cppwrf_translator PROPERTIES ENVIRONMENT "CPPWRF_BIN=$<TARGET_FILE:cppwrf>")
endif()
# the drop-in wrf.exe / real.exe and the namelist checker (tools/cppwrf-wrf, cppwrf-realexe, cppwrf-check): file names,
# rsl logs, exit status on a tiny em_quarter_ss run in the build directory
add_test(NAME dropin_tools COMMAND python3 -m unittest discover -v -s tests/tools -p test_dropin.py WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set(_dropin_env "CPPWRF_TEST_DIR=${CMAKE_BINARY_DIR}/dropin_test;OMP_NUM_THREADS=2;OMP_WAIT_POLICY=passive")
if(TARGET cppwrf)
  list(APPEND _dropin_env "CPPWRF_BIN=$<TARGET_FILE:cppwrf>")
endif()
if(TARGET cppwrf_real)
  list(APPEND _dropin_env "CPPWRF_REAL_BIN=$<TARGET_FILE:cppwrf_real>")
endif()
set_tests_properties(dropin_tools PROPERTIES LABELS unit ENVIRONMENT "${_dropin_env}")
# verification tiers (data/option_tiers.txt): translator, cppwrf-check, the model's gate and wrfout attribute, cppwrf_real's
# gate, on the same tiny run with a dummy row ($CPPWRF_OPTION_TIERS_EXTRA)
add_test(NAME option_tiers COMMAND python3 -m unittest discover -v -s tests/tools -p test_option_tiers.py WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set(_tiers_env "${_dropin_env}")
list(TRANSFORM _tiers_env REPLACE "dropin_test$" "option_tiers_test")
set_tests_properties(option_tiers PROPERTIES LABELS unit ENVIRONMENT "${_tiers_env}")
# the Python package (python/cppwrf): namelists, Run with a stand-in binary, wrfout files and diagnostics
add_test(NAME python_package COMMAND python3 -m unittest discover -s python/tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(python_package PROPERTIES LABELS unit ENVIRONMENT "CPPWRF_TEST_DIR=${CMAKE_BINARY_DIR}")
# docs/MIGRATING_FROM_WRF.md's option tables are the translator's (tools/gen_option_docs.py --check)
add_test(NAME docs_options_current COMMAND python3 tools/gen_option_docs.py --check WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(docs_options_current PROPERTIES LABELS unit)
# docs/STATUS.md's table "Implemented" and docs/USER_GUIDE.md's "Suite checks per option" are data/claims.tsv's, and
# every claim there has suite cases in each build and composition it states (tools/claims.py --check)
add_test(NAME docs_claims_current COMMAND python3 tools/claims.py --check WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(docs_claims_current PROPERTIES LABELS unit)
# the release numbers of README, STATUS, USER_GUIDE, RELEASE_NOTES and CHANGELOG and the version lines are
# data/release_facts.toml's (tools/release_facts.py --check); the tool itself with mutants
add_test(NAME docs_facts_current COMMAND python3 tools/release_facts.py --check WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(docs_facts_current PROPERTIES LABELS unit)
add_test(NAME release_facts_tool COMMAND python3 -m unittest discover -v -s tests/tools -p test_release_facts.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(release_facts_tool PROPERTIES LABELS unit)
# tools/ci/cla_check.js (the CLA workflow's decision logic) through node with mutants, and .github/workflows/cla.yml's
# hardening (no checkout, no run: step, pinned actions); skipped (77) without node, the workflow checks still run first
add_test(NAME cla_check COMMAND python3 tests/tools/test_cla_check.py WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(cla_check PROPERTIES LABELS unit SKIP_RETURN_CODE 77)
# tools/claims.py's leg check: each case a claim names runs in each build it lists, with mutants that drop one leg
add_test(NAME claims_tool COMMAND python3 -m unittest discover -v -s tests/tools -p test_claims.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(claims_tool PROPERTIES LABELS unit)
# data/verified_combos.txt is the suite cases' (tools/verified_combos.py --check)
add_test(NAME verified_combos_current COMMAND python3 tools/verified_combos.py --check WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(verified_combos_current PROPERTIES LABELS unit)
# data/verified_options.txt (the FP32 builds' verified option values) is the suite cases' and the sources'
# (tools/verified_options.py --check)
add_test(NAME verified_options_current COMMAND python3 tools/verified_options.py --check WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(verified_options_current PROPERTIES LABELS unit)
# tools/verified_options.py: the scan of the sources, a run's domains, the rule with mutants of the table and of the
# run, every FP32 suite run accepted and every row needed, the translator's notice (no model binary, no data)
add_test(NAME verified_options_tool COMMAND python3 -m unittest discover -v -s tests/tools -p test_verified_options.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(verified_options_tool PROPERTIES LABELS unit)
# tools/release/close_release.sh's website step on a tiny site: the ledger figures and the CUDA sentences of a numbers
# file, a proof over several commits (GPU_COMMIT_TEXT) on both pages (no network, no git)
add_test(NAME close_release_site COMMAND python3 -m unittest discover -v -s tests/tools -p test_close_release.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(close_release_site PROPERTIES LABELS unit ENVIRONMENT "CPPWRF_TEST_DIR=${CMAKE_BINARY_DIR}")
# cppwrf-post (python/cppwrf/post): the port of wrf-python's diagnostics on fields with known answers; the GRIB2
# encoder, projections, configuration and whole runs on synthetic wrfout files (no network, no GPU)
add_test(NAME post_diagnostics COMMAND python3 -m unittest discover -s python/tests -p "test_post_diag.py"
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
add_test(NAME post_output COMMAND python3 -m unittest discover -s python/tests -p "test_post_output.py"
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(post_diagnostics post_output PROPERTIES LABELS unit ENVIRONMENT "CPPWRF_TEST_DIR=${CMAKE_BINARY_DIR}")
# cppwrf-verify-obs (python/cppwrf/verify_obs): ISD / METAR parsers on saved reports, scores, a whole verification of
# synthetic files (no network; CPPWRF_NETWORK_TESTS=1 adds a small ISD and IEM download)
add_test(NAME verify_obs COMMAND python3 -m unittest discover -s python/tests -p "test_verify_obs.py"
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(verify_obs PROPERTIES LABELS unit ENVIRONMENT "CPPWRF_TEST_DIR=${CMAKE_BINARY_DIR}")
# tools/ci/affected_cases.py (changed files -> suite cases for development CI runs) and tools/ci/affected_map.txt: every
# src/phys directory mapped, every selector selecting cases, synthetic changes (this checkout's cases; no data)
add_test(NAME affected_cases COMMAND python3 -m unittest discover -s tests/tools -p test_affected_cases.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(affected_cases PROPERTIES LABELS unit)
# tools/fp32_double_rounding.py itself (the source scan is ctest fp32_double_rounding)
add_test(NAME fp32_double_rounding_tool COMMAND python3 -m unittest discover -v -s tests/tools -p test_fp32_double_rounding.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(fp32_double_rounding_tool PROPERTIES LABELS unit)
# tools/colab/colab_guard.sh and colab_api.py (every Colab runtime request: one per spec, 2 runtimes, the block lock, the delete on exit)
# with a mock Colab API endpoint, and no runtime request elsewhere in the repository (offline, about 25 s)
add_test(NAME colab_guard COMMAND python3 -m unittest discover -v -s tests/tools -p test_colab_guard.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(colab_guard PROPERTIES LABELS unit)
# tools/colab/drive_data.py (the Drive mirror of the cppwrf-data release): SHA256SUMS parts, the part-by-part check,
# the sync plan, and the GPU runtime's fetch with a fake rclone (Drive tars checked before unpacking, release fallback)
add_test(NAME drive_data COMMAND python3 -m unittest discover -v -s tests/tools -p test_drive_data.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(drive_data PROPERTIES LABELS unit)
# multi-release (data-v1, data-v3, ...) tar resolution and SHA-256 checks across Kaggle, Colab, AMD and bench tools
add_test(NAME multi_release_fetch COMMAND python3 -m unittest discover -v -s tests/tools -p test_multi_release_fetch.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(multi_release_fetch PROPERTIES LABELS unit ENVIRONMENT "CPPWRF_TEST_DIR=${CMAKE_BINARY_DIR}")
# tools/maxlit.py (zero-literal MIN / MAX: gfortran returns the constant on a -0.0 tie) on each helper's tie semantics
# with mutants, and tests/phys/negzero (-0.0 inputs for the column tests); the source scan is ctest maxlit
add_test(NAME maxlit_tool COMMAND python3 -m unittest discover -v -s tests/tools -p test_maxlit.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(maxlit_tool PROPERTIES LABELS unit ENVIRONMENT "CPPWRF_TEST_DIR=${CMAKE_BINARY_DIR}")
# tools/varmax.py (MIN / MAX of two variables: the tie side of WRF's final RTL, operand 2 of maxsd) against a
# gfortran probe's run (real*4 and real*8, NaN payloads), the C++ comparison and --fix with mutants, and the scan of
# src/ against the committed oracles (a swapped site is caught)
add_test(NAME varmax_tool COMMAND python3 -m unittest discover -v -s tests/tools -p test_varmax.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(varmax_tool PROPERTIES LABELS unit ENVIRONMENT "CPPWRF_TEST_DIR=${CMAKE_BINARY_DIR}")
# cppwrf-check --suggest (python/cppwrf/suggest.py): the suggestions for the WRF namelists of tests/tools/suggest_namelists
# in each build, every one checked by an independent Python check and by this build's cppwrf --check-combination; mutants
add_test(NAME suggest_tool COMMAND python3 -m unittest discover -v -s tests/tools -p test_suggest.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set(_suggest_env "CPPWRF_TEST_DIR=${CMAKE_BINARY_DIR}")
if(TARGET cppwrf)
  list(APPEND _suggest_env "CPPWRF_BIN=$<TARGET_FILE:cppwrf>")
endif()
set_tests_properties(suggest_tool PROPERTIES LABELS unit ENVIRONMENT "${_suggest_env}")
