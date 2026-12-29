// SPDX-License-Identifier: GPL-3.0-or-later
// cases::wrfrst_resume_refusal: the WRF restart files a run refuses to resume from (src/cases/domain_runner.cpp):
// ITIMESTEP = 0 (write_restart_at_0h: the resumed itimestep 1 is the schemes' cold start), BEP / BEP+BEM with
// isfflx = 0 (WRF's SF_BEP / VL_BEP are 0 then) and effective radii RE_CLOUD / RE_ICE / RE_SNOW not 0 that the run
// does not carry (use_mp_re = 0). Small NetCDF files written here stand for the wrfrst files.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#include <unistd.h>

#include "cases/domain_runner.hpp"
#include "core/precision.hpp"

#ifdef CPPWRF_HAVE_NETCDF
#include <netcdf.h>
#endif

namespace {
int fails = 0;
void check(bool ok, const std::string& what, const std::string& got) {
  std::printf("%s %s [%s]\n", ok ? "ok  " : "FAIL", what.c_str(), got.c_str());
  fails += !ok;
}
}  // namespace

int main() {
#ifndef CPPWRF_HAVE_NETCDF
  std::printf("skip: a build without NetCDF\n");
  return 0;
#else
  namespace fs = std::filesystem;
  std::string pattern = (fs::temp_directory_path() / "cppwrf_test_wrfrst_resume_XXXXXX").string();
  if (!::mkdtemp(pattern.data())) return 1;
  const fs::path dir(pattern);
  // a file with FLAG_RESTART, Times, ITIMESTEP = step and RE_CLOUD = re at every point (no RE_CLOUD when re < 0)
  auto make = [&](const std::string& name, int step, double re) {
    const std::string p = (dir / name).string();
    int id, dt, ds, dx, dy, dz, vt, vs, vr;
    nc_create(p.c_str(), NC_CLOBBER, &id);
    nc_def_dim(id, "Time", NC_UNLIMITED, &dt);
    nc_def_dim(id, "DateStrLen", 19, &ds);
    nc_def_dim(id, "west_east", 2, &dx);
    nc_def_dim(id, "south_north", 2, &dy);
    nc_def_dim(id, "bottom_top", 2, &dz);
    const int flag = 1;
    nc_put_att_int(id, NC_GLOBAL, "FLAG_RESTART", NC_INT, 1, &flag);
    int d2[2] = {dt, ds};
    nc_def_var(id, "Times", NC_CHAR, 2, d2, &vt);
    nc_def_var(id, "ITIMESTEP", NC_INT, 1, &dt, &vs);
    int d4[4] = {dt, dz, dy, dx};
    if (re >= 0) nc_def_var(id, "RE_CLOUD", NC_FLOAT, 4, d4, &vr);
    nc_enddef(id);
    const size_t s0[2] = {0, 0}, c0[2] = {1, 19};
    nc_put_vara_text(id, vt, s0, c0, "2026-10-12_01:00:00");
    const size_t i0 = 0, n1 = 1;
    nc_put_vara_int(id, vs, &i0, &n1, &step);
    if (re >= 0) {
      const size_t s4[4] = {0, 0, 0, 0}, c4[4] = {1, 2, 2, 2};
      std::vector<float> v(8, float(re));
      nc_put_vara_float(id, vr, s4, c4, v.data());
    }
    nc_close(id);
    return p;
  };
  // a file with ITIMESTEP 60 and variable var = v at every point
  auto make2 = [&](const std::string& name, const char* var, double v) {
    const std::string p = (dir / name).string();
    int id, dt, ds, dx, dy, vt, vs, vr;
    nc_create(p.c_str(), NC_CLOBBER, &id);
    nc_def_dim(id, "Time", NC_UNLIMITED, &dt);
    nc_def_dim(id, "DateStrLen", 19, &ds);
    nc_def_dim(id, "west_east", 2, &dx);
    nc_def_dim(id, "south_north", 2, &dy);
    int d2[2] = {dt, ds};
    nc_def_var(id, "Times", NC_CHAR, 2, d2, &vt);
    nc_def_var(id, "ITIMESTEP", NC_INT, 1, &dt, &vs);
    int d3[3] = {dt, dy, dx};
    nc_def_var(id, var, NC_FLOAT, 3, d3, &vr);
    nc_enddef(id);
    const size_t s0[2] = {0, 0}, c0[2] = {1, 19};
    nc_put_vara_text(id, vt, s0, c0, "2026-10-12_01:00:00");
    const size_t i0 = 0, n1 = 1;
    const int step = 60;
    nc_put_vara_int(id, vs, &i0, &n1, &step);
    const size_t s3[3] = {0, 0, 0}, c3[3] = {1, 2, 2};
    std::vector<float> a(4, float(v));
    nc_put_vara_float(id, vr, s3, c3, a.data());
    nc_close(id);
    return p;
  };
  using cppwrf::cases::wrfrst_resume_refusal;
  const std::vector<std::string> none, re_carried{"RE_CLOUD", "RE_ICE", "RE_SNOW"};
  std::string r;
  r = wrfrst_resume_refusal(make("plain", 60, 0.0), 0, 1, none);
  check(r.empty(), "ITIMESTEP 60, RE_CLOUD 0: resumes", r);
  r = wrfrst_resume_refusal(make("step0", 0, 0.0), 0, 1, none);
  check(r.find("ITIMESTEP = 0") != std::string::npos, "ITIMESTEP 0 refused", r);
  r = wrfrst_resume_refusal(make("plain2", 60, -1.0), 2, 0, none);
  check(r.find("sf_urban_physics = 2 and isfflx = 0") != std::string::npos, "BEP with isfflx 0 refused", r);
  r = wrfrst_resume_refusal(make("plain3", 60, -1.0), 2, 1, none);
  check(r.empty(), "BEP with isfflx 1 resumes", r);
  r = wrfrst_resume_refusal(make("re", 60, 2.49e-6), 0, 1, none);
  check(r.find("RE_CLOUD is not 0") != std::string::npos, "RE_CLOUD 2.49e-6 not carried (use_mp_re 0) refused", r);
  r = wrfrst_resume_refusal(make("re2", 60, 2.49e-6), 0, 1, re_carried);
  check(r.empty(), "RE_CLOUD carried (use_mp_re 1) resumes", r);
  r = wrfrst_resume_refusal(make("nore", 60, -1.0), 0, 1, none);
  check(r.empty(), "no RE_CLOUD in the file resumes", r);
  // the step's frozen precipitation not carried, read by the land surface or prec_acc_dt or not; QNCCN with its maximum below 1; static input fields
  r = wrfrst_resume_refusal(make2("snow", "SNOWNC", 0.5), 0, 1, none);
  check(r.empty(), "SNOWNC 0.5 not carried (Kessler) resumes: the file's values are kept", r);
  for (const char* n : {"SNOWNCV", "GRAUPELNCV", "HAILNCV"}) {
    const std::string f = make2(std::string("step_") + n, n, 0.5), what = n;
    r = wrfrst_resume_refusal(f, 0, 1, none, -1.0, {what});
    check(r.find(what + " is not 0") != std::string::npos, what + " 0.5 not carried and read refused", r);
    r = wrfrst_resume_refusal(f, 0, 1, none, -1.0, {});
    check(r.empty(), what + " 0.5 not carried, read by nothing, resumes", r);
    r = wrfrst_resume_refusal(f, 0, 1, std::vector<std::string>{what}, -1.0, {what});
    check(r.empty(), what + " carried resumes", r);
    for (int lsm : {2, 3, 4, 7})
      for (bool acc : {false, true}) {
        const bool needed = lsm == 4 || (lsm == 3 && what != "HAILNCV") || ((lsm == 7 || acc) && what == "SNOWNCV");
        r = wrfrst_resume_refusal(f, 0, 1, none, -1.0, cppwrf::cases::frozen_step_fields(lsm, acc));
        check(r.empty() != needed, what + " land scheme " + std::to_string(lsm) + (acc ? " with prec_acc_dt" : ""), r);
      }
  }
  r = wrfrst_resume_refusal(make2("qnn", "QNCCN", 0.5), 0, 1, none, 1.0e8);
  check(r.find("QNCCN has its maximum below 1") != std::string::npos, "QNCCN max 0.5 refused", r);
  r = wrfrst_resume_refusal(make2("qnn0", "QNCCN", 0.0), 0, 1, none, 0.0);
  check(r.empty(), "QNCCN all 0 with fill 0 (NSSL) resumes", r);
  r = wrfrst_resume_refusal(make2("qnn1", "QNCCN", 3.0e8), 0, 1, none, 1.0e8);
  check(r.empty(), "QNCCN 3e8 resumes", r);
  r = wrfrst_resume_refusal(make2("qnn2", "QNCCN", 0.5), 0, 1, none, -1.0);
  check(r.empty(), "QNCCN ignored without QNN in the run", r);
  using cppwrf::cases::wrfrst_static_refusal;
  const std::vector<std::string> gw{"CON", "ELVMAX"};
  r = wrfrst_static_refusal(make2("rst_con", "CON", 0.25), make2("wi_con", "CON", 0.25), gw);
  check(r.empty(), "CON equal in wrfrst and wrfinput resumes", r);
  r = wrfrst_static_refusal(make2("rst_con2", "CON", 0.25), make2("wi_con2", "CON", 0.5), gw);
  check(r.find("CON differs") != std::string::npos, "CON differing from wrfinput refused", r);
  r = wrfrst_static_refusal(make2("rst_con3", "OA1", 0.25), make2("wi_con3", "CON", 0.5), gw);
  check(r.empty(), "CON absent from the wrfrst: nothing to compare", r);
  // compared as the build's REAL: a wrfinput of real*8 values and the real*4 wrfrst file an FP32 run writes from it
  auto con = [&](const std::string& name, nc_type type, std::vector<double> v) {
    const std::string p = (dir / name).string();
    int id, d[3], var;
    nc_create(p.c_str(), NC_CLOBBER, &id);
    nc_def_dim(id, "Time", NC_UNLIMITED, &d[0]);
    nc_def_dim(id, "south_north", 2, &d[1]);
    nc_def_dim(id, "west_east", 2, &d[2]);
    nc_def_var(id, "CON", type, 3, d, &var);
    nc_enddef(id);
    const size_t s[3] = {0, 0, 0}, c[3] = {1, 2, 2};
    nc_put_vara_double(id, var, s, c, v.data());
    nc_close(id);
    return p;
  };
  const bool fp32 = sizeof(cppwrf::real) == 4;
  const std::string wi8 = con("wi8", NC_DOUBLE, {0.1, 0.2, 0.3, 0.7});
  r = wrfrst_static_refusal(con("rst4", NC_FLOAT, {0.1, 0.2, 0.3, 0.7}), wi8, gw);
  check(r.empty() == fp32, "a real*4 wrfrst of a real*8 wrfinput: resumes in FP32, differs in FP64", r);
  r = wrfrst_static_refusal(con("rst8", NC_DOUBLE, {0.1, 0.2, 0.3, 0.7}), wi8, gw);
  check(r.empty(), "equal real*8 values resume", r);
  const double next = std::nextafter(0.3f, 1.0f);  // one unit in the last place of real*4 at one point
  r = wrfrst_static_refusal(con("rst4n", NC_FLOAT, {0.1, 0.2, next, 0.7}), wi8, gw);
  check(r.find("CON differs") != std::string::npos, "one value one real*4 ulp away refused", r);
  r = wrfrst_static_refusal(con("rst4l", NC_FLOAT, {0.1, 0.2, 0.3, 0.8}), wi8, gw);
  check(r.find("CON differs") != std::string::npos, "the last value changed refused", r);
  fs::remove_all(dir);
  std::printf("%s\n", fails ? "FAILED" : "PASSED");
  return fails ? 1 : 0;
#endif
}
