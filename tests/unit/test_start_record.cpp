// SPDX-License-Identifier: GPL-3.0-or-later
// io_netcdf::set_start_record and the readers that follow it: a variable of a wrfinput with two records is read at the
// record of the start time (input_wrf.F:1105-1157), whole-variable reads take one record only, a file that was not
// set and a variable without Time keep their first / all values.
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#include <unistd.h>

#ifdef CPPWRF_HAVE_NETCDF
#include <netcdf.h>

#include "cases/bdy_clock.hpp"
#include "cases/model.hpp"
#include "io/config.hpp"
#include "io_netcdf/wrf_readers.hpp"
#include "wrf_io/global_atts.hpp"
#endif

int main() {
#ifndef CPPWRF_HAVE_NETCDF
  std::printf("skip: a build without NetCDF\n");
  return 0;
#else
  namespace fs = std::filesystem;
  using namespace cppwrf::io_netcdf;
  int fails = 0;
  auto check = [&](bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    fails += !ok;
  };
  std::string pattern = (fs::temp_directory_path() / "cppwrf_test_start_record_XXXXXX").string();
  if (!::mkdtemp(pattern.data())) return 1;
  const fs::path dir(pattern);
  // record r: T00 = 10 r + 1, IFLAG = 100 r + 7, HGT(j, i) = 1000 r + 10 j + i; ZC (no Time) = 5, 6
  auto make = [&](const char* name) {
    const std::string p = (dir / name).string();
    int id, dt, ds, dx, dy, vt, v0, vi, vh, vz;
    nc_create(p.c_str(), NC_CLOBBER, &id);
    nc_def_dim(id, "Time", NC_UNLIMITED, &dt);
    nc_def_dim(id, "DateStrLen", 19, &ds);
    nc_def_dim(id, "west_east", 2, &dx);
    nc_def_dim(id, "south_north", 3, &dy);
    const int d2[2] = {dt, ds}, d3[3] = {dt, dy, dx};
    nc_def_var(id, "Times", NC_CHAR, 2, d2, &vt);
    nc_def_var(id, "T00", NC_FLOAT, 1, &dt, &v0);
    nc_def_var(id, "IFLAG", NC_INT, 1, &dt, &vi);
    nc_def_var(id, "HGT", NC_FLOAT, 3, d3, &vh);
    nc_def_var(id, "ZC", NC_FLOAT, 1, &dx, &vz);
    nc_put_att_text(id, NC_GLOBAL, "START_DATE", 19, "2026-10-12_00:00:00");
    nc_enddef(id);
    const char* times[2] = {"2026-10-11_18:00:00", "2026-10-12_00:00:00"};
    for (size_t r = 0; r < 2; ++r) {
      const size_t s2[2] = {r, 0}, c2[2] = {1, 19}, s3[3] = {r, 0, 0}, c3[3] = {1, 3, 2}, one = 1;
      nc_put_vara_text(id, vt, s2, c2, times[r]);
      const float t00 = float(10 * r + 1);
      const int flag = int(100 * r + 7);
      nc_put_vara_float(id, v0, &r, &one, &t00);
      nc_put_vara_int(id, vi, &r, &one, &flag);
      std::vector<float> h;
      for (int j = 0; j < 3; ++j)
        for (int i = 0; i < 2; ++i) h.push_back(float(1000 * int(r) + 10 * j + i));
      nc_put_vara_float(id, vh, s3, c3, h.data());
    }
    const float zc[2] = {5, 6};
    nc_put_var_float(id, vz, zc);
    nc_close(id);
    return p;
  };
  const std::string a = make("wrfinput_d01"), b = make("wrfinput_d02");
  const std::vector<std::string> t = record_times(a);
  check(t.size() == 2 && t[1].substr(0, 19) == "2026-10-12_00:00:00", "Times of both records");
  check(global_text_att(a, "START_DATE") == "2026-10-12_00:00:00" && global_text_att(a, "NONE").empty(), "text attribute");
  const auto start = cppwrf::io::Config::from_string("[real]\nstart_date = 2026-10-12_00:00:00\n");
  check(cppwrf::cases::select_start_record(start, (dir / "." / "wrfinput_d01").string()) == t[1],
        "select the simulation start by time through another spelling of the path");
  for (const auto& [path, r] : {std::pair{a, 1}, std::pair{b, 0}}) {
    int id = 0, v = 0;
    nc_open(path.c_str(), NC_NOWRITE, &id);
    check(start_record(id) == std::size_t(r), path + ": record " + std::to_string(r));
    double t00[2] = {-1, -1};
    nc_inq_varid(id, "T00", &v);
    check(start_record_size(id, v) == 1 && get_start_record(id, v, t00) == NC_NOERR && t00[0] == 10 * r + 1 && t00[1] == -1,
          "a scalar per record: its value of the start, one value written");
    int flag[2] = {-1, -1};
    nc_inq_varid(id, "IFLAG", &v);
    check(get_start_record(id, v, flag) == NC_NOERR && flag[0] == 100 * r + 7 && flag[1] == -1, "an integer");
    std::vector<float> h(12, -1.0f);
    nc_inq_varid(id, "HGT", &v);
    bool ok = start_record_size(id, v) == 6 && get_start_record(id, v, h.data()) == NC_NOERR;
    for (int n = 0; n < 12; ++n) ok = ok && h[std::size_t(n)] == (n < 6 ? float(1000 * r + 10 * (n / 2) + n % 2) : -1.0f);
    check(ok, "a 2-D field: the start's record, nothing past it");
    double zc[2] = {0, 0};
    nc_inq_varid(id, "ZC", &v);
    check(start_record_size(id, v) == 2 && get_start_record(id, v, zc) == NC_NOERR && zc[0] == 5 && zc[1] == 6,
          "a variable without Time: all its values");
    nc_close(id);
    const WArray w = read_window_var(path, "HGT", Window{});
    check(w[5] == 1000 * r + 21, "read_window_var");
  }
  // Times as wrf.exe's open checks it (wrf_io.F90:1081-1124): there, CHAR, 19 characters, at least one record
  auto times = [&](nc_type type, int len, size_t n) -> std::string {
    const std::string p = (dir / "times.nc").string();
    int id, d2[2], v;
    nc_create(p.c_str(), NC_CLOBBER, &id);
    nc_def_dim(id, "Time", NC_UNLIMITED, &d2[0]);
    nc_def_dim(id, "DateStrLen", size_t(len), &d2[1]);
    if (type != NC_NAT) nc_def_var(id, "Times", type, 2, d2, &v);
    nc_enddef(id);
    const std::string text = "2026-10-12_00:00:00.0000";
    const size_t st[2] = {0, 0}, ct[2] = {n, size_t(len)};
    if (type == NC_CHAR && n > 0) nc_put_vara_text(id, v, st, ct, text.c_str());
    nc_close(id);
    try {
      return record_times(p).at(0);
    } catch (const std::exception& e) {
      return std::string("error: ") + e.what();
    }
  };
  check(times(NC_CHAR, 19, 1) == "2026-10-12_00:00:00", "a valid Times");
  check(times(NC_NAT, 19, 1).find("Times is missing") != std::string::npos, "no Times: an error");
  check(times(NC_INT, 19, 1).find("not of type char") != std::string::npos, "Times of integers: an error");
  check(times(NC_CHAR, 20, 1).find("20 characters, not 19") != std::string::npos, "dates of 20 characters: an error");
  check(times(NC_CHAR, 19, 0).find("has no record") != std::string::npos, "Times without a record: an error");
  // the boundary record and dtbc (mediation_integrate.F:1485-1536) of a file that begins `offset` before the start
  using cppwrf::cases::BdyClock;
  const BdyClock at0{21600., 0.}, prev{21600., 21600.}, inside{21600., 25200.};
  check(at0.record(0) == 0 && at0.record(21599) == 0 && at0.record(21600) == 1 && at0.dtbc(60) == 60 && at0.dtbc(21660) == 60,
        "boundaries from the start on");
  check(prev.record(0) == 1 && prev.record(21600) == 2 && prev.dtbc(0) == 0 && prev.dtbc(60) == 60 && prev.dtbc(21600) == 0,
        "one interval before the start: its second record first");
  check(inside.record(0) == 1 && inside.dtbc(0) == 0 && inside.dtbc(60) == 60 && inside.record(18000) == 2 &&
            inside.dtbc(17940) == 17940 && inside.dtbc(18000) == 0,
        "a start inside an interval: dtbc is the time since the start until the next boundary time");
  // an input file's path: in real.dir, an absolute name as it is
  const auto cfg = cppwrf::io::Config::from_string("[real]\ndir = /run\nwrfinput = /in/a_d01\n");
  check(cfg.input_path("real.wrfinput", "x") == "/in/a_d01" && cfg.input_path("real.wrfbdy", "wrfbdy_d01") == "/run/wrfbdy_d01",
        "absolute and relative input names");
  // input_wrf.F:642-654
  using cppwrf::wrf_io::input_num_land_cat;
  check(input_num_land_cat(21, "USGS") == 21 && input_num_land_cat(0, "MODIFIED_IGBP_MODIS_NOAH  ") == 20 &&
            input_num_land_cat(1001, "USGS") == 24 && input_num_land_cat(-1, "") == 24,
        "NUM_LAND_CAT missing or invalid: 20 with MODIFIED_IGBP_MODIS_NOAH, else 24");
  std::error_code ec;
  fs::remove_all(dir, ec);
  std::printf("%s\n", fails ? "FAILED" : "PASS");
  return fails != 0;
#endif
}
