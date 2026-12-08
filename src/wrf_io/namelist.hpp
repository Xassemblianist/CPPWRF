// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Reader for WRF's namelist.input (Fortran namelist syntax: &group, key = v1, v2, ..., /).
#include <cstdlib>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace cppwrf::wrf_io {

class Namelist {
 public:
  static Namelist read(const std::string& path);
  static Namelist parse(const std::string& text);

  // Value for domain `dom` (1-based); a single value applies to all domains.
  std::optional<std::string> raw(const std::string& group, const std::string& key, int dom = 1) const;
  double get_real(const std::string& group, const std::string& key, double def, int dom = 1) const;
  // the value rounded once to float (strtof: gfortran's READ into a real*4), held as a double
  double get_real4(const std::string& group, const std::string& key, double def, int dom = 1) const;
  std::vector<std::string> values(const std::string& group, const std::string& key) const;
  const std::map<std::string, std::map<std::string, std::vector<std::string>>>& groups() const { return g_; }

 private:
  std::map<std::string, std::map<std::string, std::vector<std::string>>> g_;  // lower-case names
};

}  // namespace cppwrf::wrf_io

// get_wrf_nml_real: a REAL as the build's WRF reads it: get_real in FP64 builds (CPPWRF_DOUBLE, cppwrf_core's sources;
// by name: the FP64 objects stay the same), get_real4 in FP32 builds
#if defined(CPPWRF_DOUBLE)
#define get_wrf_nml_real get_real
#else
#define get_wrf_nml_real get_real4
#endif
