// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef CPPWRF_IO_CONFIG_HPP
#define CPPWRF_IO_CONFIG_HPP

#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace cppwrf::io {

struct ConfigError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

// The readers (get_*, has, mark_accessed) are const and may run in several threads at once on one Config (the tiles of
// a decomposed run share the run's configuration): they record the keys read under a lock of their own.
class Config {
 public:
  static Config load(const std::string& path, const std::vector<std::string>& overrides = {});
  static Config from_string(const std::string& text, const std::vector<std::string>& overrides = {});
  bool has(const std::string& key) const;
  std::string get_string(const std::string& key) const;                  // throws if missing
  std::string get_string(const std::string& key, const std::string& def) const;
  // the path of an input file: get_string(key, def) in the directory real.dir, or as it is when absolute (WRF opens the
  // namelist's name from its run directory)
  std::string input_path(const std::string& key, const std::string& def) const;
  long long   get_int(const std::string& key) const;     long long get_int(const std::string& key, long long def) const;
  double      get_double(const std::string& key) const;  double    get_double(const std::string& key, double def) const;
  bool        get_bool(const std::string& key) const;    bool      get_bool(const std::string& key, bool def) const; // true/false/1/0/yes/no
  std::vector<double> get_double_list(const std::string& key) const;     // comma separated
  // get_double's checks, the value rounded once to float (def as given): get_wrf_real in FP32 builds (below)
  double get_real4(const std::string& key) const;  double get_real4(const std::string& key, double def) const;
  std::vector<double> get_real4_list(const std::string& key) const;
  std::vector<std::string> keys() const;                                 // sorted
  std::string to_json() const;  // {"domain":{"nx":"512",...},...}; values as JSON strings
  std::vector<std::string> unaccessed_keys() const;
  void mark_accessed(const std::string& key) const;
  const std::map<std::string, std::string>& entries() const { return data_; }  // every key = value (not marked read)
  void erase_section(const std::string& section);  // removes every section.key (an ensemble's member: [ensemble])

 private:
  std::map<std::string, std::string> data_;
  mutable std::set<std::string> accessed_keys_;  // under keys_m_
  // a copy or move of a Config gets a lock of its own (its keys read are copied, the lock is not)
  struct KeysLock {
    mutable std::mutex m;
    KeysLock() = default;
    KeysLock(const KeysLock&) {}
    KeysLock& operator=(const KeysLock&) { return *this; }
  };
  KeysLock keys_m_;
  void note(const std::string& key) const;  // the key was read
  static Config parse(const std::string& text, const std::string& source_name, const std::vector<std::string>& overrides);
  void apply_overrides(const std::vector<std::string>& overrides);
};

} // namespace cppwrf::io

// get_wrf_real / get_wrf_real_list: a WRF REAL namelist value as the build's WRF reads it, held as a double. FP64
// builds (CPPWRF_DOUBLE, set for cppwrf_core and its users): get_double / get_double_list, by name (the FP64 objects
// stay the same byte for byte). FP32 builds: get_real4 / get_real4_list, the decimal rounded once to float as
// gfortran's READ into a real*4 (strtof), not through double and then to float (twice: 60.000001907348633 -> 60.0,
// WRF real*4 60.000004).
#if defined(CPPWRF_DOUBLE)
#define get_wrf_real get_double
#define get_wrf_real_list get_double_list
#else
#define get_wrf_real get_real4
#define get_wrf_real_list get_real4_list
#endif

#endif // CPPWRF_IO_CONFIG_HPP
