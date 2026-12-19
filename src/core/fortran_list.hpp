// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Values of Fortran list-directed and NAMELIST input (gfortran's READ (u, *) / READ (u, NML=...)) as the table
// readers of WRF's schemes see them: a real is [sign] digits [. digits] [exponent], the exponent a letter E, D or Q
// (any case) with an optional sign and digits, or a sign and digits without a letter (1.0+5); an integer is
// [sign] digits; r*c repeats the value c r times (r a positive integer). Anything else (std::stod's prefixes such as
// 1.76D-4 read as 1.76, hexadecimal, inf / nan, the null value r*) is an error here instead of a silently different
// number. The value is rounded once to the variable's kind (core/parse_real.hpp: gfortran's strtod / strtof).

#include <cctype>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/parse_real.hpp"

namespace cppwrf::fortran_list {

// s in the Fortran form of a real (above); out: the same with the exponent as e<sign><digits> for strtod
inline bool real_text(const std::string& s, std::string* out = nullptr) {
  std::size_t i = 0, n = s.size();
  std::string t;
  if (i < n && (s[i] == '+' || s[i] == '-')) t += s[i++];
  std::size_t digits = 0;
  while (i < n && std::isdigit(static_cast<unsigned char>(s[i]))) t += s[i++], ++digits;
  if (i < n && s[i] == '.') {
    t += s[i++];
    while (i < n && std::isdigit(static_cast<unsigned char>(s[i]))) t += s[i++], ++digits;
  }
  if (digits == 0) return false;
  if (i < n) {
    const char c = static_cast<char>(std::tolower(static_cast<unsigned char>(s[i])));
    if (c == 'e' || c == 'd' || c == 'q') ++i;
    else if (s[i] != '+' && s[i] != '-') return false;
    t += 'e';
    if (i < n && (s[i] == '+' || s[i] == '-')) t += s[i++];
    std::size_t ed = 0;
    while (i < n && std::isdigit(static_cast<unsigned char>(s[i]))) t += s[i++], ++ed;
    if (ed == 0 || i != n) return false;
  }
  if (out) *out = t;
  return true;
}

inline bool int_text(const std::string& s) {
  std::size_t i = (!s.empty() && (s[0] == '+' || s[0] == '-')) ? 1 : 0;
  if (i == s.size()) return false;
  for (; i < s.size(); ++i)
    if (!std::isdigit(static_cast<unsigned char>(s[i]))) return false;
  return true;
}

// a real of kind T read from s; where names the file and item for the error
template <typename T>
inline T real_value(const std::string& s, const std::string& where) {
  std::string t;
  if (!real_text(s, &t))
    throw std::runtime_error(where + ": '" + s + "' is not a number of Fortran list-directed input");
  return strto_kind<T>(t.c_str(), nullptr);
}

inline int int_value(const std::string& s, const std::string& where) {
  if (!int_text(s)) throw std::runtime_error(where + ": '" + s + "' is not an integer of Fortran list-directed input");
  try {
    return std::stoi(s);
  } catch (const std::exception&) {
    throw std::runtime_error(where + ": '" + s + "' is outside the INTEGER range");
  }
}

// r*c: c, r times; a token without a repeat count as it is; the null value r* (Fortran leaves the items unchanged)
// is an error. A quoted token (a character value) is kept as it is.
inline void expand_repeat(const std::string& tok, std::vector<std::string>& out, const std::string& where) {
  const std::size_t star = tok.find('*');
  if (star == std::string::npos || tok.empty() || tok[0] == '\'' || tok[0] == '"') {
    out.push_back(tok);
    return;
  }
  const std::string r = tok.substr(0, star), c = tok.substr(star + 1);
  if (r.empty() || !int_text(r) || r[0] == '+' || r[0] == '-')
    throw std::runtime_error(where + ": '" + tok + "' is not r*c with a repeat count r");
  const long n = std::strtol(r.c_str(), nullptr, 10);
  if (n < 1 || n > 1000000) throw std::runtime_error(where + ": repeat count of '" + tok + "' out of range");
  if (c.empty())
    throw std::runtime_error(where + ": '" + tok + "' is Fortran's null value (r*): not supported in tables");
  for (long k = 0; k < n; ++k) out.push_back(c);
}

}  // namespace cppwrf::fortran_list
