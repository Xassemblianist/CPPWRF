// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// A real-data nest without an input file (WRF input_from_file = .false., share/mediation_integrate.F:771-786): the
// pointwise parts of its start, in WRF's order of operations (T = WRF's REAL of the build).
#include <cstddef>
#include <vector>

#include "core/mut.hpp"
#include "core/libm.hpp"

namespace cppwrf::cases::from_parent {

// dyn_em/start_em.F:569-603: the terrain block (not a restart, a domain with input_from_file) stops on a t_2 that is
// zero at (its, kte-1, jts), the mark of an input of WRF 3. t_2 is the field start_domain gets: with
// fine_input_stream = 2 the parent's, interpolated (THM is no field of stream 2), not the one of the nest's file.
template <class T>
inline bool old_thm(bool input_from_file, bool restart, T t2_top_corner) {
  return input_from_file && !restart && t2_top_corner == T(0);
}
inline constexpr const char* old_thm_message =
    "start_em: Cannot use moist theta option with old data (THM is 0 at the first point of the top level)";

// dyn_em/start_em.F:697-713 (more than one domain, a real run): pb, t_init and alb of one column from the MUB the
// domain already has. With input_from_file = .false. start_em skips its terrain block (569-654), so MUB and PHB stay
// what they were (a nest: med_interp_domain's); with .true. this follows the terrain block.
template <class T>
struct BaseProfile {
  T t00, p00, a, tiso, a_strat, p_strat, p_top;
};
template <class T>
inline T base_alb(T pb, T t_init) {
  constexpr T r_d = T(287), cp = T(7) * r_d / T(2), cv = cp - r_d, cvpm = -cv / cp, p1000mb = T(100000), t0 = T(300);
  return (r_d / p1000mb) * (t_init + t0) * libm::pow(pb / p1000mb, cvpm);
}
template <class T>
inline void base_from_mub(const BaseProfile<T>& q, T mub, T c3h, T c4h, T& pb, T& t_init, T& alb) {
  constexpr T r_d = T(287), cp = T(7) * r_d / T(2), t0 = T(300);
  pb = c3h * mub + c4h + q.p_top;
  const T warm = q.t00 + q.a * libm::log(pb / q.p00);
  T temp = q.tiso > warm ? q.tiso : warm;
  if (pb < q.p_strat) temp = q.tiso + q.a_strat * libm::log(pb / q.p_strat);
  t_init = temp * libm::pow(q.p00 / pb, mut("base") ? T(0.2857) : r_d / cp) - t0;
  alb = base_alb(pb, t_init);
}

// dyn_em/start_em.F:373-519: the centre latitude or longitude of a nest without an input file. a: XLAT or XLONG at the
// mass points (j * nx + i); ide = nx + 1, jde = ny + 1. One point, or the average of two or four, by the parity of ide
// and jde; the sums in WRF's order (lower left, lower right, upper left, upper right).
template <class T>
inline T centre(const std::vector<T>& a, int nx, int ny) {
  const int ide = nx + 1, jde = ny + 1;
  auto at = [&](int i, int j) { return a[std::size_t(j - 1) * std::size_t(nx) + std::size_t(i - 1)]; };
  const bool ei = ide % 2 == 0, ej = jde % 2 == 0;
  if (ei && ej) return at(ide / 2, jde / 2);
  if (!ei && ej) return (at((ide - 1) / 2, jde / 2) + at((ide + 1) / 2, jde / 2)) * T(0.50);
  if (ei) return (at(ide / 2, (jde - 1) / 2) + at(ide / 2, (jde + 1) / 2)) * T(0.50);
  const int i1 = (ide - 1) / 2, i2 = (ide + 1) / 2, j1 = (jde - 1) / 2, j2 = (jde + 1) / 2;
  return (at(i1, j1) + at(i2, j1) + at(i1, j2) + at(i2, j2)) * T(0.25);
}

}  // namespace cppwrf::cases::from_parent
