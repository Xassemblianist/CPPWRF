// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// aer_opt = 2 (and aer_opt = 3's optical properties): WRF phys/module_ra_aerosol.F calc_aerosol_rrtmg_sw for one
// column (J. A. Ruiz-Arias): the AOD at 550 nm spread over the 14 RRTMG shortwave bands by the Angstrom exponent
// (aer_angexp_opt = 1: the namelist's constant; 3: calc_spectral_aod_rrtmg_sw, Lagrange interpolation in the
// relative humidity of calc_relative_humidity in the Shettle-Fenn tables of aer_type), distributed in the vertical
// by aod_profiler (exponential profile, scale height 2500 m; aer_opt = 3: the given layer AODs instead), the single
// scattering albedo and asymmetry parameter (aer_ssa_opt / aer_asy_opt = 1: constants; 3: calc_spectral_ssa/asy_rrtmg_sw
// per layer), and the 2D diagnostics AOD5502D, ANGEXP2D, AERSSA2D, AERASY2D. rrtmg_sw takes the layer properties as
// iaer = 10 (taua, ssaa, asma; 0, 1, 0 in the layer above the model top). WRF's gfortran build vectorises the
// vertical loops of calc_relative_humidity and aod_profiler (libmvec exp lanes: vm::exp with the level index).
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/backend.hpp"
#include "core/libm.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_common/strided.hpp"

namespace cppwrf::phys {

// the namelist options (aer_opt = 3: radiation_driver's taer_* parameters) and what depends on them only
struct AerRrtmgParams {
  int aer_opt = 2;
  int type = 1, angexp_opt = 1, ssa_opt = 1, asy_opt = 1;  // aer_aod550_opt: 1 (aer_opt 2), 2 (aer_opt 3)
  rb aod_val = 0, angexp_val = 0, ssa_val = 0, asy_val = 0;  // angexp_val clamped to [-0.3, 2.5]
  rb aod_rate[14] = {};  // aer_angexp_opt = 1: the band's AOD per AOD at 550 nm
  rb x[4] = {};          // aer_angexp_opt = 3: log(band centre / 0.55 um) of bands 8-11 (0.4-1 um)
  rb xx = 0;             // sum of x * x
  const rb* lut = nullptr;  // aer_type's raod, ssa, asy tables: [3][8 RH steps][14 bands] (aer_rrtmg_lut)
};

namespace aer_detail {
// mid-band wavelengths (um) of calc_aerosol_rrtmg_sw
inline constexpr double lower_wvl[14] = {3.077, 2.500, 2.150, 1.942, 1.626, 1.299, 1.242,
                                         0.7782, 0.6250, 0.4415, 0.3448, 0.2632, 0.2000, 3.846};
inline constexpr double upper_wvl[14] = {3.846, 3.077, 2.500, 2.150, 1.942, 1.626, 1.299,
                                         1.2420, 0.7782, 0.6250, 0.4415, 0.3448, 0.2632, 12.195};
// calc_spectral_aod_rrtmg_sw: raod_lut(aer_type, band, rh step) as [type-1][rh-1][band-1]
inline constexpr double raod_lut[3][8][14] = {
    {
        {0.0735, 0.0997, 0.1281, 0.1529, 0.1882, 0.2512, 0.3010, 0.4550, 0.7159, 1.0357, 1.3582, 1.6760, 2.2523, 0.0582},
        {0.0741, 0.1004, 0.1289, 0.1537, 0.1891, 0.2522, 0.3021, 0.4560, 0.7166, 1.0351, 1.3547, 1.6687, 2.2371, 0.0587},
        {0.0752, 0.1017, 0.1304, 0.1554, 0.1909, 0.2542, 0.3042, 0.4580, 0.7179, 1.0342, 1.3485, 1.6559, 2.2102, 0.0596},
        {0.0766, 0.1034, 0.1323, 0.1575, 0.1932, 0.2567, 0.3068, 0.4605, 0.7196, 1.0332, 1.3411, 1.6407, 2.1785, 0.0608},
        {0.0807, 0.1083, 0.1379, 0.1635, 0.1998, 0.2639, 0.3143, 0.4677, 0.7244, 1.0305, 1.3227, 1.6031, 2.1006, 0.0644},
        {0.0884, 0.1174, 0.1482, 0.1746, 0.2118, 0.2769, 0.3277, 0.4805, 0.7328, 1.0272, 1.2977, 1.5525, 1.9976, 0.0712},
        {0.1072, 0.1391, 0.1724, 0.2006, 0.2396, 0.3066, 0.3581, 0.5087, 0.7510, 1.0231, 1.2622, 1.4818, 1.8565, 0.0878},
        {0.1286, 0.1635, 0.1991, 0.2288, 0.2693, 0.3377, 0.3895, 0.5372, 0.7686, 1.0213, 1.2407, 1.4394, 1.7739, 0.1072},
    },
    {
        {0.1244, 0.1587, 0.1939, 0.2233, 0.2635, 0.3317, 0.3835, 0.5318, 0.7653, 1.0344, 1.3155, 1.5885, 2.0706, 0.1033},
        {0.1159, 0.1491, 0.1834, 0.2122, 0.2518, 0.3195, 0.3712, 0.5207, 0.7585, 1.0331, 1.3130, 1.5833, 2.0601, 0.0956},
        {0.1093, 0.1416, 0.1752, 0.2035, 0.2427, 0.3099, 0.3615, 0.5118, 0.7529, 1.0316, 1.3083, 1.5739, 2.0408, 0.0898},
        {0.1062, 0.1381, 0.1712, 0.1993, 0.2382, 0.3052, 0.3567, 0.5074, 0.7501, 1.0302, 1.3025, 1.5620, 2.0168, 0.0870},
        {0.1045, 0.1361, 0.1690, 0.1970, 0.2357, 0.3025, 0.3540, 0.5049, 0.7486, 1.0271, 1.2864, 1.5297, 1.9518, 0.0854},
        {0.1065, 0.1384, 0.1716, 0.1997, 0.2386, 0.3056, 0.3571, 0.5078, 0.7504, 1.0227, 1.2603, 1.4780, 1.8492, 0.0872},
        {0.1147, 0.1478, 0.1820, 0.2107, 0.2503, 0.3179, 0.3696, 0.5192, 0.7575, 1.0146, 1.2116, 1.3830, 1.6658, 0.0946},
        {0.1247, 0.1590, 0.1943, 0.2237, 0.2639, 0.3322, 0.3840, 0.5322, 0.7656, 1.0082, 1.1719, 1.3075, 1.5252, 0.1036},
    },
    {
        {0.3053, 0.3507, 0.3932, 0.4261, 0.4681, 0.5334, 0.5797, 0.6962, 0.8583, 1.0187, 1.1705, 1.3049, 1.5205, 0.2748},
        {0.3566, 0.4023, 0.4443, 0.4765, 0.5170, 0.5792, 0.6227, 0.7298, 0.8756, 1.0162, 1.1472, 1.2614, 1.4415, 0.3256},
        {0.4359, 0.4803, 0.5203, 0.5505, 0.5879, 0.6441, 0.6828, 0.7756, 0.8985, 1.0135, 1.1198, 1.2109, 1.3518, 0.4051},
        {0.5128, 0.5544, 0.5913, 0.6187, 0.6523, 0.7020, 0.7358, 0.8149, 0.9174, 1.0115, 1.0995, 1.1740, 1.2875, 0.4835},
        {0.6479, 0.6816, 0.7108, 0.7320, 0.7575, 0.7946, 0.8193, 0.8752, 0.9455, 1.0092, 1.0728, 1.1263, 1.2061, 0.6236},
        {0.7582, 0.7831, 0.8043, 0.8196, 0.8377, 0.8636, 0.8806, 0.9184, 0.9649, 1.0080, 1.0564, 1.0973, 1.1576, 0.7399},
        {0.8482, 0.8647, 0.8785, 0.8884, 0.9000, 0.9164, 0.9272, 0.9506, 0.9789, 1.0072, 1.0454, 1.0780, 1.1256, 0.8360},
        {0.8836, 0.8965, 0.9073, 0.9149, 0.9239, 0.9365, 0.9448, 0.9626, 0.9841, 1.0069, 1.0415, 1.0712, 1.1145, 0.8741},
    },
};
// calc_spectral_ssa_rrtmg_sw: ssa_lut
inline constexpr double ssa_lut[3][8][14] = {
    {
        {0.8730, 0.6695, 0.8530, 0.8601, 0.8365, 0.7949, 0.8113, 0.8810, 0.9305, 0.9436, 0.9532, 0.9395, 0.8007, 0.8634},
        {0.8428, 0.6395, 0.8571, 0.8645, 0.8408, 0.8007, 0.8167, 0.8845, 0.9326, 0.9454, 0.9545, 0.9416, 0.8070, 0.8589},
        {0.8000, 0.6025, 0.8668, 0.8740, 0.8503, 0.8140, 0.8309, 0.8943, 0.9370, 0.9489, 0.9577, 0.9451, 0.8146, 0.8548},
        {0.7298, 0.5666, 0.9030, 0.9049, 0.8863, 0.8591, 0.8701, 0.9178, 0.9524, 0.9612, 0.9677, 0.9576, 0.8476, 0.8578},
        {0.7010, 0.5606, 0.9312, 0.9288, 0.9183, 0.9031, 0.9112, 0.9439, 0.9677, 0.9733, 0.9772, 0.9699, 0.8829, 0.8590},
        {0.6933, 0.5620, 0.9465, 0.9393, 0.9346, 0.9290, 0.9332, 0.9549, 0.9738, 0.9782, 0.9813, 0.9750, 0.8980, 0.8594},
        {0.6842, 0.5843, 0.9597, 0.9488, 0.9462, 0.9470, 0.9518, 0.9679, 0.9808, 0.9839, 0.9864, 0.9794, 0.9113, 0.8648},
        {0.6786, 0.5897, 0.9658, 0.9522, 0.9530, 0.9610, 0.9651, 0.9757, 0.9852, 0.9871, 0.9883, 0.9835, 0.9236, 0.8618},
    },
    {
        {0.4063, 0.3663, 0.4093, 0.4205, 0.4487, 0.4912, 0.5184, 0.5743, 0.6233, 0.6392, 0.6442, 0.6408, 0.6105, 0.4094},
        {0.4113, 0.3654, 0.4215, 0.4330, 0.4604, 0.5022, 0.5293, 0.5848, 0.6336, 0.6493, 0.6542, 0.6507, 0.6205, 0.4196},
        {0.4500, 0.3781, 0.4924, 0.5050, 0.5265, 0.5713, 0.6048, 0.6274, 0.6912, 0.7714, 0.7308, 0.7027, 0.6772, 0.4820},
        {0.5075, 0.4139, 0.5994, 0.6127, 0.6350, 0.6669, 0.6888, 0.7333, 0.7704, 0.7809, 0.7821, 0.7762, 0.7454, 0.5709},
        {0.5596, 0.4570, 0.7009, 0.7118, 0.7317, 0.7583, 0.7757, 0.8093, 0.8361, 0.8422, 0.8406, 0.8337, 0.8036, 0.6525},
        {0.6008, 0.4971, 0.7845, 0.7906, 0.8075, 0.8290, 0.8418, 0.8649, 0.8824, 0.8849, 0.8815, 0.8739, 0.8455, 0.7179},
        {0.6401, 0.5407, 0.8681, 0.8664, 0.8796, 0.8968, 0.9043, 0.9159, 0.9244, 0.9234, 0.9182, 0.9105, 0.8849, 0.7796},
        {0.6567, 0.5618, 0.9073, 0.9077, 0.9182, 0.9279, 0.9325, 0.9398, 0.9440, 0.9413, 0.9355, 0.9278, 0.9039, 0.8040},
    },
    {
        {0.9697, 0.9183, 0.9749, 0.9820, 0.9780, 0.9712, 0.9708, 0.9778, 0.9831, 0.9827, 0.9826, 0.9723, 0.8763, 0.9716},
        {0.9070, 0.8491, 0.9730, 0.9816, 0.9804, 0.9742, 0.9738, 0.9802, 0.9847, 0.9841, 0.9838, 0.9744, 0.8836, 0.9546},
        {0.8378, 0.7761, 0.9797, 0.9827, 0.9829, 0.9814, 0.9812, 0.9852, 0.9882, 0.9875, 0.9871, 0.9791, 0.9006, 0.9348},
        {0.7866, 0.7249, 0.9890, 0.9822, 0.9856, 0.9917, 0.9924, 0.9932, 0.9943, 0.9938, 0.9933, 0.9887, 0.9393, 0.9204},
        {0.7761, 0.7164, 0.9959, 0.9822, 0.9834, 0.9941, 0.9955, 0.9952, 0.9960, 0.9956, 0.9951, 0.9922, 0.9538, 0.9152},
        {0.7671, 0.7114, 0.9902, 0.9786, 0.9838, 0.9954, 0.9970, 0.9965, 0.9971, 0.9968, 0.9964, 0.9943, 0.9644, 0.9158},
        {0.7551, 0.7060, 0.9890, 0.9743, 0.9807, 0.9966, 0.9989, 0.9978, 0.9982, 0.9980, 0.9978, 0.9964, 0.9757, 0.9122},
        {0.7439, 0.7000, 0.9870, 0.9695, 0.9769, 0.9970, 1.0000, 0.9984, 0.9988, 0.9986, 0.9984, 0.9975, 0.9825, 0.9076},
    },
};
// calc_spectral_asy_rrtmg_sw: asy_lut
inline constexpr double asy_lut[3][8][14] = {
    {
        {0.7444, 0.7711, 0.7306, 0.7103, 0.6693, 0.6267, 0.6169, 0.6207, 0.6341, 0.6497, 0.6630, 0.6748, 0.7208, 0.7419},
        {0.7444, 0.7747, 0.7314, 0.7110, 0.6711, 0.6301, 0.6210, 0.6251, 0.6392, 0.6551, 0.6680, 0.6799, 0.7244, 0.7436},
        {0.7438, 0.7845, 0.7341, 0.7137, 0.6760, 0.6381, 0.6298, 0.6350, 0.6497, 0.6657, 0.6790, 0.6896, 0.7300, 0.7477},
        {0.7336, 0.7934, 0.7425, 0.7217, 0.6925, 0.6665, 0.6616, 0.6693, 0.6857, 0.7016, 0.7139, 0.7218, 0.7495, 0.7574},
        {0.7111, 0.7865, 0.7384, 0.7198, 0.6995, 0.6864, 0.6864, 0.6987, 0.7176, 0.7326, 0.7427, 0.7489, 0.7644, 0.7547},
        {0.7009, 0.7828, 0.7366, 0.7196, 0.7034, 0.6958, 0.6979, 0.7118, 0.7310, 0.7452, 0.7542, 0.7593, 0.7692, 0.7522},
        {0.7226, 0.8127, 0.7621, 0.7434, 0.7271, 0.7231, 0.7248, 0.7351, 0.7506, 0.7622, 0.7688, 0.7719, 0.7756, 0.7706},
        {0.7296, 0.8219, 0.7651, 0.7513, 0.7404, 0.7369, 0.7386, 0.7485, 0.7626, 0.7724, 0.7771, 0.7789, 0.7790, 0.7760},
    },
    {
        {0.7399, 0.7372, 0.7110, 0.6916, 0.6582, 0.6230, 0.6147, 0.6214, 0.6412, 0.6655, 0.6910, 0.7124, 0.7538, 0.7395},
        {0.7400, 0.7419, 0.7146, 0.6952, 0.6626, 0.6287, 0.6209, 0.6280, 0.6481, 0.6723, 0.6974, 0.7180, 0.7575, 0.7432},
        {0.7363, 0.7614, 0.7303, 0.7100, 0.6815, 0.6550, 0.6498, 0.6590, 0.6802, 0.7032, 0.7255, 0.7430, 0.7735, 0.7580},
        {0.7180, 0.7701, 0.7358, 0.7163, 0.6952, 0.6807, 0.6801, 0.6935, 0.7160, 0.7370, 0.7553, 0.7681, 0.7862, 0.7623},
        {0.7013, 0.7733, 0.7374, 0.7203, 0.7057, 0.7006, 0.7035, 0.7192, 0.7415, 0.7596, 0.7739, 0.7827, 0.7906, 0.7596},
        {0.6922, 0.7773, 0.7404, 0.7264, 0.7170, 0.7179, 0.7228, 0.7389, 0.7595, 0.7746, 0.7851, 0.7909, 0.7918, 0.7562},
        {0.6928, 0.7875, 0.7491, 0.7393, 0.7345, 0.7397, 0.7455, 0.7602, 0.7773, 0.7883, 0.7944, 0.7970, 0.7912, 0.7555},
        {0.7021, 0.7989, 0.7590, 0.7512, 0.7613, 0.7746, 0.7718, 0.7727, 0.7867, 0.7953, 0.7988, 0.7994, 0.7906, 0.7600},
    },
    {
        {0.6620, 0.7011, 0.7111, 0.7068, 0.6990, 0.6918, 0.6883, 0.6827, 0.6768, 0.6773, 0.6863, 0.6940, 0.7245, 0.6719},
        {0.6880, 0.7394, 0.7297, 0.7240, 0.7162, 0.7083, 0.7038, 0.6957, 0.6908, 0.6917, 0.6952, 0.7035, 0.7356, 0.6977},
        {0.7266, 0.7970, 0.7666, 0.7593, 0.7505, 0.7427, 0.7391, 0.7293, 0.7214, 0.7210, 0.7212, 0.7265, 0.7519, 0.7340},
        {0.7683, 0.8608, 0.8120, 0.8030, 0.7826, 0.7679, 0.7713, 0.7760, 0.7723, 0.7716, 0.7726, 0.7767, 0.7884, 0.7768},
        {0.7776, 0.8727, 0.8182, 0.8083, 0.7985, 0.7939, 0.7953, 0.7913, 0.7846, 0.7870, 0.7899, 0.7918, 0.7969, 0.7870},
        {0.7878, 0.8839, 0.8231, 0.8130, 0.8050, 0.7977, 0.7945, 0.7932, 0.7955, 0.7992, 0.8025, 0.8035, 0.8055, 0.7956},
        {0.8005, 0.8957, 0.8273, 0.8179, 0.8105, 0.8035, 0.8010, 0.8030, 0.8081, 0.8108, 0.8143, 0.8174, 0.8174, 0.8042},
        {0.8104, 0.9034, 0.8294, 0.8212, 0.8144, 0.8087, 0.8077, 0.8118, 0.8175, 0.8202, 0.8239, 0.8265, 0.8246, 0.8095},
    },
};
}  // namespace aer_detail

// the host side: the options checked as calc_aerosol_rrtmg_sw checks them (its wrf_error_fatal messages), aod_rate and
// x, xx computed as WRF computes them (scalar pow / log, the build's real), lut filled with aer_type's tables
inline AerRrtmgParams aer_rrtmg_params(int aer_opt, int type, int aod_opt, int angexp_opt, int ssa_opt, int asy_opt,
                                       rb aod_val, rb angexp_val, rb ssa_val, rb asy_val, std::vector<rb>& lut) {
  AerRrtmgParams p;
  p.aer_opt = aer_opt;
  if (aer_opt == 3) {  // radiation_driver: taer_type = 1, taer_aod550_opt = 2, taer_angexp/ssa/asy_opt = 3
    type = 1; aod_opt = 2; angexp_opt = 3; ssa_opt = 3; asy_opt = 3;
  }
  if (aer_opt == 2 && aod_opt != 1)
    throw std::runtime_error("radiation: aer_aod550_opt = " + std::to_string(aod_opt) +
                             " is not ported (1: aer_aod550_val; 2 reads auxinput15)");
  for (int o : {angexp_opt, ssa_opt, asy_opt})
    if (o != 1 && o != 3)
      throw std::runtime_error("radiation: aer_angexp_opt / aer_ssa_opt / aer_asy_opt = " + std::to_string(o) +
                               " is not ported (1: the namelist value; 3: from aer_type and the relative humidity; 2 "
                               "reads auxinput15)");
  if ((angexp_opt == 3 || ssa_opt == 3 || asy_opt == 3) && (type < 1 || type > 3))
    throw std::runtime_error("radiation: aer_type must be 1, 2 or 3");
  if (aod_opt == 1 && aod_val < rb(0)) throw std::runtime_error("aer_aod550_val must be positive.");
  if (ssa_opt == 1 && (ssa_val < rb(0) || ssa_val > rb(1)))
    throw std::runtime_error("aer_ssa_val must be within [0,1].");
  if (asy_opt == 1 && (asy_val < rb(0) || asy_val > rb(1)))  // calc_aerosol_rrtmg_sw tests [0, 1]
    throw std::runtime_error("aer_asy_val must be withing [-1,1].");
  p.type = type; p.angexp_opt = angexp_opt; p.ssa_opt = ssa_opt; p.asy_opt = asy_opt;
  p.aod_val = aod_val; p.ssa_val = ssa_val; p.asy_val = asy_val;
  p.angexp_val = c_min(rb(2.5), c_max(rb(-0.3), angexp_val));
  using namespace aer_detail;
  if (angexp_opt == 1) {
    const rb a = p.angexp_val;
    for (int nb = 0; nb < 14; ++nb) {
      const rb u = rb(upper_wvl[nb]), l = rb(lower_wvl[nb]);
      if ((a < rb(0.999)) || (a > rb(1.001)))
        p.aod_rate[nb] = ((libm::pow(rb(0.55), a)) * (libm::pow(u, rb(1.) - a) - libm::pow(l, rb(1.) - a))) /
                         ((rb(1.) - a) * (u - l));
      else
        p.aod_rate[nb] = (rb(0.55) / (u - l)) * libm::log(u / l);
    }
  }
  p.xx = rb(0);
  for (int n = 0; n < 4; ++n) {  // nb = 8 .. N_BANDS-3
    const int nb = 7 + n;
    p.x[n] = libm::log(rb(0.5) * (rb(lower_wvl[nb]) + rb(upper_wvl[nb])) / rb(0.55));
    p.xx = p.xx + p.x[n] * p.x[n];
  }
  lut.assign(3 * 8 * 14, rb(0));
  if (type >= 1 && type <= 3)
    for (int r = 0; r < 8; ++r)
      for (int b = 0; b < 14; ++b) {
        lut[(0 * 8 + r) * 14 + b] = rb(raod_lut[type - 1][r][b]);
        lut[(1 * 8 + r) * 14 + b] = rb(ssa_lut[type - 1][r][b]);
        lut[(2 * 8 + r) * 14 + b] = rb(asy_lut[type - 1][r][b]);
      }
  return p;
}

// calc_relative_humidity at level k of an nz-level column (Bolton's es; WRF's loop over k vectorised)
CPPWRF_HD inline rb aer_rh(rb p, rb t, rb qv, int k, int nz) {
  const rb tc = t - rb(273.15);
  const rb rv = c_max(rb(0.), qv);
  const rb es = rb(6.112) * vm::exp((rb(17.6) * tc) / (tc + rb(243.5)), k, nz);
  const rb e = rb(0.01) * rv * p / (rv + rb(0.62197));
  return c_min(rb(99.), c_max(rb(0.), rb(100.) * e / es));
}

// calc_spectral_*_rrtmg_sw: the Lagrange interpolation in rh of table t (0 raod, 1 ssa, 2 asy) in band b, times f
CPPWRF_HD inline rb aer_lagrange(const rb* lut, int t, int b, rb rh, rb f, bool times_f) {
  constexpr int n_rh = 8;
  const rb rhs[n_rh] = {rb(0.), rb(50.), rb(70.), rb(80.), rb(90.), rb(95.), rb(98.), rb(99.)};
  int ii = 1;
  while ((ii <= n_rh) && (rh > rhs[ii - 1])) ii = ii + 1;
  const int imin = ii - 4 / 2 - 1 > 1 ? ii - 4 / 2 - 1 : 1;
  const int imax = ii + 4 / 2 < n_rh ? ii + 4 / 2 : n_rh;
  rb v = rb(0.);
  for (int jj = imin; jj <= imax; ++jj) {
    rb lj = rb(1.);
    for (int k = imin; k <= imax; ++k)
      if (k != jj) lj = lj * (rh - rhs[k - 1]) / (rhs[jj - 1] - rhs[k - 1]);
    const rb lv = lut[(t * 8 + (jj - 1)) * 14 + b];
    v = times_f ? v + lj * lv * f : v + lj * lv;
  }
  return v;
}

// One column (bottom to top, nz levels; strided views): p (Pa), t (K), qv, dz8w (m), ht (m); aer_opt = 3: aod3
// (TAOD5503D's layer AODs at 550 nm) and aod2 (TAOD5502D), p_above (p at level nz, read by the ANGEXP2D weights);
// out: prop[(q * 14 + b) * nz + k] (q = 0 tau, 1 ssa, 2 asy; AOD5503D = the tau of band 10, b = 9, 0.4415-0.625
// um) and the 2D diagnostics.
CPPWRF_HD inline void aer_rrtmg_column(const AerRrtmgParams& P, int nz, rb ht, CSD p, CSD t, CSD qv, CSD dz, CSD aod3,
                                       rb aod2_in, rb p_above, SD prop, rb& aod5502d, rb& angexp2d,
                                       rb& aerssa2d, rb& aerasy2d) {
  auto tau = [&](int b, int k) -> rb& { return prop[b * nz + k]; };
  auto ssa = [&](int b, int k) -> rb& { return prop[(14 + b) * nz + k]; };
  auto asy = [&](int b, int k) -> rb& { return prop[(28 + b) * nz + k]; };
  const bool three_d = P.aer_opt == 3;
  const rb aod2 = three_d ? aod2_in : P.aod_val;  // aer_aod550_opt 2 (aer_opt 3: TAOD5502D) / 1
  aod5502d = aod2;
  rb spc[14];
  if (P.angexp_opt == 1) {
    for (int nb = 0; nb < 14; ++nb) spc[nb] = aod2 * P.aod_rate[nb];
    angexp2d = P.angexp_val;
  } else if (!three_d) {  // calc_spectral_aod_rrtmg_sw at the surface (rh of level 1)
    const rb rh0 = aer_rh(p[0], t[0], qv[0], 0, nz);
    for (int nb = 0; nb < 14; ++nb) spc[nb] = aer_lagrange(P.lut, 0, nb, rh0, aod2, true);
    rb xy = rb(0), xx = rb(0);
    for (int n = 0; n < 4; ++n) {
      xy = xy + P.x[n] * libm::log(spc[7 + n] / aod2);
      xx = xx + P.x[n] * P.x[n];
    }
    angexp2d = -(xy / rb(4)) / (xx / rb(4));
  } else {  // aer_opt = 3: the layer AODs of every band from TAOD5503D, ANGEXP2D the pressure-weighted mean
    angexp2d = rb(0.0);
    for (int k = 0; k < nz; ++k) {
      const rb rh = aer_rh(p[k], t[k], qv[k], k, nz);
      for (int nb = 0; nb < 14; ++nb) tau(nb, k) = aer_lagrange(P.lut, 0, nb, rh, aod3[k], true);
    }
    for (int k = 0; k < nz; ++k) {
      rb xy = rb(0), xx = rb(0);
      for (int n = 0; n < 4; ++n) {
        xy = xy + P.x[n] * libm::log(tau(7 + n, k) / aod3[k]);
        xx = xx + P.x[n] * P.x[n];
      }
      const rb pk1 = k + 1 < nz ? p[k + 1] : p_above;
      angexp2d = angexp2d - (xy / rb(4)) / (xx / rb(4)) * (p[k] - pk1) / (p[0] - p[nz - 1]);
    }
  }
  if (!three_d) {  // aod_profiler: exponential profile with a 2500 m scale height
    constexpr rb sh = rb(2500.);
    rb z = ht + rb(0.5) * dz[0];
    for (int k = 1; k < nz; ++k) z = z + rb(0.5) * (dz[k - 1] + dz[k]);
    const rb htoa = z + rb(0.5) * dz[nz - 1];
    const rb e0 = libm::exp(-(ht / sh)), e1 = libm::exp(-(htoa / sh));
    for (int nb = 0; nb < 14; ++nb) {
      const rb aod_scale = spc[nb] / (sh * (e0 - e1));
      z = ht + rb(0.5) * dz[0];
      for (int k = 0; k < nz; ++k) {
        if (k > 0) z = z + rb(0.5) * (dz[k - 1] + dz[k]);
        tau(nb, k) = aod_scale * dz[k] * vm::exp(-(z / sh), k, nz);
      }
    }
  }
  if (P.ssa_opt == 1 && P.asy_opt == 1) {
    for (int k = 0; k < nz; ++k)
      for (int nb = 0; nb < 14; ++nb) { ssa(nb, k) = P.ssa_val; asy(nb, k) = P.asy_val; }
  } else {
    for (int k = 0; k < nz; ++k) {
      const rb rh = aer_rh(p[k], t[k], qv[k], k, nz);
      for (int nb = 0; nb < 14; ++nb) {
        ssa(nb, k) = P.ssa_opt == 1 ? P.ssa_val : aer_lagrange(P.lut, 1, nb, rh, rb(0), false);
        asy(nb, k) = P.asy_opt == 1 ? P.asy_val : aer_lagrange(P.lut, 2, nb, rh, rb(0), false);
      }
    }
  }
  if (P.ssa_opt == 1) {
    aerssa2d = P.ssa_val;
  } else {
    aerssa2d = rb(0);
    for (int nb = 7; nb <= 10; ++nb) aerssa2d = aerssa2d + ssa(nb, 0);
    aerssa2d = aerssa2d / rb(4);
  }
  if (P.asy_opt == 1) {
    aerasy2d = P.asy_val;
  } else {
    aerasy2d = rb(0);
    for (int nb = 7; nb <= 10; ++nb) aerasy2d = aerasy2d + asy(nb, 0);
    aerasy2d = aerasy2d / rb(4);
  }
}

// module_mp_thompson.F RSLF (the liquid saturation mixing ratio gt_aod calls)
CPPWRF_HD inline rb aer_rslf(rb p, rb t) {
  constexpr rb c0 = rb(.611583699E03), c1 = rb(.444606896E02), c2 = rb(.143177157E01), c3 = rb(.264224321E-1),
               c4 = rb(.299291081E-3), c5 = rb(.203154182E-5), c6 = rb(.702620698E-8), c7 = rb(.379534310E-11),
               c8 = rb(-.321582393E-13);
  const rb x = c_max(rb(-80.), t - rb(273.16));
  rb esl = c0 + x * (c1 + x * (c2 + x * (c3 + x * (c4 + x * (c5 + x * (c6 + x * (c7 + x * c8)))))));
  esl = c_min(esl, p * rb(0.15));
  return rb(.622) * esl / (p - esl);
}

// gt_aod's lookup_tabl(RH index, temperature index, 1 water-friendly / 2 ice-friendly / 3 black carbon)
CPPWRF_HD inline rb gt_aod_table(int r, int t, int s) {  // 1-based as WRF
  constexpr double v[8][4][3] = {
      {{5.73936E-15, 2.63577E-12, 7.83852E-16}, {5.73936E-15, 2.63577E-12, 7.83803E-16}, {5.73936E-15, 2.63577E-12, 7.83770E-16}, {5.73936E-15, 2.63577E-12, 7.83692E-16}},
      {{6.93515E-15, 2.72095E-12, 9.96291E-16}, {6.93168E-15, 2.72092E-12, 9.94950E-16}, {6.92570E-15, 2.72091E-12, 9.93238E-16}, {6.91833E-15, 2.72087E-12, 9.91346E-16}},
      {{7.24707E-15, 2.77219E-12, 1.11936E-15}, {7.23809E-15, 2.77222E-12, 1.11687E-15}, {7.23108E-15, 2.77201E-12, 1.11447E-15}, {7.21800E-15, 2.77111E-12, 1.11061E-15}},
      {{8.95130E-15, 2.87263E-12, 1.36116E-15}, {9.01582E-15, 2.87252E-12, 1.35479E-15}, {9.13216E-15, 2.87241E-12, 1.34787E-15}, {9.16219E-15, 2.87211E-12, 1.33910E-15}},
      {{1.06695E-14, 2.96752E-12, 1.58848E-15}, {1.06370E-14, 2.96726E-12, 1.57854E-15}, {1.05999E-14, 2.96702E-12, 1.56648E-15}, {1.05443E-14, 2.96603E-12, 1.55057E-15}},
      {{1.37908E-14, 3.15081E-12, 2.02033E-15}, {1.37172E-14, 3.15020E-12, 1.99948E-15}, {1.36362E-14, 3.14927E-12, 1.97488E-15}, {1.35287E-14, 3.14817E-12, 1.94523E-15}},
      {{2.26019E-14, 3.66798E-12, 3.14156E-15}, {2.24435E-14, 3.66540E-12, 3.08114E-15}, {2.23254E-14, 3.66173E-12, 3.01021E-15}, {2.20496E-14, 3.65796E-12, 2.92456E-15}},
      {{4.41983E-13, 7.50091E-11, 1.95503E-14}, {3.93335E-13, 6.79097E-11, 1.74308E-14}, {3.45569E-13, 6.07845E-11, 1.53194E-14}, {2.96971E-13, 5.36085E-11, 1.32479E-14}},
  };
  return rb(v[r - 1][t - 1][s - 1]);
}

// aer_opt = 3: module_radiation_driver.F gt_aod (wif_input_opt = 1) for one column: the layer AODs at 550 nm of the
// water- and ice-friendly aerosols of the aerosol-aware Thompson (QNWFA, QNIFA) into taod[k] (TAOD5503D); returns
// their sum over the column (TAOD5502D)
CPPWRF_HD inline rb gt_aod_column(int nz, CSD p, CSD t, CSD qv, CSD dz, CSD nwfa, CSD nifa, SD taod) {
  constexpr int rind = 8;
  const rb rh_arr[rind] = {rb(10.), rb(60.), rb(70.), rb(80.), rb(85.), rb(90.), rb(95.), rb(99.8)};
  auto nint = [](rb x) { return int(::round(x)); };  // NINT: half away from zero
  rb sum = rb(0.0);
  for (int k = 0; k < nz; ++k) {
    const rb rhoa = p[k] / (rb(287.) * t[k]);
    const int t_idx = c_max(1, c_min(nint(rb(10.999) - rb(0.0333) * t[k]), 4));
    const rb qvsat = aer_rslf(p[k], t[k]);
    const rb rh = c_min(rb(99.1), c_max(rb(10.1), qv[k] / qvsat * rb(100.)));
    int i1, i2;
    if (rh < rb(60)) {
      i1 = 1;
      i2 = 2;
    } else {
      int idx;
      if (rh >= rb(60) && rh < rb(80)) idx = nint(rb(0.1) * rh + rb(-4));
      else idx = c_min(rind, nint(rb(0.2) * rh + rb(-12.)));
      const rb rh_d = rh - rh_arr[idx - 1];
      if (rh_d < rb(0)) {
        i1 = idx - 1;
        i2 = idx;
      } else {
        i1 = idx;
        i2 = idx + 1;
        if (i2 > rind) {
          i2 = rind;
          i1 = rind - 1;
        }
      }
    }
    const rb a1 = rh_arr[i1 - 1], a2 = rh_arr[i2 - 1];
    const rb rh_f = c_max(rb(0.), c_min(rb(1.0), (rh / (rb(100) - rh) - a1 / (rb(100) - a1)) /
                                                     (a2 / (rb(100) - a2) - a1 / (rb(100) - a1))));
    const rb b1 = gt_aod_table(i1, t_idx, 1) + (gt_aod_table(i2, t_idx, 1) - gt_aod_table(i1, t_idx, 1)) * rh_f;
    const rb b3 = gt_aod_table(i1, t_idx, 2) + (gt_aod_table(i2, t_idx, 2) - gt_aod_table(i1, t_idx, 2)) * rh_f;
    const rb wfa = b1 * c_max(rb(1.), c_min(rb(99999.E6), nwfa[k])) * dz[k] * rhoa;
    const rb ifa = b3 * c_max(rb(0.01), c_min(rb(9999.E6), nifa[k])) * dz[k] * rhoa;
    taod[k] = c_max(rb(1.E-3), wfa + ifa);
    sum = sum + taod[k];
  }
  return sum;
}

}  // namespace cppwrf::phys
