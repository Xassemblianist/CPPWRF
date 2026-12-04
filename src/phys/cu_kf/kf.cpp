// SPDX-License-Identifier: GPL-3.0-or-later
#include "kf.hpp"
#include "core/limits.hpp"

namespace cppwrf::phys::cu_kf {

template <typename T>
void run_kf(KFKernel<T> kernel, const Range2D& range) {
    check_limit("Kain-Fritsch", "nz", kernel.nz, kMaxLevels);
    // CPPWRF_KF_COLUMN_BLOCK: KF's own column block (e.g. 8x1: a warp's path is the union of 8 columns' paths)
    static const ColumnBlock kb = column_block_env("CPPWRF_KF_COLUMN_BLOCK");
#if defined(CPPWRF_SPLIT_PATHS)  // the column arrays in the work buffer (kf.hpp)
    if (kernel.nz <= 48) {
        column_for_work(range, KFRunner<T, 48>{kernel}, kb);
    } else {
        column_for_work(range, KFRunner<T, kMaxLevels>{kernel}, kb);
    }
#else
    if (kernel.nz <= 48) {
        column_for(range, KFRunner<T, 48>{kernel}, kb);
    } else {
        column_for(range, KFRunner<T, kMaxLevels>{kernel}, kb);
    }
#endif
    fatal_check();
}

template <typename T>
void kf_reserve([[maybe_unused]] const Range2D& range, [[maybe_unused]] int nz) {
#if defined(CPPWRF_SPLIT_PATHS)
    column_work_reserve(range, nz <= 48 ? kColumnBytes<T, 48> : kColumnBytes<T, kMaxLevels>);
#endif
}

template void run_kf<double>(KFKernel<double>, const Range2D&);
template void run_kf<float>(KFKernel<float>, const Range2D&);
template void kf_reserve<double>(const Range2D&, int);
template void kf_reserve<float>(const Range2D&, int);

} // namespace cppwrf::phys::cu_kf
