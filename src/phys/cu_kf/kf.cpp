// SPDX-License-Identifier: GPL-3.0-or-later
#include "kf.hpp"
#include "core/limits.hpp"

#include <atomic>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace cppwrf::phys::cu_kf {

namespace {
// CPPWRF_KF_SWEEP: 0 (the plain form), 1, 3 or 7 (kKfSweep* bits, kf.hpp); default 7 where the sweep forms are built
std::atomic<int>& kf_sweep_flag() {
    static std::atomic<int> f{[] {
#if defined(CPPWRF_KF_SWEEP_FORMS)
        const char* e = std::getenv("CPPWRF_KF_SWEEP");
        if (!e || !*e) return kKfSweepAll;
        const std::string v(e);
        if (v == "0" || v == "1" || v == "3" || v == "7") return std::atoi(e);
        throw std::invalid_argument("CPPWRF_KF_SWEEP=" + v + ": expected 0, 1, 3 or 7");
#else
        return 0;
#endif
    }()};
    return f;
}
}  // namespace

int kf_sweep() { return kf_sweep_flag().load(std::memory_order_relaxed); }
void set_kf_sweep([[maybe_unused]] int opt) {
#if defined(CPPWRF_KF_SWEEP_FORMS)
    if (opt != 0 && opt != 1 && opt != 3 && opt != 7) throw std::invalid_argument("set_kf_sweep: 0, 1, 3 or 7");
    kf_sweep_flag().store(opt, std::memory_order_relaxed);
#endif
}

template <typename T>
void run_kf(KFKernel<T> kernel, const Range2D& range) {
    check_limit("Kain-Fritsch", "nz", kernel.nz, kMaxLevels);
    // CPPWRF_KF_COLUMN_BLOCK: KF's own column block (e.g. 8x1: a warp's path is the union of 8 columns' paths)
    static const ColumnBlock kb = column_block_env("CPPWRF_KF_COLUMN_BLOCK");
    auto go = [&](auto opt) {
        constexpr int O = decltype(opt)::value;
#if defined(CPPWRF_SPLIT_PATHS)  // the column arrays in the work buffer (kf.hpp)
        if (kernel.nz <= 48) {
            column_for_work(range, KFRunner<T, 48, O>{kernel}, kb);
        } else {
            column_for_work(range, KFRunner<T, kMaxLevels, O>{kernel}, kb);
        }
#else
        if (kernel.nz <= 48) {
            column_for(range, KFRunner<T, 48, O>{kernel}, kb);
        } else {
            column_for(range, KFRunner<T, kMaxLevels, O>{kernel}, kb);
        }
#endif
        fatal_check();  // in the lambda that launches (tools/lint_fatal_check.py): once, after the launch, as before
    };
#if defined(CPPWRF_KF_SWEEP_FORMS)
    switch (kf_sweep()) {
        case 0: go(std::integral_constant<int, 0>{}); break;
        case 1: go(std::integral_constant<int, 1>{}); break;
        case 3: go(std::integral_constant<int, 3>{}); break;
        default: go(std::integral_constant<int, kKfSweepAll>{}); break;
    }
#else
    go(std::integral_constant<int, 0>{});
#endif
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
