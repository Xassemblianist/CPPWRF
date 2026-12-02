// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Working precision. CPPWRF_DOUBLE is set by CMake option CPPWRF_DOUBLE.
namespace cppwrf {
#ifdef CPPWRF_DOUBLE
using real = double;
inline constexpr const char* precision_name = "float64";
#else
using real = float;
inline constexpr const char* precision_name = "float32";
#endif
}  // namespace cppwrf

// Every float and double operation on the host is rounded to its own type (SSE2 x86-64, aarch64): no x87 excess
// precision (-mfpmath=387, -m32), under which kept values and spilled ones round differently (CMakeLists.txt also
// rejects those flags).
#if defined(__FLT_EVAL_METHOD__) && !defined(__CUDA_ARCH__) && !defined(__HIP_DEVICE_COMPILE__)
static_assert(__FLT_EVAL_METHOD__ == 0, "CPPWRF needs float and double arithmetic without excess precision");
#endif

// CPPWRF_LOCAL_ROUNDING: every floating-point operation of a kernel is rounded on its own, whatever the code around
// it: the CPU builds (-ffp-contract=off), CUDA FP64 and FP32 identity (--fmad=false), HIP (-ffp-contract=off). A
// kernel may then keep a value it computed instead of computing it again. Not in the fast CUDA FP32 build, where
// ptxas contracts a*b + c into an fma depending on the code around it: there kernels keep the form they had.
#if !(defined(CPPWRF_USE_CUDA) && !defined(CPPWRF_DOUBLE) && !defined(CPPWRF_FP32_IDENTITY))
#define CPPWRF_LOCAL_ROUNDING 1
#endif

// CPPWRF_SPLIT_PATHS: the builds that take the split / batched forms of WSM6 (column stages), the batched launches
// (kFuseMulAdd, LaunchBatch) and the KF / MYJ / QNSE / EDKF column work buffer: the FP64 builds (CPU, CUDA, HIP, as
// before) and the CUDA FP32 identity build (--fmad=false, IEEE division and sqrt: every value the same, checked
// byte for byte against the single-kernel forms). The CPU FP32 build and the HIP FP32 builds (identity and fast;
// untested on AMD hardware) and the fast CUDA FP32 build keep the forms they had.
#if defined(CPPWRF_DOUBLE) || (defined(CPPWRF_USE_CUDA) && defined(CPPWRF_FP32_IDENTITY))
#define CPPWRF_SPLIT_PATHS 1
#endif

// CPPWRF_ENSEMBLE_BATCHED: ensemble.mode = batched (cases/ensemble.cpp, core/ensemble_batch.hpp): the CUDA builds whose
// operations are each rounded on their own (FP64, FP32 identity: --fmad=false), where a functor run from a batched
// kernel computes what it computes in its own launch. The fast CUDA FP32 build, HIP and the CPU builds refuse the mode.
#if defined(CPPWRF_USE_CUDA) && defined(CPPWRF_SPLIT_PATHS) && !defined(CPPWRF_NO_ENSEMBLE_BATCHED)
#define CPPWRF_ENSEMBLE_BATCHED 1
#endif
