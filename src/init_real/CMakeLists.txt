# SPDX-License-Identifier: GPL-3.0-or-later
# C++ port of WRF's real.exe (met_em -> wrfinput_d01, wrfbdy_d01); host code, both precisions.
add_library(cppwrf_init_real STATIC met_em.cpp real_domain.cpp)
target_include_directories(cppwrf_init_real PUBLIC ${CMAKE_SOURCE_DIR}/src ${NETCDF_INCLUDE_DIR})
target_link_libraries(cppwrf_init_real PUBLIC cppwrf_wrfio cppwrf_io ${NETCDF_LIBRARY} mvec m)
target_compile_features(cppwrf_init_real PUBLIC cxx_std_20)

add_executable(cppwrf_real main_real.cpp)
target_link_libraries(cppwrf_real PRIVATE cppwrf_init_real)
target_compile_definitions(cppwrf_real PRIVATE CPPWRF_DATA_DIR="${CMAKE_SOURCE_DIR}/data")

# C++ port of WRF's ndown.exe (offline one-way nesting: the coarse run's wrfout_d01 and wrfndi_d02 -> wrfinput_d02,
# wrfbdy_d02); host code, both precisions
add_executable(cppwrf_ndown main_ndown.cpp)
target_link_libraries(cppwrf_ndown PRIVATE cppwrf_init_real)
target_compile_definitions(cppwrf_ndown PRIVATE CPPWRF_DATA_DIR="${CMAKE_SOURCE_DIR}/data")
# host code only: the GPU FP32 identity build's definition (core/backend.hpp: device builds only) does not apply
target_compile_options(cppwrf_ndown PRIVATE -UCPPWRF_FP32_IDENTITY)
