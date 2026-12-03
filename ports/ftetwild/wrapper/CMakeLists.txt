# Amalgam wrapper build of fTetWild (S13 FEM-02). Configured by ports/ftetwild/portfile.cmake.
# fTetWild's own FetchContent dependencies are either taken from vcpkg (Eigen, fmt, spdlog,
# oneTBB, MPIR) or pre-downloaded by the portfile (geogram, libigl, libigl-predicates, json):
# FETCHCONTENT_FULLY_DISCONNECTED is on, so the build never touches the network.
cmake_minimum_required(VERSION 3.20)
project(amg_tetwild C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 CONFIG REQUIRED)
find_package(fmt CONFIG REQUIRED)
find_package(spdlog CONFIG REQUIRED)
# The same oneTBB as Manifold (ADR-003): one TBB in the process.
find_package(TBB CONFIG REQUIRED)

# GMP API from MPIR (LGPL-3.0, linked as a DLL; ports/mpir).
find_path(GMP_INCLUDE_DIRS NAMES gmp.h REQUIRED)
find_library(GMP_LIBRARIES NAMES mpir gmp REQUIRED)

# libigl 2.6 sources use assert() without <cassert>; Eigen 5 no longer includes it for them.
if(MSVC)
  add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:/FIcassert>")
else()
  add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:SHELL:-include cassert>")
endif()

set(FLOAT_TETWILD_ENABLE_TBB ON CACHE BOOL "" FORCE)
add_subdirectory("${FTW_SOURCE_DIR}" ftetwild)

add_library(amg_tetwild_c STATIC amg_tetwild.cpp)
target_link_libraries(amg_tetwild_c PRIVATE FloatTetwild TBB::tbb)
target_compile_definitions(amg_tetwild_c PRIVATE "AMG_FTW_COMMIT=\"${FTW_COMMIT}\"")
if(MSVC)
  target_compile_options(amg_tetwild_c PRIVATE /bigobj /EHsc)
  target_compile_options(FloatTetwild PRIVATE /bigobj)
endif()

# One static library for amg-tetwild-sys: the wrapper, fTetWild, geogram and the predicates.
# fmt, spdlog, tbb12 and mpir stay separate vcpkg libraries (shared with other users).
set(_parts
  $<TARGET_FILE:amg_tetwild_c>
  $<TARGET_FILE:FloatTetwild>
  $<TARGET_FILE:geogram>
  $<TARGET_FILE:predicates>)
set(_merged "${CMAKE_CURRENT_BINARY_DIR}/amg_tetwild${CMAKE_STATIC_LIBRARY_SUFFIX}")
if(MSVC)
  add_custom_command(OUTPUT "${_merged}"
    COMMAND "${CMAKE_AR}" /NOLOGO "/OUT:${_merged}" ${_parts}
    DEPENDS amg_tetwild_c FloatTetwild geogram predicates
    COMMENT "Merging amg_tetwild static library")
else()
  set(_mri "${CMAKE_CURRENT_BINARY_DIR}/merge.mri")
  file(GENERATE OUTPUT "${_mri}" CONTENT
"create ${_merged}
addlib $<TARGET_FILE:amg_tetwild_c>
addlib $<TARGET_FILE:FloatTetwild>
addlib $<TARGET_FILE:geogram>
addlib $<TARGET_FILE:predicates>
save
end
")
  add_custom_command(OUTPUT "${_merged}"
    COMMAND "${CMAKE_AR}" -M < "${_mri}"
    DEPENDS amg_tetwild_c FloatTetwild geogram predicates
    COMMENT "Merging amg_tetwild static library")
endif()
add_custom_target(amg_tetwild_merged ALL DEPENDS "${_merged}")

install(FILES "${_merged}" DESTINATION lib)
install(FILES amg_tetwild.h DESTINATION include/amg_tetwild)
