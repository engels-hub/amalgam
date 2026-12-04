# fTetWild for Amalgam (S13 FEM-02, ADR-008). Builds fTetWild's library (no CLI) plus a small C
# API (wrapper/amg_tetwild.{h,cpp}) and installs both as one static library, amg_tetwild.
#
# - Every source is pinned here (vcpkg_from_github, SHA512) and handed to fTetWild's
#   FetchContent calls through FETCHCONTENT_SOURCE_DIR_*; FETCHCONTENT_FULLY_DISCONNECTED keeps
#   the build offline. Versions are the ones fTetWild pins (geogram 1.9.6, libigl 2.6.0).
# - Eigen, fmt, spdlog and oneTBB come from vcpkg; oneTBB is the `tbb` port Manifold uses, so a
#   process with both has one TBB (ADR-003, FEM-02 Done-when 5).
# - GMP is MPIR (LGPL-3.0), built as a DLL by the `mpir` overlay port (ADR-012).
# - amg-cancel.patch adds cooperative cancellation and progress (src/AmgCancel.{h,cpp}).
# - amg-deterministic.patch and geogram-deterministic.patch make the mesh reproducible (S13
#   FEM-27): fixed shuffle seeds instead of std::random_device, a resettable process-wide
#   generator, sorted TBB results and smoothing sets that do not depend on the thread count.
vcpkg_check_linkage(ONLY_STATIC_LIBRARY)

set(FTW_COMMIT 8118f810478e0e65a7bf2d8cecdc5e203a876e97)
vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO wildmeshing/fTetWild
    REF ${FTW_COMMIT}
    SHA512 92b6a79811d00290e8f07e186d77458c7ae195d5f83453fbffa8927cf1f2c4244127775d2ff4f152283257a695ca93d7da532a066b7fd05dbe885594e9e2f46a
    HEAD_REF master
    PATCHES
        amg-cancel.patch
        amg-deterministic.patch
)

vcpkg_from_github(
    OUT_SOURCE_PATH GEOGRAM_PATH
    REPO BrunoLevy/geogram
    REF v1.9.6
    SHA512 a039f2626e0c98a432fb517552191bbd3ac7f8759b57b8bf650d9f815e5b34ae895da29a3bc18feb538909d930031635d7bb80c08dc06aee5355fbc8a2d1497a
    PATCHES
        geogram-deterministic.patch
)
# geogram's git submodules, at the commits v1.9.6 pins.
vcpkg_from_github(
    OUT_SOURCE_PATH AMGCL_PATH
    REPO ddemidov/amgcl
    REF ab57038d68ee372ed5df280631051b91f17ed2d1
    SHA512 2bcd64fd969598bc451f41b0139f3d3d8c243a05551e8f045c471da3175886aa862194b9528cf76098b93ffeaa6d76bbc9cb5395a8eef69d54f1d19eac64c2f7
)
vcpkg_from_github(
    OUT_SOURCE_PATH LIBMESHB_PATH
    REPO LoicMarechal/libMeshb
    REF 952a157c9d516b28cc6c69cd1550c3e48d4792f9
    SHA512 d894e63ddc6edd2ff848ca5a04aece765e926a2c1520717a4f36fdcf288df7163e6bc8120353bfc69b8a847a9e907adebe45b915f855b655ba69cda7090d172e
)
vcpkg_from_github(
    OUT_SOURCE_PATH RPLY_PATH
    REPO diegonehab/rply
    REF 4296cc91b5c8c26d4e7d7aac0cee2b194ffc5800
    SHA512 b236279d3f0e6e1062703555415236183da31a9e40c49d478954586725f8dc6c0582aef0db7b605cb7967c3bd4a96d2fe8e6601cc56b8a1d53129a25efa7d1f2
)
foreach(sub IN ITEMS amgcl libMeshb rply)
    file(REMOVE_RECURSE "${GEOGRAM_PATH}/src/lib/geogram/third_party/${sub}")
endforeach()
file(COPY "${AMGCL_PATH}/" DESTINATION "${GEOGRAM_PATH}/src/lib/geogram/third_party/amgcl")
file(COPY "${LIBMESHB_PATH}/" DESTINATION "${GEOGRAM_PATH}/src/lib/geogram/third_party/libMeshb")
file(COPY "${RPLY_PATH}/" DESTINATION "${GEOGRAM_PATH}/src/lib/geogram/third_party/rply")

vcpkg_from_github(
    OUT_SOURCE_PATH LIBIGL_PATH
    REPO libigl/libigl
    REF v2.6.0
    SHA512 7c6ae5b94020a01df5d6d0a358592293595d8d8bf04bf42e6acc09bcd6ed012071069373a71ed6f24ce878aa79447dd189b42bc8a3a70819ef05dccc60a2cf68
)
vcpkg_from_github(
    OUT_SOURCE_PATH PREDICATES_PATH
    REPO libigl/libigl-predicates
    REF decb7bc1260e689cbe008109e3cc5d3a5a433aea
    SHA512 190c2496f495806fc0961cec7835b665e4e4322b621cbbe7642a7bdbc86efb7341b8fa800f0b9d238791e4fb347a12191e9f755033ca4754bd9d0e342596e7dd
)
vcpkg_from_github(
    OUT_SOURCE_PATH JSON_PATH
    REPO jdumas/json
    REF 0901d33bf6e7dfe6f70fd9d142c8f5c6695c6c5b
    SHA512 93fe4a660c06dd659a2cf400dbdf4265a4424003f6d047e9ee09c1eb648ae25f646491f9ad9e6da1f2022a25fa386c2161d69a02ce15fd3d873a3ec163eb0983
)

set(WRAPPER_PATH "${CURRENT_BUILDTREES_DIR}/wrapper")
file(REMOVE_RECURSE "${WRAPPER_PATH}")
file(COPY "${CMAKE_CURRENT_LIST_DIR}/wrapper/" DESTINATION "${WRAPPER_PATH}")

vcpkg_cmake_configure(
    SOURCE_PATH "${WRAPPER_PATH}"
    OPTIONS
        "-DFTW_SOURCE_DIR=${SOURCE_PATH}"
        "-DFTW_COMMIT=${FTW_COMMIT}"
        -DFETCHCONTENT_FULLY_DISCONNECTED=ON
        "-DFETCHCONTENT_SOURCE_DIR_GEOGRAM=${GEOGRAM_PATH}"
        "-DFETCHCONTENT_SOURCE_DIR_LIBIGL=${LIBIGL_PATH}"
        "-DFETCHCONTENT_SOURCE_DIR_PREDICATES=${PREDICATES_PATH}"
        "-DFETCHCONTENT_SOURCE_DIR_JSON=${JSON_PATH}"
        "-DGEOGRAM_SOURCE_INCLUDE_DIR=${GEOGRAM_PATH}/src/lib"
        -DFLOAT_TETWILD_ENABLE_TBB=ON
        -DFLOAT_TETWILD_WITH_EXACT_ENVELOPE=OFF
        -DLIBIGL_USE_STATIC_LIBRARY=OFF
        -DGEOGRAM_LIB_ONLY=ON
        -DGEOGRAM_WITH_GRAPHICS=OFF
        -DGEOGRAM_WITH_LUA=OFF
        -DGEOGRAM_WITH_EXPLORAGRAM=OFF
        -DGEOGRAM_WITH_LEGACY_NUMERICS=OFF
        -DGEOGRAM_WITH_TRIANGLE=OFF
        -DGEOGRAM_WITH_HLBFGS=OFF
        -DGEOGRAM_WITH_TETGEN=OFF
        -DGEOGRAM_USE_SYSTEM_GLFW3=ON
    MAYBE_UNUSED_VARIABLES
        GEOGRAM_USE_SYSTEM_GLFW3
)
vcpkg_cmake_install()

file(REMOVE_RECURSE
    "${CURRENT_PACKAGES_DIR}/debug/include"
    "${CURRENT_PACKAGES_DIR}/debug/share"
)
# Only amg_tetwild.lib and its header are part of the package (no CMake config).
file(GLOB _extra_libs "${CURRENT_PACKAGES_DIR}/lib/*" "${CURRENT_PACKAGES_DIR}/debug/lib/*")
foreach(f IN LISTS _extra_libs)
    get_filename_component(n "${f}" NAME)
    if(NOT n MATCHES "^(lib)?amg_tetwild\.(lib|a)$")
        file(REMOVE_RECURSE "${f}")
    endif()
endforeach()
file(GLOB _extra_inc LIST_DIRECTORIES true "${CURRENT_PACKAGES_DIR}/include/*")
foreach(f IN LISTS _extra_inc)
    get_filename_component(n "${f}" NAME)
    if(NOT n STREQUAL "amg_tetwild")
        file(REMOVE_RECURSE "${f}")
    endif()
endforeach()
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/bin" "${CURRENT_PACKAGES_DIR}/debug/bin"
    "${CURRENT_PACKAGES_DIR}/share/geogram" "${CURRENT_PACKAGES_DIR}/share/doc"
    "${CURRENT_PACKAGES_DIR}/lib/cmake" "${CURRENT_PACKAGES_DIR}/debug/lib/cmake"
    "${CURRENT_PACKAGES_DIR}/lib/pkgconfig" "${CURRENT_PACKAGES_DIR}/debug/lib/pkgconfig"
    "${CURRENT_PACKAGES_DIR}/doc")

file(INSTALL "${CMAKE_CURRENT_LIST_DIR}/usage" DESTINATION "${CURRENT_PACKAGES_DIR}/share/${PORT}")
vcpkg_install_copyright(FILE_LIST
    "${SOURCE_PATH}/LICENSE.MPL2"
    "${GEOGRAM_PATH}/LICENSE"
    "${LIBIGL_PATH}/LICENSE.MPL2"
)
