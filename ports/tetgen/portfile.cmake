# TetGen 1.6.0 for Amalgam (S13 FEM-02, ADR-008 fallback mesher). AGPL-3.0 (ADR-012): only built
# with the vcpkg manifest feature `tetgen`, linked only with the cargo feature `amg-fem/tetgen`.
# Source: libigl's TetGen mirror at the commit libigl 2.6.0 pins. amg-cancel.patch adds a
# cancellation hook to TetGen's main loops (it throws, like TetGen's own terminatetetgen).
vcpkg_check_linkage(ONLY_STATIC_LIBRARY)

vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO libigl/tetgen
    REF e05aca7df74e3f531bc35733ed87d36d437266c5
    SHA512 204038f526c3409dda6ef2b2550d41c1662b6b7b89ba58372e254370949b280d7186bd42cc396fd1debe73490a7a64205307ee804dcbead79066489d9453757d
    HEAD_REF master
    PATCHES
        amg-cancel.patch
)

set(WRAPPER_PATH "${CURRENT_BUILDTREES_DIR}/wrapper")
file(REMOVE_RECURSE "${WRAPPER_PATH}")
file(COPY "${CMAKE_CURRENT_LIST_DIR}/wrapper/" DESTINATION "${WRAPPER_PATH}")

vcpkg_cmake_configure(
    SOURCE_PATH "${WRAPPER_PATH}"
    OPTIONS "-DTETGEN_SOURCE_DIR=${SOURCE_PATH}"
)
vcpkg_cmake_install()
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/include" "${CURRENT_PACKAGES_DIR}/debug/share")
file(INSTALL "${CMAKE_CURRENT_LIST_DIR}/usage" DESTINATION "${CURRENT_PACKAGES_DIR}/share/${PORT}")
vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")
