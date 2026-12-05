# OpenSubdiv oracle for amg-subd fixtures (S09 FRM-01). Builds one executable from this
# directory's osd_oracle.cpp plus OpenSubdiv's CPU-only sdc/vtr/far sources, so no OpenSubdiv
# install is needed. Never part of the cargo build; see README.md.
#
#   cmake -S crates/amg-subd/tools/osd-fixtures -B <build dir outside the repo> \
#         -DOSD_SRC=<OpenSubdiv v3_6_0 checkout>
#   cmake --build <build dir> --config Release
cmake_minimum_required(VERSION 3.20)
project(osd_oracle CXX)

set(OSD_SRC "" CACHE PATH "OpenSubdiv source checkout (tag v3_6_0)")
if(NOT EXISTS "${OSD_SRC}/opensubdiv/far/topologyRefiner.h")
    message(FATAL_ERROR "Set -DOSD_SRC to an OpenSubdiv v3_6_0 checkout")
endif()

file(GLOB OSD_SOURCES
    "${OSD_SRC}/opensubdiv/sdc/*.cpp"
    "${OSD_SRC}/opensubdiv/vtr/*.cpp"
    "${OSD_SRC}/opensubdiv/far/*.cpp")

add_executable(osd_oracle osd_oracle.cpp ${OSD_SOURCES})
target_include_directories(osd_oracle PRIVATE "${OSD_SRC}")
target_compile_features(osd_oracle PRIVATE cxx_std_14)
if(MSVC)
    target_compile_definitions(osd_oracle PRIVATE NOMINMAX _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)
    target_compile_options(osd_oracle PRIVATE /fp:precise /EHsc)
endif()
