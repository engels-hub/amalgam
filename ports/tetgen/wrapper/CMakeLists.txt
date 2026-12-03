# Amalgam wrapper build of TetGen 1.6 (S13 FEM-02, AGPL-3.0). Configured by ports/tetgen.
cmake_minimum_required(VERSION 3.20)
project(amg_tetgen CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_library(amg_tetgen STATIC
  "${TETGEN_SOURCE_DIR}/tetgen.cxx"
  "${TETGEN_SOURCE_DIR}/predicates.cxx"
  amg_tetgen.cpp)
target_include_directories(amg_tetgen PRIVATE "${TETGEN_SOURCE_DIR}")
target_compile_definitions(amg_tetgen PRIVATE TETLIBRARY)
set_target_properties(amg_tetgen PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(MSVC)
  target_compile_options(amg_tetgen PRIVATE /bigobj /EHsc /wd4244 /wd4267 /wd4996)
endif()
install(TARGETS amg_tetgen ARCHIVE DESTINATION lib)
install(FILES amg_tetgen.h DESTINATION include/amg_tetgen)
