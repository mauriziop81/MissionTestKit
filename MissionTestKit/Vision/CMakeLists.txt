####
# F prime CMakeLists.txt:
#
# Navigation camera model: renders the terrain and runs feature-tracking visual odometry
#
####
register_fprime_module(
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/NavCamera.cpp"
  HEADERS
    "${CMAKE_CURRENT_LIST_DIR}/NavCamera.hpp"
  DEPENDS
    MissionTestKit_Terrain
)

# Hot code of the simulation (rendering, terrain, physics): always optimized, also in debug builds
set_source_files_properties(
  "${CMAKE_CURRENT_LIST_DIR}/NavCamera.cpp"
  PROPERTIES COMPILE_OPTIONS "-O2"
)