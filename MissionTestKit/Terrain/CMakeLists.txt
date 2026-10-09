####
# F prime CMakeLists.txt:
#
# Deterministic procedural terrain shared by the simulator and its tests
#
####
register_fprime_module(
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/Terrain.cpp"
  HEADERS
    "${CMAKE_CURRENT_LIST_DIR}/Terrain.hpp"
  DEPENDS
    Fw_Types
)

# Hot code of the simulation (rendering, terrain, physics): always optimized, also in debug builds
set_source_files_properties(
  "${CMAKE_CURRENT_LIST_DIR}/Terrain.cpp"
  PROPERTIES COMPILE_OPTIONS "-O2"
)