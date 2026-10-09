####
# F prime CMakeLists.txt:
#
# SOURCE_FILES: combined list of source and autocoding files
# MOD_DEPS: (optional) module dependencies
#
####
register_fprime_module(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/HeliSim.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/HeliSim.cpp"
  HEADERS
    "${CMAKE_CURRENT_LIST_DIR}/HeliSim.hpp"
  DEPENDS
    MissionTestKit_Terrain
    MissionTestKit_Vision
)

# Hot code of the simulation: always optimized, also in debug builds
set_source_files_properties(
  "${CMAKE_CURRENT_LIST_DIR}/HeliSim.cpp"
  PROPERTIES COMPILE_OPTIONS "-O2"
)

### UTs ###
register_fprime_ut(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/HeliSim.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/HeliSimTester.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/HeliSimTestMain.cpp"
  DEPENDS
    MissionTestKit_Terrain
    MissionTestKit_Vision
  UT_AUTO_HELPERS
)
