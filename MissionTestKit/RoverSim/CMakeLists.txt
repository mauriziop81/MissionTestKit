####
# F prime CMakeLists.txt: the simulated Mars rover
####
register_fprime_module(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/RoverSim.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/RoverSim.cpp"
  HEADERS
    "${CMAKE_CURRENT_LIST_DIR}/RoverSim.hpp"
  DEPENDS
    MissionTestKit_Terrain
)

### UTs ###
register_fprime_ut(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/RoverSim.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/RoverSimTester.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/RoverSimTestMain.cpp"
  DEPENDS
    MissionTestKit_Terrain
  UT_AUTO_HELPERS
)
