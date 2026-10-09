####
# F prime CMakeLists.txt: the simulated CubeSat in orbit around Mars
####
register_fprime_module(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/OrbitSim.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/OrbitSim.cpp"
  HEADERS
    "${CMAKE_CURRENT_LIST_DIR}/OrbitSim.hpp"
)

### UTs ###
register_fprime_ut(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/OrbitSim.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/OrbitSimTester.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/OrbitSimTestMain.cpp"
  UT_AUTO_HELPERS
)
