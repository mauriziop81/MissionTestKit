####
# F prime CMakeLists.txt: the attitude software of the CubeSat
####
register_fprime_module(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/AdcsCtrl.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/AdcsCtrl.cpp"
  HEADERS
    "${CMAKE_CURRENT_LIST_DIR}/AdcsCtrl.hpp"
)

### UTs: closed loop with the simulator of the CubeSat (the tester degrades its measurements at will)
register_fprime_ut(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/AdcsCtrl.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/AdcsCtrlTester.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/AdcsCtrlTestMain.cpp"
  DEPENDS
    MissionTestKit_OrbitSim
  UT_AUTO_HELPERS
)
