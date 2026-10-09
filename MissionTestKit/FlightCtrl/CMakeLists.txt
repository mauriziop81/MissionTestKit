####
# F prime CMakeLists.txt:
#
# SOURCE_FILES: combined list of source and autocoding files
# MOD_DEPS: (optional) module dependencies
#
####
register_fprime_module(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/FlightCtrl.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/FlightCtrl.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/StateEstimator.cpp"
  HEADERS
    "${CMAKE_CURRENT_LIST_DIR}/FlightCtrl.hpp"
    "${CMAKE_CURRENT_LIST_DIR}/StateEstimator.hpp"
)

### UTs ###
register_fprime_ut(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/FlightCtrl.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/FlightCtrlTester.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/FlightCtrlTestMain.cpp"
  UT_AUTO_HELPERS
)
