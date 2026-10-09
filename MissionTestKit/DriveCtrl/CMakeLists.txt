####
# F prime CMakeLists.txt: the drive software of the Mars rover
####
register_fprime_module(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/DriveCtrl.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/DriveCtrl.cpp"
  HEADERS
    "${CMAKE_CURRENT_LIST_DIR}/DriveCtrl.hpp"
)

### UTs ###
register_fprime_ut(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/DriveCtrl.fpp"
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/DriveCtrlTester.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/test/ut/DriveCtrlTestMain.cpp"
  UT_AUTO_HELPERS
)
