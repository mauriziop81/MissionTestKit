####
# F prime CMakeLists.txt:
#
# AUTOCODER_INPUTS: port and type definitions shared by MissionTestKit components
#
####
register_fprime_module(
  AUTOCODER_INPUTS
    "${CMAKE_CURRENT_LIST_DIR}/HeliPorts.fpp"
    "${CMAKE_CURRENT_LIST_DIR}/RoverPorts.fpp"
    "${CMAKE_CURRENT_LIST_DIR}/SatPorts.fpp"
)
