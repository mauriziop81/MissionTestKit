####
# F prime CMakeLists.txt:
#
# Monte Carlo campaign runner: the flight software and the simulator connected
# to a small ground segment, without the GDS and faster than real time
#
####
register_fprime_executable(
    FlightTestKitBatch
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/BatchMain.cpp"
  DEPENDS
    MissionTestKit_HeliSim
    MissionTestKit_FlightCtrl
    Os
)
# Default location of config/worlds.json and config/campaign.json
if (TARGET FlightTestKitBatch)
    target_compile_definitions(FlightTestKitBatch PRIVATE
        FLIGHTTESTKIT_CONFIG_DIR="${CMAKE_CURRENT_LIST_DIR}/../../config")
endif()
