####
# Project configuration overrides required by the FlightTestKit components
####
register_fprime_config(
        FlightTestKit_config
    CONFIGURATION_OVERRIDES
        "${CMAKE_CURRENT_LIST_DIR}/CommandDispatcherImplCfg.hpp"
        "${CMAKE_CURRENT_LIST_DIR}/AcConstants.fpp"
    INTERFACE
)
