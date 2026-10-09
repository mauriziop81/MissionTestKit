####
# Project configuration overrides required by the MissionTestKit components in MtkDeployment
####
register_fprime_config(
        MissionTestKitProject_config
    CONFIGURATION_OVERRIDES
        "${CMAKE_CURRENT_LIST_DIR}/CommandDispatcherImplCfg.hpp"
        "${CMAKE_CURRENT_LIST_DIR}/AcConstants.fpp"
    INTERFACE
)
