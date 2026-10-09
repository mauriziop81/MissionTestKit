####
# 'MissionTestKitProject' Project:
#
# F Prime project that builds the MissionTestKit library (simulated vehicles and their flight
# software) into the 'MtkDeployment' deployment. The framework and the library locations come
# from settings.ini (framework_path, library_locations) through fprime-util.
####
cmake_policy(SET CMP0048 NEW)
cmake_minimum_required(VERSION 3.26)
project(MissionTestKitProject VERSION 1.0.0 LANGUAGES C CXX)

# Load the F Prime build system, then the framework and library code after the warning flags
set(FPRIME_INCLUDE_FRAMEWORK_CODE OFF)
find_package(FPrime REQUIRED PATHS "${FPRIME_FRAMEWORK_PATH}")
register_fprime_project()
fprime_add_validation_flags()
fprime_setup_included_code()

include("${CMAKE_CURRENT_LIST_DIR}/project.cmake")
