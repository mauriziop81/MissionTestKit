####
# MissionTestKit (F Prime library): simulated Mars vehicles (helicopter, rover, CubeSat) used to demonstrate
# software-in-the-loop verification with F Prime.
#
#  - Ports:      shared port/types between flight software and simulator
#  - Terrain:    procedural terrain from a seed (Python twin in tools/terrain.py)
#  - Vision:     navigation camera (terrain rendering + visual odometry)
#  - HeliSim:    simulated world (physics, rotors, atmosphere, sensors, flight recorder)
#  - FlightCtrl: flight software (state estimator, controllers, modes, safety checks)
#  - Batch:      Monte Carlo campaign runner (flight software + simulator without the GDS)
####
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/Ports/")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/Terrain/")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/Vision/")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/HeliSim/")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/RoverSim/")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/OrbitSim/")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/FlightCtrl/")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/DriveCtrl/")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/AdcsCtrl/")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/Batch/")
