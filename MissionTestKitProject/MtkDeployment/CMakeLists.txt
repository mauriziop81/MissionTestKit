####
# 'MtkDeployment' Deployment:
#
# The flight software and the simulators of the MissionTestKit library (helicopter, rover, CubeSat)
# deployed with the F Prime core subtopologies. The library modules are added by its library.cmake.
####
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/Top/")

register_fprime_deployment(
    SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/Main.cpp"
    DEPENDS
        MtkDeployment_Top
)
# The following compile options will only apply to the deployment executable.
# The extra warnings trigger in core F Prime so we don't apply them there.
target_compile_options(MtkDeployment PUBLIC -Wall)
target_compile_options(MtkDeployment PUBLIC -Wextra)
target_compile_options(MtkDeployment PUBLIC -Werror)
target_compile_options(MtkDeployment PUBLIC -pedantic)
target_compile_options(MtkDeployment PUBLIC -Wshadow)
target_compile_options(MtkDeployment PUBLIC -Wconversion)
target_compile_options(MtkDeployment PUBLIC -Wsign-conversion)
target_compile_options(MtkDeployment PUBLIC -Wformat-security)
target_compile_options(MtkDeployment PUBLIC -Wnon-virtual-dtor)
target_compile_options(MtkDeployment PUBLIC -Wold-style-cast)
target_compile_options(MtkDeployment PUBLIC -Woverloaded-virtual)
target_compile_options(MtkDeployment PUBLIC -Wno-unused-parameter)
target_compile_options(MtkDeployment PUBLIC -Wundef)