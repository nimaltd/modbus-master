cmake_minimum_required(VERSION 3.16)

# For a CMake project that does not use libnima. In your CMakeLists.txt:
#
#   add_subdirectory(osal)
#   add_subdirectory(modbus-master)
#   target_link_libraries(${CMAKE_PROJECT_NAME} nimaltd::mbm)
#
# INTERFACE on purpose, the same kind of target libnima writes: mbm.c is
# compiled as part of your own target, so it finds main.h and the HAL with your
# include paths and defines. The host tests are a project of their own, in test/.

add_library(mbm_lib INTERFACE)
add_library(nimaltd::mbm ALIAS mbm_lib)

target_sources(mbm_lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src/mbm.c)
target_include_directories(mbm_lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(mbm_lib INTERFACE c_std_11)

# mbm waits and locks through osal. Add it to the build as well, with
# add_subdirectory(osal), before or after this one.
target_link_libraries(mbm_lib INTERFACE nimaltd::osal)
