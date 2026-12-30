# The host tests, a CMake project of their own: python test/run_tests.py builds
# and runs them. The CMakeLists.txt at the top of the repository is the one for
# your application, and has nothing of the tests.
cmake_minimum_required(VERSION 3.16)
project(mbm_tests LANGUAGES C)
enable_testing()

# Unity is vendored in test/unity. It is third party code, so it is built as its
# own target and is deliberately left out of this project's -Werror.
add_library(unity STATIC unity/unity.c)
target_include_directories(unity PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/unity)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set(MBM_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wundef -Wformat -Wformat-security)
endif()

# mbm as the tests build it. The stub main.h stands in for your project's, and the
# osal in fake/ for the real one, which has its own tests. The test file has the UART,
# the slaves and the clock.
function(mbm_suite name)
    add_executable(test_${name} test_mbm.c ../src/mbm.c)
    target_include_directories(test_${name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
        ${CMAKE_CURRENT_SOURCE_DIR}/stub
        ${CMAKE_CURRENT_SOURCE_DIR}/fake)
    target_compile_features(test_${name} PRIVATE c_std_11)
    target_compile_options(test_${name} PRIVATE ${MBM_WARNINGS})
    target_compile_definitions(test_${name} PRIVATE ${ARGN})
    target_link_libraries(test_${name} PRIVATE unity)
    add_test(NAME ${name} COMMAND test_${name})
endfunction()

# mbm_config.h as it ships, on a UART with a FIFO.
mbm_suite(mbm)

# Other times, on a UART without one, as the older families have it. Defining the
# guard of mbm_config.h skips that file.
mbm_suite(mbm_other_times
    MBM_CONFIG_H MBM_TRANSFER=MBM_TRANSFER_INTERRUPT MBM_TIMEOUT_MS=60U MBM_BROADCAST_MS=100U
    STUB_NO_FIFO)

# By DMA, with the times that ship.
mbm_suite(mbm_dma
    MBM_CONFIG_H MBM_TRANSFER=MBM_TRANSFER_DMA MBM_TIMEOUT_MS=500U MBM_BROADCAST_MS=200U)

# Both without an RTOS, where nothing sleeps.
mbm_suite(mbm_bare
    OSAL_RTOS=OSAL_RTOS_NONE)

mbm_suite(mbm_bare_dma
    OSAL_RTOS=OSAL_RTOS_NONE
    MBM_CONFIG_H MBM_TRANSFER=MBM_TRANSFER_DMA MBM_TIMEOUT_MS=500U MBM_BROADCAST_MS=200U)
