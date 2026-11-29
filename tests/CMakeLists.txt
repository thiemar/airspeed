target_compile_options(airspeed_core PRIVATE ${MUCORE_HOST_SANITIZERS})
target_compile_options(airspeed_dronecan PRIVATE ${MUCORE_HOST_SANITIZERS})

function(airspeed_test name)
    mucore_add_host_test(${name} ${ARGN})
    target_include_directories(${name} PRIVATE "${AIRSPEED_ROOT}/src" "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(${name} PRIVATE airspeed_core)
endfunction()

airspeed_test(test_airspeed_math test_airspeed_math.cpp)
airspeed_test(test_ms4525do test_ms4525do.cpp)
airspeed_test(test_config test_config.cpp)
airspeed_test(test_node test_node.cpp)
airspeed_test(test_scheduler test_scheduler.cpp)
