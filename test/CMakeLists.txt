find_package(Boost REQUIRED COMPONENTS unit_test_framework)
# Name and dependencies of the task library
include(odometryTaskLib)

add_executable(skid_speed_test SkidSpeedTest.cpp)
target_compile_definitions(skid_speed_test PRIVATE BOOST_TEST_DYN_LINK)
target_link_libraries(skid_speed_test
    ${ODOMETRY_TASKLIB_NAME}
    ${OrocosRTT_LIBRARIES}
    ${ODOMETRY_TASKLIB_DEPENDENT_LIBRARIES}
    ${Boost_UNIT_TEST_FRAMEWORK_LIBRARY})
add_test(NAME skid_speed COMMAND skid_speed_test)
