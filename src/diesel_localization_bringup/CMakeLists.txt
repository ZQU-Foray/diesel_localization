cmake_minimum_required(VERSION 3.16)
project(diesel_localization_bringup VERSION 0.1.0)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(
        NAME test_localization_launch
        COMMAND "${Python3_EXECUTABLE}" -B
                "${CMAKE_CURRENT_SOURCE_DIR}/test/test_localization_launch.py"
    )
endif()

ament_package()
