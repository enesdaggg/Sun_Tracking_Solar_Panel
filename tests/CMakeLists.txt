# Host build of the tracking logic. Separate from the firmware project because
# it uses the PC's compiler.
cmake_minimum_required(VERSION 3.22)
project(SunTrackerTests C)

enable_testing()

add_executable(test_sun_tracker
    test_sun_tracker.c
    ../Core/Src/sun_tracker.c
)
target_include_directories(test_sun_tracker PRIVATE ../Core/Inc)
target_compile_features(test_sun_tracker PRIVATE c_std_11)
if(NOT MSVC)
    target_compile_options(test_sun_tracker PRIVATE -Wall -Wextra -Werror)
endif()

add_test(NAME sun_tracker COMMAND test_sun_tracker)
