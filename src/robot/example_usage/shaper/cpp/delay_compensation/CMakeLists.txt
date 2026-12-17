cmake_minimum_required(VERSION 3.24)

# Installed-package consumer: needs only the public ReforgeShaper::interface
# target from the installed C++ SDK (no source or build tree of Reforge).
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(ReforgeShaperDelayCompensationExample VERSION 0.1.0 LANGUAGES CXX)
    find_package(ReforgeShaper CONFIG REQUIRED)
endif()

if(NOT TARGET ReforgeShaper::interface)
    message(FATAL_ERROR "ReforgeShaper::interface is required by the delay-compensation example")
endif()

add_executable(delay_compensation_example_usage delay_compensation_example_usage.cpp)
target_compile_features(delay_compensation_example_usage PRIVATE cxx_std_17)
target_link_libraries(delay_compensation_example_usage PRIVATE ReforgeShaper::interface)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(
        delay_compensation_example_usage PRIVATE -Wall -Wextra -Wpedantic -Werror
    )
endif()

add_custom_command(
    TARGET delay_compensation_example_usage POST_BUILD
    COMMAND
        "${CMAKE_COMMAND}" -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/designed_model"
        "$<TARGET_FILE_DIR:delay_compensation_example_usage>/designed_model"
    COMMENT "Copying the example model folder"
)
