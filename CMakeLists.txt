cmake_minimum_required(VERSION 3.20)
project(Prowl VERSION 0.1.0 LANGUAGES CXX)

add_library(prowl INTERFACE)
add_library(prowl::prowl ALIAS prowl)

target_include_directories(prowl INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(prowl INTERFACE cxx_std_20)

option(PROWL_BUILD_TESTS "Build Prowl-CPP unit and simulation tests" ON)
if(PROWL_BUILD_TESTS)
    enable_testing()
    add_executable(prowl_tests tests/prowl_tests.cpp)
    target_link_libraries(prowl_tests PRIVATE prowl::prowl)
    if(MSVC)
        target_compile_options(prowl_tests PRIVATE /W4 /utf-8)
    else()
        target_compile_options(prowl_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME prowl_tests COMMAND prowl_tests)
endif()
