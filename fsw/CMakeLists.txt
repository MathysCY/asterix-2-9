cmake_minimum_required(VERSION 3.20)
project(asterix_2_9_fsw VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(asterix_fsw_lib STATIC
    src/ccsds.cpp
    src/hal_sim.cpp
    src/fsm.cpp
    src/adcs.cpp
    src/fdir.cpp
    src/obc.cpp
)

target_include_directories(asterix_fsw_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if (MSVC)
    target_compile_options(asterix_fsw_lib PRIVATE /W4)
else()
    target_compile_options(asterix_fsw_lib PRIVATE -Wall -Wextra -Wpedantic)
endif()

if (WIN32)
    target_link_libraries(asterix_fsw_lib PUBLIC ws2_32)
endif()

if (MINGW)
    target_link_options(asterix_fsw_lib PUBLIC -static -static-libgcc -static-libstdc++)
endif()

add_executable(asterix_fsw src/main.cpp)
target_link_libraries(asterix_fsw PRIVATE asterix_fsw_lib)

enable_testing()
add_executable(asterix_fsw_tests tests/test_fsw.cpp)
target_link_libraries(asterix_fsw_tests PRIVATE asterix_fsw_lib)
if (MSVC)
    target_compile_options(asterix_fsw_tests PRIVATE /W4)
else()
    target_compile_options(asterix_fsw_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_test(NAME asterix_fsw_unit_tests COMMAND asterix_fsw_tests)
