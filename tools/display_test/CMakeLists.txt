# Host tests of the display compositor.
# Run through tools/display_test/run.sh (Docker, espressif/idf image).
cmake_minimum_required(VERSION 3.16)
project(display_test CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(STUB ${CMAKE_CURRENT_SOURCE_DIR}/stub)

add_executable(compositor_test compositor_test.cpp
    ${REPO}/main/screen/Compositor.cpp ${REPO}/main/screen/element/ScreenElement.cpp)
target_include_directories(compositor_test PRIVATE ${REPO}/main ${REPO}/components/util ${STUB})
target_compile_options(compositor_test PRIVATE -Wall -Wextra -Wno-unused-parameter -include ${STUB}/host_compat.h)

enable_testing()
add_test(NAME display_compositor COMMAND compositor_test)
