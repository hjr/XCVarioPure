# Host tests of the display: the compositor, and images of all shapes and glyphs.
# Run through tools/display_test/run.sh (Docker, espressif/idf image).
cmake_minimum_required(VERSION 3.16)
project(display_test C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(STUB ${CMAKE_CURRENT_SOURCE_DIR}/stub)

add_executable(compositor_test compositor_test.cpp
    ${REPO}/main/screen/Compositor.cpp ${REPO}/main/screen/element/ScreenElement.cpp)
target_include_directories(compositor_test PRIVATE ${REPO}/main ${REPO}/components/util ${STUB})
target_compile_options(compositor_test PRIVATE -Wall -Wextra -Wno-unused-parameter -include ${STUB}/host_compat.h)

set(EGLIB ${REPO}/components/eglib)
add_executable(render_test render_test.cpp painter.cpp ${EGLIB}/eglib.c ${EGLIB}/eglib/drawing.c ${EGLIB}/eglib/display.c
    ${EGLIB}/eglib/drawing/fonts/freefont/freesansbold_aa2.c ${EGLIB}/eglib/drawing/fonts/liberation/sans_bold_aa2.c
    ${REPO}/components/util/math/Trigonometry.cpp ${REPO}/components/util/math/Floats.cpp)
target_include_directories(render_test PRIVATE ${STUB} ${EGLIB} ${EGLIB}/eglib ${EGLIB}/eglib/drawing/fonts ${REPO}/components/util)
target_compile_options(render_test PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-include ${STUB}/host_compat.h>)
target_link_libraries(render_test PRIVATE m)

# after a wanted change of the images: compare_images.py <build>/rendered tools/display_test/images --update
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/rendered)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

enable_testing()
add_test(NAME display_compositor COMMAND compositor_test)
add_test(NAME display_render COMMAND render_test ${CMAKE_CURRENT_BINARY_DIR}/rendered)
add_test(NAME display_images COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/compare_images.py
    ${CMAKE_CURRENT_BINARY_DIR}/rendered ${CMAKE_CURRENT_SOURCE_DIR}/images)
set_tests_properties(display_render PROPERTIES FIXTURES_SETUP rendered)
set_tests_properties(display_images PROPERTIES FIXTURES_REQUIRED rendered)
