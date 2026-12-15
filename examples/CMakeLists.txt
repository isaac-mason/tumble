if(TUMBLE_BUILD_HELLO_WORLD)
    add_executable(hello_world hello_world.cpp)
    target_link_libraries(hello_world PRIVATE tumble::tumble)
    if(TUMBLE_BUILD_TESTS)
        add_test(NAME example_hello_world COMMAND hello_world)
    endif()
endif()

if(NOT TUMBLE_BUILD_EXAMPLES)
    return()
endif()

include(FetchContent)

FetchContent_Declare(sokol
    GIT_REPOSITORY https://github.com/floooh/sokol.git
    GIT_TAG 1847290135f95e57e6d220b0a41208306aafc0dd)
FetchContent_Declare(imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG v1.92.9)
FetchContent_Declare(cgltf
    GIT_REPOSITORY https://github.com/jkuhlmann/cgltf.git
    GIT_TAG v1.15)
FetchContent_MakeAvailable(sokol imgui cgltf)

add_library(tumble_examples_imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp)
target_include_directories(tumble_examples_imgui PUBLIC ${imgui_SOURCE_DIR})

# example_<name>.cpp names, without the prefix: a build of some examples only, as while porting one
set(TUMBLE_EXAMPLES_FILTER "" CACHE STRING "the examples to build, e.g. \"cast_ray;sensor\"; empty builds them all")

file(GLOB TUMBLE_EXAMPLES_SOURCES CONFIGURE_DEPENDS app/*.cpp)
if(TUMBLE_EXAMPLES_FILTER)
    foreach(name ${TUMBLE_EXAMPLES_FILTER})
        list(APPEND TUMBLE_EXAMPLES_SOURCES src/example_${name}.cpp)
    endforeach()
else()
    file(GLOB TUMBLE_EXAMPLE_SOURCES CONFIGURE_DEPENDS src/*.cpp)
    list(APPEND TUMBLE_EXAMPLES_SOURCES ${TUMBLE_EXAMPLE_SOURCES})
endif()
add_executable(tumble_examples ${TUMBLE_EXAMPLES_SOURCES})
target_include_directories(tumble_examples PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${sokol_SOURCE_DIR} ${sokol_SOURCE_DIR}/util ${cgltf_SOURCE_DIR})
target_link_libraries(tumble_examples PRIVATE tumble::tumble tumble_examples_imgui)
if(NOT MSVC)
    # an example lists the hooks it has and leaves the rest off the end
    target_compile_options(tumble_examples PRIVATE -Wall -Wextra -Wno-missing-field-initializers)
endif()

if(EMSCRIPTEN)
    target_compile_definitions(tumble_examples PRIVATE SOKOL_GLES3)
    set_target_properties(tumble_examples PROPERTIES SUFFIX ".html")
    target_link_options(tumble_examples PRIVATE
        -sUSE_WEBGL2=1
        -sALLOW_MEMORY_GROWTH=1
        -sSTACK_SIZE=1048576
        --shell-file ${CMAKE_CURRENT_SOURCE_DIR}/app/shell.html
        --preload-file ${CMAKE_CURRENT_SOURCE_DIR}/assets@/assets)
    set_property(TARGET tumble_examples APPEND PROPERTY LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/app/shell.html)
else()
    target_compile_definitions(tumble_examples PRIVATE SOKOL_GLCORE TUMBLE_EXAMPLES_ASSETS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets")
    if(APPLE)
        set_source_files_properties(app/sokol.cpp PROPERTIES COMPILE_OPTIONS "-xobjective-c++;-Wno-deprecated-enum-enum-conversion")
        target_compile_definitions(tumble_examples PRIVATE GL_SILENCE_DEPRECATION)
        target_link_libraries(tumble_examples PRIVATE "-framework Cocoa" "-framework QuartzCore" "-framework OpenGL")
    elseif(UNIX)
        find_package(Threads REQUIRED)
        target_link_libraries(tumble_examples PRIVATE X11 Xi Xcursor GL dl m Threads::Threads)
    endif()
endif()

# every example drawn offscreen to examples/screenshots, with no window: examples/screenshots.sh
if(APPLE AND NOT EMSCRIPTEN)
    set(TUMBLE_EXAMPLES_SHARED_SOURCES ${TUMBLE_EXAMPLES_SOURCES})
    list(REMOVE_ITEM TUMBLE_EXAMPLES_SHARED_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/app/main.cpp ${CMAKE_CURRENT_SOURCE_DIR}/app/sokol.cpp)
    add_executable(tumble_examples_screenshots ${TUMBLE_EXAMPLES_SHARED_SOURCES} screenshots/main.cpp screenshots/sokol.cpp)
    target_include_directories(tumble_examples_screenshots PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${sokol_SOURCE_DIR} ${sokol_SOURCE_DIR}/util ${cgltf_SOURCE_DIR})
    target_link_libraries(tumble_examples_screenshots PRIVATE tumble::tumble tumble_examples_imgui
        "-framework OpenGL" "-framework CoreGraphics" "-framework ImageIO" "-framework CoreFoundation")
    target_compile_definitions(tumble_examples_screenshots PRIVATE SOKOL_GLCORE GL_SILENCE_DEPRECATION
        TUMBLE_EXAMPLES_ASSETS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets")
    target_compile_options(tumble_examples_screenshots PRIVATE -Wall -Wextra -Wno-missing-field-initializers)
    set_source_files_properties(screenshots/sokol.cpp TARGET_DIRECTORY tumble_examples_screenshots PROPERTIES COMPILE_OPTIONS "-w")
endif()
