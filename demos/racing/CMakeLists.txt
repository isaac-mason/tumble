include(FetchContent)
FetchContent_Declare(sokol
    GIT_REPOSITORY https://github.com/floooh/sokol.git
    GIT_TAG 1847290135f95e57e6d220b0a41208306aafc0dd)
FetchContent_MakeAvailable(sokol)
include(shaders.cmake)

add_executable(racing
    main.cpp renderer.cpp sokol.cpp hud.cpp effects.cpp racing.glsl.h
    playback.cpp track.cpp editor.cpp circuit.cpp scenery.cpp car.cpp lap.cpp line.cpp rivals.cpp)
target_include_directories(racing PRIVATE ${sokol_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(racing PRIVATE tumble::thread_pool)
target_compile_options(racing PRIVATE -Wall -Wextra -fno-exceptions -fno-rtti)

if(EMSCRIPTEN)
    target_compile_definitions(racing PRIVATE SOKOL_WGPU)
    target_compile_options(racing PRIVATE --use-port=emdawnwebgpu)
    target_link_options(racing PRIVATE --use-port=emdawnwebgpu)
    foreach(target tumble tumble_thread_pool racing)
        target_compile_options(${target} PRIVATE -O3 -flto -pthread -msimd128 -fno-exceptions -fno-rtti)
    endforeach()
    target_link_options(racing PRIVATE
        -O3 -flto -pthread -msimd128 --closure 1
        -sPTHREAD_POOL_SIZE=4 -sALLOW_BLOCKING_ON_MAIN_THREAD=0
        -sINITIAL_MEMORY=32MB -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=1048576 -sDEFAULT_PTHREAD_STACK_SIZE=2097152
        -sENVIRONMENT=web,worker -sFILESYSTEM=0)
    set_target_properties(racing PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/dist")
    target_link_options(racing PRIVATE --js-transform "python3 '${CMAKE_CURRENT_SOURCE_DIR}/browser.py'")
    set_property(TARGET racing APPEND PROPERTY LINK_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/browser.py" "${CMAKE_CURRENT_SOURCE_DIR}/index.html" "${CMAKE_CURRENT_SOURCE_DIR}/index.cmake")
    add_custom_command(TARGET racing POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -P "${CMAKE_CURRENT_SOURCE_DIR}/index.cmake"
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/dist"
        BYPRODUCTS dist/index.html dist/racing.wasm VERBATIM)
    foreach(file coi-serviceworker.js coi-serviceworker.LICENSE)
        configure_file(${file} dist/${file} COPYONLY)
    endforeach()
elseif(APPLE)
    target_compile_definitions(racing PRIVATE SOKOL_METAL)
    set_source_files_properties(sokol.cpp PROPERTIES COMPILE_OPTIONS "-xobjective-c++;-Wno-deprecated-enum-enum-conversion")
    target_link_libraries(racing PRIVATE "-framework Cocoa" "-framework QuartzCore" "-framework Metal" "-framework MetalKit")
else()
    message(FATAL_ERROR "Racing requires macOS or Emscripten")
endif()
FetchContent_Declare(cgltf
    GIT_REPOSITORY https://github.com/jkuhlmann/cgltf.git
    GIT_TAG v1.15)
FetchContent_MakeAvailable(cgltf)
find_program(HOST_CXX NAMES c++ clang++ g++ REQUIRED NO_CMAKE_FIND_ROOT_PATH)
file(GLOB_RECURSE models CONFIGURE_DEPENDS assets/*.glb)
add_custom_command(OUTPUT models.h
    COMMAND "${HOST_CXX}" -std=c++20 "-I${cgltf_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/pack.cpp" -o "${CMAKE_CURRENT_BINARY_DIR}/pack"
    COMMAND "${CMAKE_CURRENT_BINARY_DIR}/pack" "${CMAKE_CURRENT_BINARY_DIR}/models.h"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/assets"
    DEPENDS pack.cpp ${models} "${cgltf_SOURCE_DIR}/cgltf.h" VERBATIM)
target_sources(racing PRIVATE models.h)
