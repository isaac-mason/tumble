include(FetchContent)
FetchContent_Declare(sokol
    GIT_REPOSITORY https://github.com/floooh/sokol.git
    GIT_TAG 1847290135f95e57e6d220b0a41208306aafc0dd)
FetchContent_MakeAvailable(sokol)
include(shaders.cmake)

add_executable(grocery
    main.cpp renderer.cpp sokol.cpp hud.cpp effects.cpp grocery.glsl.h
    camera.cpp playback.cpp shopper.cpp ride.cpp recovery.cpp trolley.cpp outfit.cpp contacts.cpp
    store.cpp fixtures.cpp aisles.cpp front.cpp produce.cpp departments.cpp interior.cpp)
target_include_directories(grocery PRIVATE ${sokol_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(grocery PRIVATE tumble::thread_pool)
target_compile_options(grocery PRIVATE -Wall -Wextra -fno-exceptions -fno-rtti)

if(EMSCRIPTEN)
    target_compile_definitions(grocery PRIVATE SOKOL_WGPU)
    target_compile_options(grocery PRIVATE --use-port=emdawnwebgpu)
    target_link_options(grocery PRIVATE --use-port=emdawnwebgpu)
    foreach(target tumble tumble_thread_pool grocery)
        target_compile_options(${target} PRIVATE -O3 -flto -pthread -msimd128 -fno-exceptions -fno-rtti)
    endforeach()
    target_link_options(grocery PRIVATE
        -O3 -flto -pthread -msimd128 --closure 1
        -sPTHREAD_POOL_SIZE=4 -sALLOW_BLOCKING_ON_MAIN_THREAD=0
        -sINITIAL_MEMORY=134217728 -sSTACK_SIZE=1048576 -sDEFAULT_PTHREAD_STACK_SIZE=2097152
        -sENVIRONMENT=web,worker -sFILESYSTEM=0)
    set_target_properties(grocery PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/dist")
    target_link_options(grocery PRIVATE --js-transform "python3 '${CMAKE_CURRENT_SOURCE_DIR}/browser.py'")
    set_property(TARGET grocery APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/browser.py")
    foreach(file index.html coi-serviceworker.js coi-serviceworker.LICENSE)
        configure_file(${file} dist/${file} COPYONLY)
    endforeach()
elseif(APPLE)
    target_compile_definitions(grocery PRIVATE SOKOL_METAL)
    set_source_files_properties(sokol.cpp PROPERTIES COMPILE_OPTIONS "-xobjective-c++;-Wno-deprecated-enum-enum-conversion")
    target_link_libraries(grocery PRIVATE "-framework Cocoa" "-framework QuartzCore" "-framework Metal" "-framework MetalKit")
else()
    message(FATAL_ERROR "Grocery requires macOS or Emscripten")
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
target_sources(grocery PRIVATE models.h)
