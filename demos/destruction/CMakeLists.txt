include(FetchContent)
FetchContent_Declare(sokol
    GIT_REPOSITORY https://github.com/floooh/sokol.git
    GIT_TAG 1847290135f95e57e6d220b0a41208306aafc0dd)
FetchContent_MakeAvailable(sokol)
include(shaders.cmake)

add_executable(destruction
    main.cpp renderer.cpp sokol.cpp hud.cpp effects.cpp viewmodel.cpp destruction.glsl.h
    playback.cpp city.cpp player.cpp projectiles.cpp explosions.cpp
    support.cpp buildings.cpp streets.cpp)
target_include_directories(destruction PRIVATE ${sokol_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(destruction PRIVATE tumble::thread_pool)
target_compile_options(destruction PRIVATE -Wall -Wextra -fno-exceptions -fno-rtti)

if(EMSCRIPTEN)
    target_compile_definitions(destruction PRIVATE SOKOL_WGPU)
    target_compile_options(destruction PRIVATE --use-port=emdawnwebgpu)
    target_link_options(destruction PRIVATE --use-port=emdawnwebgpu)
    foreach(target tumble tumble_thread_pool destruction)
        target_compile_options(${target} PRIVATE -O3 -flto -pthread -msimd128 -fno-exceptions -fno-rtti)
    endforeach()
    target_link_options(destruction PRIVATE
        -O3 -flto -pthread -msimd128 --closure 1
        -sPTHREAD_POOL_SIZE=4 -sALLOW_BLOCKING_ON_MAIN_THREAD=0
        -sINITIAL_MEMORY=64MB -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=1048576 -sDEFAULT_PTHREAD_STACK_SIZE=2097152
        -sENVIRONMENT=web,worker -sFILESYSTEM=0)
    set_target_properties(destruction PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/dist")
    target_link_options(destruction PRIVATE --js-transform "python3 '${CMAKE_CURRENT_SOURCE_DIR}/browser.py'")
    set_property(TARGET destruction APPEND PROPERTY LINK_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/browser.py" "${CMAKE_CURRENT_SOURCE_DIR}/index.html" "${CMAKE_CURRENT_SOURCE_DIR}/index.cmake")
    add_custom_command(TARGET destruction POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -P "${CMAKE_CURRENT_SOURCE_DIR}/index.cmake"
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/dist"
        BYPRODUCTS dist/index.html dist/destruction.wasm VERBATIM)
    foreach(file coi-serviceworker.js coi-serviceworker.LICENSE)
        configure_file(${file} dist/${file} COPYONLY)
    endforeach()
elseif(APPLE)
    target_compile_definitions(destruction PRIVATE SOKOL_METAL)
    set_source_files_properties(sokol.cpp PROPERTIES COMPILE_OPTIONS "-xobjective-c++;-Wno-deprecated-enum-enum-conversion")
    target_link_libraries(destruction PRIVATE "-framework Cocoa" "-framework QuartzCore" "-framework Metal" "-framework MetalKit")
else()
    message(FATAL_ERROR "Destruction requires macOS or Emscripten")
endif()
