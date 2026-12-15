include(FetchContent)
FetchContent_Declare(sokol
    GIT_REPOSITORY https://github.com/floooh/sokol.git
    GIT_TAG 1847290135f95e57e6d220b0a41208306aafc0dd)
FetchContent_MakeAvailable(sokol)
include(${CMAKE_CURRENT_LIST_DIR}/shaders.cmake)

if(EMSCRIPTEN)
    foreach(target tumble tumble_thread_pool)
        target_compile_options(${target} PRIVATE -O3 -flto -pthread -msimd128 -fno-exceptions -fno-rtti)
    endforeach()
endif()

function(add_demo name title memory)
    set(common "${CMAKE_CURRENT_FUNCTION_LIST_DIR}")
    FetchContent_GetProperties(sokol)
    add_custom_command(OUTPUT scene.glsl.h
        COMMAND "${SHDC}" -i "${CMAKE_CURRENT_SOURCE_DIR}/${name}.glsl" -o scene.glsl.h -l metal_macos:wgsl
        DEPENDS ${name}.glsl "${common}/shading.glsl" VERBATIM)
    add_executable(${name} ${ARGN} scene.glsl.h ${common}/sokol.cpp ${common}/app.cpp ${common}/hud.cpp ${common}/thread.cpp)
    target_include_directories(${name} PRIVATE ${common} ${CMAKE_CURRENT_SOURCE_DIR} ${sokol_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR})
    target_link_libraries(${name} PRIVATE tumble::thread_pool)
    target_compile_options(${name} PRIVATE -Wall -Wextra -fno-exceptions -fno-rtti)

    if(EMSCRIPTEN)
        target_compile_definitions(${name} PRIVATE SOKOL_WGPU)
        target_compile_options(${name} PRIVATE --use-port=emdawnwebgpu)
        target_link_options(${name} PRIVATE --use-port=emdawnwebgpu)
        target_compile_options(${name} PRIVATE -O3 -flto -pthread -msimd128 -fno-exceptions -fno-rtti)
        target_link_options(${name} PRIVATE
            -O3 -flto -pthread -msimd128 --closure 1
            -sPTHREAD_POOL_SIZE=4 -sALLOW_BLOCKING_ON_MAIN_THREAD=0
            -sINITIAL_MEMORY=${memory} -sSTACK_SIZE=1048576 -sDEFAULT_PTHREAD_STACK_SIZE=2097152
            -sENVIRONMENT=web,worker -sFILESYSTEM=0)
        set_target_properties(${name} PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/dist")
        target_link_options(${name} PRIVATE --js-transform "python3 '${common}/browser.py'")
        set_property(TARGET ${name} APPEND PROPERTY LINK_DEPENDS "${common}/browser.py")
        configure_file(${common}/index.html dist/index.html @ONLY)
        foreach(file coi-serviceworker.js coi-serviceworker.LICENSE)
            configure_file(${common}/${file} dist/${file} COPYONLY)
        endforeach()
    elseif(APPLE)
        target_compile_definitions(${name} PRIVATE SOKOL_METAL)
        set_source_files_properties(${common}/sokol.cpp PROPERTIES COMPILE_OPTIONS "-xobjective-c++;-Wno-deprecated-enum-enum-conversion")
        target_link_libraries(${name} PRIVATE "-framework Cocoa" "-framework QuartzCore" "-framework Metal" "-framework MetalKit")
    else()
        message(FATAL_ERROR "Demos require macOS or Emscripten")
    endif()
endfunction()
