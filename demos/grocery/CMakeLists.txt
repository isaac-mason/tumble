add_executable(grocery main.cpp simulation.cpp)
target_link_libraries(grocery PRIVATE tumble::thread_pool)
target_compile_options(grocery PRIVATE -Wall -Wextra -fno-exceptions -fno-rtti)

if(EMSCRIPTEN)
    foreach(target tumble tumble_thread_pool grocery)
        target_compile_options(${target} PRIVATE -O3 -flto -pthread -msimd128 -fno-exceptions -fno-rtti)
    endforeach()
    target_link_options(grocery PRIVATE
        -O3 -flto -pthread -msimd128 --closure 1
        -sPTHREAD_POOL_SIZE=4 -sALLOW_BLOCKING_ON_MAIN_THREAD=0
        -sINITIAL_MEMORY=134217728 -sSTACK_SIZE=1048576 -sDEFAULT_PTHREAD_STACK_SIZE=2097152
        -sENVIRONMENT=web,worker -sFILESYSTEM=0)
    configure_file(index.html index.html COPYONLY)
    configure_file(coi-serviceworker.js coi-serviceworker.js COPYONLY)
endif()
