add_demo(grocery Grocery 134217728 main.cpp effects.cpp interior.cpp departments.cpp store.cpp vehicle.cpp simulation.cpp)

FetchContent_Declare(cgltf
    GIT_REPOSITORY https://github.com/jkuhlmann/cgltf.git
    GIT_TAG v1.15)
FetchContent_MakeAvailable(cgltf)
find_program(HOST_CXX NAMES c++ clang++ g++ REQUIRED NO_CMAKE_FIND_ROOT_PATH)
file(GLOB_RECURSE models CONFIGURE_DEPENDS assets/*.glb)
add_custom_command(OUTPUT models.h
    COMMAND "${HOST_CXX}" -std=c++17 "-I${cgltf_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/pack.cpp" -o "${CMAKE_CURRENT_BINARY_DIR}/pack"
    COMMAND "${CMAKE_CURRENT_BINARY_DIR}/pack" "${CMAKE_CURRENT_BINARY_DIR}/models.h"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/assets"
    DEPENDS pack.cpp ${models} "${cgltf_SOURCE_DIR}/cgltf.h" VERBATIM)
target_sources(grocery PRIVATE models.h)
