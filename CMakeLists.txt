cmake_minimum_required(VERSION 3.20)

project(tumble VERSION 0.0.0 LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    set(TUMBLE_IS_TOP_LEVEL ON)
else()
    set(TUMBLE_IS_TOP_LEVEL OFF)
endif()

option(TUMBLE_BUILD_TESTS "Build the tests and register them with ctest" ${TUMBLE_IS_TOP_LEVEL})
option(TUMBLE_BUILD_EXAMPLES "Build the examples" ${TUMBLE_IS_TOP_LEVEL})
option(TUMBLE_BUILD_SAMPLES "Build the samples app, fetching sokol and imgui" OFF)
option(TUMBLE_DEMOS "Build the showcase demos" OFF)
option(TUMBLE_DEBUG "Check the library's asserts" OFF)
option(TUMBLE_INSTALL "Install the library, its headers and its cmake package" ${TUMBLE_IS_TOP_LEVEL})
option(TUMBLE_DETERMINISM_FLAGS "Compile with the flags that keep results identical across hosts, in consumers too" ON)
set(TUMBLE_SIMD AUTO CACHE STRING "The simd backend: AUTO picks the target's own, NONE the scalar one")
set_property(CACHE TUMBLE_SIMD PROPERTY STRINGS AUTO NONE)

file(GLOB_RECURSE TUMBLE_SOURCES CONFIGURE_DEPENDS "${PROJECT_SOURCE_DIR}/tumble/*.cpp")
add_library(tumble ${TUMBLE_SOURCES})
add_library(tumble::tumble ALIAS tumble)

include(GNUInstallDirs)

if(NOT EMSCRIPTEN OR TUMBLE_DEMOS)
    find_package(Threads REQUIRED)
    add_library(tumble_thread_pool tumble_thread_pool/thread_pool.cpp)
    add_library(tumble::thread_pool ALIAS tumble_thread_pool)
    target_include_directories(tumble_thread_pool PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
    target_link_libraries(tumble_thread_pool PUBLIC tumble Threads::Threads)
    target_compile_features(tumble_thread_pool PUBLIC cxx_std_20)
    set_target_properties(tumble_thread_pool PROPERTIES EXPORT_NAME thread_pool)
endif()

target_include_directories(tumble PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_compile_features(tumble PUBLIC cxx_std_20)

if(TUMBLE_DEBUG)
    target_compile_definitions(tumble PUBLIC TUMBLE_DEBUG)
endif()
if(TUMBLE_SIMD STREQUAL "NONE")
    target_compile_definitions(tumble PUBLIC TUMBLE_SIMD_NONE)
endif()

if(MSVC)
    target_compile_options(tumble PRIVATE /W4)
    if(TARGET tumble_thread_pool)
        target_compile_options(tumble_thread_pool PRIVATE /W4)
    endif()
    if(TUMBLE_DETERMINISM_FLAGS)
        target_compile_options(tumble PUBLIC /fp:precise)
    endif()
else()
    target_compile_options(tumble PRIVATE -Wall -Wextra)
    if(TARGET tumble_thread_pool)
        target_compile_options(tumble_thread_pool PRIVATE -Wall -Wextra)
    endif()
    if(TUMBLE_DETERMINISM_FLAGS)
        target_compile_options(tumble PUBLIC -ffp-contract=off -fno-fast-math)
    endif()
endif()

if(TUMBLE_INSTALL)
    include(CMakePackageConfigHelpers)
    set(TUMBLE_CMAKE_PACKAGE_DIR "${CMAKE_INSTALL_LIBDIR}/cmake/tumble")

    if(TARGET tumble_thread_pool)
        install(TARGETS tumble_thread_pool EXPORT tumbleTargets
                ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
                LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
                RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
        install(DIRECTORY tumble_thread_pool DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} FILES_MATCHING PATTERN "*.h")
    endif()
    install(TARGETS tumble EXPORT tumbleTargets
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
    install(DIRECTORY tumble DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} FILES_MATCHING PATTERN "*.h")
    install(EXPORT tumbleTargets NAMESPACE tumble:: DESTINATION ${TUMBLE_CMAKE_PACKAGE_DIR})

    configure_package_config_file("${PROJECT_SOURCE_DIR}/cmake/tumbleConfig.cmake.in"
                                  "${PROJECT_BINARY_DIR}/tumbleConfig.cmake"
                                  INSTALL_DESTINATION ${TUMBLE_CMAKE_PACKAGE_DIR})
    write_basic_package_version_file("${PROJECT_BINARY_DIR}/tumbleConfigVersion.cmake"
                                     VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
    install(FILES "${PROJECT_BINARY_DIR}/tumbleConfig.cmake" "${PROJECT_BINARY_DIR}/tumbleConfigVersion.cmake"
            DESTINATION ${TUMBLE_CMAKE_PACKAGE_DIR})
endif()

if(TUMBLE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
    add_subdirectory(docs)
endif()

if(TUMBLE_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(TUMBLE_BUILD_SAMPLES)
    add_subdirectory(samples)
endif()

if(TUMBLE_DEMOS)
    add_subdirectory(demos/grocery)
    add_subdirectory(demos/destruction)
    add_subdirectory(demos/wizard)
    add_subdirectory(demos/racing)
endif()
