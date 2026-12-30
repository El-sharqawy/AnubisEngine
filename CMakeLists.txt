cmake_minimum_required(VERSION 3.23)
project(AnubisEngineRoot LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Define the root of your engine directory as the output target
set(OUTPUT_DIR "${CMAKE_BINARY_DIR}/bin")
set(RUNTIME_DIR "${CMAKE_CURRENT_SOURCE_DIR}")

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${RUNTIME_DIR}")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_DEBUG "${RUNTIME_DIR}")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_RELEASE "${RUNTIME_DIR}")

if(MSVC)
    set(CMAKE_PDB_OUTPUT_DIRECTORY "${OUTPUT_DIR}")
    set(CMAKE_PDB_OUTPUT_DIRECTORY_DEBUG "${OUTPUT_DIR}/Debug")
    set(CMAKE_PDB_OUTPUT_DIRECTORY_RELEASE "${OUTPUT_DIR}/Release")
endif()

add_subdirectory(Extern/include/glad)
add_subdirectory(Extern/include/stb_image)

# Options to enable/disable executables if you want
option(ANUBIS_BUILD_SANDBOX "Build Sandbox executable" OFF)
option(ANUBIS_BUILD_EDITOR "Build Editor executable" ON)
option(ANUBIS_BUILD_TESTS "Build unit tests" ON)

# Engine library (must be added first so Sandbox/Editor can link it)
add_subdirectory(Engine)

# Apps
if (ANUBIS_BUILD_SANDBOX)
    add_subdirectory(Sandbox)
    if(MSVC)
        set_target_properties(Sandbox PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
    endif()
endif()

if (ANUBIS_BUILD_EDITOR)
    add_subdirectory(Editor)
    if(MSVC)
        set_target_properties(Editor PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
    endif()
endif()

if (ANUBIS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(Tests)
endif()

