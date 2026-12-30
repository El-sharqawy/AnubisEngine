cmake_minimum_required(VERSION 3.23)
project(Engine LANGUAGES CXX)

# Set the C standard to C23 or latest
if (MSVC)
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    # This ensures C flags ONLY go to .c files
    add_compile_options($<$<COMPILE_LANGUAGE:C>:/std:clatest>)
    # This ensures CXX flags ONLY go to .cpp files
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:/std:c++20>)
    add_compile_options(/utf-8)        # Treat source as UTF-8
    add_compile_options(/MP)
else()
	set(CMAKE_C_STANDARD 23)
	set(CMAKE_C_STANDARD_REQUIRED ON)
	set(CMAKE_C_EXTENSIONS ON) # Set to ON if you want 'gnu23' features
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED YES)
    add_compile_options(/utf-8)        # Treat source as UTF-8
endif()

set(CMAKE_BUILD_TYPE Debug)

add_library(Engine STATIC)

target_sources(Engine
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/AnubisEngine.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/Stdafx.cpp
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/AnubisEngine.h
        ${CMAKE_CURRENT_SOURCE_DIR}/Stdafx.h
)

# Make Engine root visible to itself and sub-libraries
target_include_directories(Engine
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}       # contains Stdafx.h
        ${CMAKE_SOURCE_DIR}/Extern/Include   # AnubisEngine/Extern/Include
)

include_directories(BEFORE "${CMAKE_SOURCE_DIR}/Extern/include")

# 2. Tell CMake where the compiled .a or .so or .lib files are
link_directories("${CMAKE_SOURCE_DIR}/Extern/lib")
include_directories("${CMAKE_CURRENT_SOURCE_DIR}")

# Global PCH for Engine target itself
target_precompile_headers(Engine
    PUBLIC         # export the PCH to dependants
        "Stdafx.h" # must be reachable through include dirs above
)

target_link_libraries(Engine
    PUBLIC
        Math
        ImgUI
        Core
        Model
        Renderer
        Scene
        Terrain

        # Extern Libraries
        glad
        stb_image
)

add_subdirectory(Math)
add_subdirectory(ImgUI)
add_subdirectory(Core)
add_subdirectory(Model)
add_subdirectory(Renderer)
add_subdirectory(Scene)
add_subdirectory(Terrain)

if (WIN32)
target_link_directories(Engine PRIVATE
        "${CMAKE_SOURCE_DIR}/Extern/lib/vulkan"
        $<$<CONFIG:Debug>:${CMAKE_SOURCE_DIR}/Extern/lib/Windows/Debug>
        $<$<CONFIG:Release,RelWithDebInfo,MinSizeRel>:${CMAKE_SOURCE_DIR}/Extern/lib/Windows/Release>
)
target_link_libraries(Engine PRIVATE 
    # Vulkan Library
    vulkan-1

    # GLFW
    $<$<CONFIG:Debug>:glfw3_d>
    $<$<CONFIG:Release,RelWithDebInfo,MinSizeRel>:glfw3>

    # Assimp + zlib
    $<$<CONFIG:Debug>:assimp-vc145-mtd zlibstatic_mtd>
    $<$<CONFIG:Release,RelWithDebInfo,MinSizeRel>:assimp-vc145-mt zlibstatic_mt>

    # Python
    $<$<CONFIG:Debug>:python3_d python314_d>
    $<$<CONFIG:Release,RelWithDebInfo,MinSizeRel>:python3 python314>

    # FreeType GL
    $<$<CONFIG:Debug>:freetype_d freetypegl_d>
    $<$<CONFIG:Release,RelWithDebInfo,MinSizeRel>:freetype freetypegl>

    # Other standard Windows system 
    opengl32.lib
    gdi32.lib 
    user32.lib 
    shell32.lib
)
else()
target_link_libraries(Engine PRIVATE 
    $<$<CONFIG:Debug>:"${CMAKE_SOURCE_DIR}/Extern/lib/Linux/libglfw_d.so">
    $<$<CONFIG:Release>:"${CMAKE_SOURCE_DIR}/Extern/lib/Linux/libglfw.so">
    GL
    dl
    m
    pthread
)
endif()