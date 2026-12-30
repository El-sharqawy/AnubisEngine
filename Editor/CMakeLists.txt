cmake_minimum_required(VERSION 3.23)

project(Editor LANGUAGES CXX)

# Grab all sources recursively
set(Editor_Sources
    ${CMAKE_CURRENT_SOURCE_DIR}/Main.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/ImGInterface.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/TerrainManagerEditor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/TerrainMapEditor.cpp
)

set(Editor_Headers
    ${CMAKE_CURRENT_SOURCE_DIR}/ImGInterface.h
    ${CMAKE_CURRENT_SOURCE_DIR}/TerrainManagerEditor.h
    ${CMAKE_CURRENT_SOURCE_DIR}/TerrainMapEditor.h
)

add_executable(Editor)

target_sources(Editor
	PRIVATE
		${Editor_Sources}

	PUBLIC
	FILE_SET HEADERS
	BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR} # Use absolute path for safety
	FILES
		${Editor_Headers}
)

target_link_libraries(Editor
    PRIVATE
        Engine
)

target_include_directories(Editor
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE
        ${CMAKE_SOURCE_DIR}/Engine
)

target_link_directories(Editor PRIVATE
        "${CMAKE_SOURCE_DIR}/Extern/lib/vulkan"
        $<$<CONFIG:Debug>:${CMAKE_SOURCE_DIR}/Extern/lib/Windows/Debug>
        $<$<CONFIG:Release,RelWithDebInfo,MinSizeRel>:${CMAKE_SOURCE_DIR}/Extern/lib/Windows/Release>
)

set_target_properties(Editor PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
)
