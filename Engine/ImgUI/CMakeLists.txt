cmake_minimum_required(VERSION 3.23)
project(ImgUI LANGUAGES CXX)

# Set the C++ standard to C20 or latest
if (MSVC)
    # We use 'target' level settings instead of global 'add_compile_options'
    # to prevent flag clashing.
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    add_compile_options(/MP)
else()
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED YES)
endif()

set(ImgUI_Sources
    ## ImgUI
    ${CMAKE_CURRENT_SOURCE_DIR}/src/imgui.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/imgui_demo.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/imgui_draw.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/imgui_tables.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/imgui_widgets.cpp

    ## ImgUI Dialog
    ${CMAKE_CURRENT_SOURCE_DIR}/src/ImGuiFileDialog.cpp

    ## ImGuizmo
    ${CMAKE_CURRENT_SOURCE_DIR}/src/ImGuizmo/GraphEditor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/ImGuizmo/ImCurveEdit.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/ImGuizmo/ImGradient.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/ImGuizmo/ImGuizmo.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/ImGuizmo/ImSequencer.cpp

    ## backends
    ${CMAKE_CURRENT_SOURCE_DIR}/src/backends/imgui_impl_glfw.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/backends/imgui_impl_opengl3.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/backends/imgui_impl_vulkan.cpp
)

set(ImgUI_Headers
    ## ImgUI
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/imconfig.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/imgui.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/imgui_internal.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/imstb_rectpack.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/imstb_textedit.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/imstb_truetype.h

    ## ImgUI Dialog
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/ImGuiFileDialog.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/ImGuiFileDialogConfig.h

    ## ImGuizmo
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/ImGuizmo/GraphEditor.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/ImGuizmo/ImCurveEdit.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/ImGuizmo/ImGradient.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/ImGuizmo/ImGuizmo.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/ImGuizmo/ImSequencer.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/ImGuizmo/ImZoomSlider.h

    ## backends
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/backends/imgui_impl_glfw.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/backends/imgui_impl_opengl3.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/backends/imgui_impl_opengl3_loader.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Include/backends/imgui_impl_vulkan.h
)

add_library(ImgUI STATIC)

target_sources(ImgUI
	PRIVATE
		${ImgUI_Sources}

	PUBLIC
	FILE_SET HEADERS
	BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR} # Use absolute path for safety
	FILES
		${ImgUI_Headers}	        
)

# This ensures that library knows where its own headers are during its own compilation
target_include_directories(ImgUI PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include) # exposes ImgUI/include/
target_include_directories(ImgUI PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include/backends) # exposes ImgUI/include/backends
target_include_directories(ImgUI PRIVATE "Extern/include")

# Tells the compiler to optimize for the current CPU architecture (AVX2/FMA)
if(NOT MSVC)
    add_compile_options(
    -march=native
    $<$<CONFIG:Debug>:-O0 -g>
    $<$<CONFIG:Release>:-O3>
)
endif()
