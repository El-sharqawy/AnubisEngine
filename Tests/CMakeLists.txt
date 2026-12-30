cmake_minimum_required(VERSION 3.23)
project(AnubisTests LANGUAGES CXX)

add_executable(MathTests
    Math/TestMain.cpp
    Math/TestMatrix4.cpp
    Math/TestQuaternion.cpp
    Math/TestProjections.cpp
)

if (Sandbox)
target_link_options(Sandbox PRIVATE
    "/INCREMENTAL"
    "/ILK:${OUTPUT_DIR}/MathTests.ilk"
)
endif()

target_link_libraries(MathTests PRIVATE Math)

target_include_directories(MathTests PRIVATE
    "${CMAKE_SOURCE_DIR}/Extern/include"
)

if (MSVC)
    target_compile_options(MathTests PRIVATE /utf-8 /W3)
endif()

add_test(NAME MathTests COMMAND MathTests)
