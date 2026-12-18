cmake_minimum_required(VERSION 3.16)
project(rsim LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(RSIM_BUILD_VIEWER "Build the 3D OpenGL viewer" ON)

add_library(rsim
    core/transform.cpp
    model/robot.cpp
    robots/arm5dof.cpp
)
target_include_directories(rsim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

function(rsim_enable_warnings target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4)
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(MINGW)
        get_target_property(target_type ${target_name} TYPE)
        if(target_type STREQUAL "EXECUTABLE")
            target_link_options(${target_name} PRIVATE -static)
        endif()
    endif()
endfunction()

rsim_enable_warnings(rsim)

add_executable(print_fk examples/print_fk.cpp)
target_link_libraries(print_fk PRIVATE rsim)
rsim_enable_warnings(print_fk)

add_executable(rsim_tests tests/test_main.cpp)
target_link_libraries(rsim_tests PRIVATE rsim)
rsim_enable_warnings(rsim_tests)

if(RSIM_BUILD_VIEWER)
    include(FetchContent)

    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)

    FetchContent_Declare(
        glfw
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG 3.4
    )
    FetchContent_MakeAvailable(glfw)

    set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "" FORCE)
    set(glew-cmake_BUILD_SHARED OFF CACHE BOOL "" FORCE)
    set(glew-cmake_BUILD_STATIC ON CACHE BOOL "" FORCE)
    set(ONLY_LIBS ON CACHE BOOL "" FORCE)

    FetchContent_Declare(
        glew
        GIT_REPOSITORY https://github.com/Perlmint/glew-cmake.git
        GIT_TAG glew-cmake-2.2.0
    )
    FetchContent_MakeAvailable(glew)

    FetchContent_Declare(
        imgui
        GIT_REPOSITORY https://github.com/ocornut/imgui.git
        GIT_TAG v1.91.6
    )
    FetchContent_MakeAvailable(imgui)

    add_library(imgui STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
    )
    target_include_directories(imgui PUBLIC
        ${imgui_SOURCE_DIR}
        ${imgui_SOURCE_DIR}/backends
    )
    target_link_libraries(imgui PUBLIC glfw)

    find_package(OpenGL REQUIRED)

    add_executable(rsim_viewer
        viewer/mat4f.cpp
        viewer/camera.cpp
        viewer/shader.cpp
        viewer/mesh.cpp
        viewer/renderer.cpp
        viewer/gui.cpp
        viewer/main.cpp
    )
    target_link_libraries(rsim_viewer PRIVATE
        rsim
        glfw
        libglew_static
        imgui
        OpenGL::GL
    )
    rsim_enable_warnings(rsim_viewer)

    # Viewer math and camera have no GL/third-party deps, so test them directly.
    target_sources(rsim_tests PRIVATE
        viewer/mat4f.cpp
        viewer/camera.cpp
    )
    target_compile_definitions(rsim_tests PRIVATE RSIM_HAS_VIEWER_MATH)
endif()

enable_testing()
add_test(NAME rsim_tests COMMAND rsim_tests)
