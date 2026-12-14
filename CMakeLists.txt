cmake_minimum_required(VERSION 3.22)
project(MujocoForceExertion VERSION 0.1.0 LANGUAGES CXX)

if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()
if(POLICY CMP0144)
    cmake_policy(SET CMP0144 NEW)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MFE_BUILD_EXAMPLES "Build graphical examples" ON)
option(MFE_BUILD_TESTS "Build tests" ON)
set(PINOCCHIO_ROOT "/opt/openrobots" CACHE PATH "Pinocchio installation prefix")

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
list(APPEND CMAKE_PREFIX_PATH "${PINOCCHIO_ROOT}")

include(ResolveEigen)
include(ResolvePinocchio)

# MuJoCo is used by the reusable interaction library itself. This project
# requires the MuJoCo 4.x C API. Prefer a compatible system installation; if the
# discovered system headers are not 4.x, fall back to the pinned prebuilt 4.0.1
# package rather than compiling against an incompatible API.
include(FetchContent)

function(mfe_mujoco_version_header include_dir version_var)
    set(${version_var} "" PARENT_SCOPE)
    if(NOT include_dir)
        return()
    endif()
    set(_header "${include_dir}/mujoco/mujoco.h")
    if(NOT EXISTS "${_header}")
        return()
    endif()
    file(STRINGS "${_header}" _lines
        REGEX "^[ \t]*#[ \t]*define[ \t]+mjVERSION_HEADER[ \t]+[0-9]+")
    if(NOT _lines)
        return()
    endif()
    list(GET _lines 0 _line)
    string(REGEX MATCH "mjVERSION_HEADER[ \t]+([0-9]+)" _match "${_line}")
    if(CMAKE_MATCH_1)
        set(${version_var} "${CMAKE_MATCH_1}" PARENT_SCOPE)
    endif()
endfunction()

find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h)
find_library(MUJOCO_LIBRARY mujoco)

set(MFE_MUJOCO_USABLE OFF)
if(MUJOCO_INCLUDE_DIR AND MUJOCO_LIBRARY)
    mfe_mujoco_version_header("${MUJOCO_INCLUDE_DIR}" _mfe_mujoco_version)
    if(_mfe_mujoco_version AND _mfe_mujoco_version GREATER_EQUAL 4000000 AND
       _mfe_mujoco_version LESS 5000000)
        set(MFE_MUJOCO_USABLE ON)
    else()
        message(STATUS
            "Ignoring incompatible MuJoCo at ${MUJOCO_INCLUDE_DIR} "
            "(mjVERSION_HEADER=${_mfe_mujoco_version}); MuJoCo 4.x required")
    endif()
endif()

if(NOT MFE_MUJOCO_USABLE)
    FetchContent_Declare(mujoco_prebuilt
        URL https://github.com/google-deepmind/mujoco/releases/download/4.0.1/mujoco-4.0.1-linux-x86_64.tar.gz
        URL_HASH SHA256=8df1308b2900a4ed6c18717ebbc9d66d53ab3fe7a4da860a7d5b21f94607299d
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(mujoco_prebuilt)
    set(MUJOCO_INCLUDE_DIR "${mujoco_prebuilt_SOURCE_DIR}/include"
        CACHE PATH "MuJoCo include directory" FORCE)
    set(MUJOCO_LIBRARY "${mujoco_prebuilt_SOURCE_DIR}/lib/libmujoco.so"
        CACHE FILEPATH "MuJoCo library" FORCE)
endif()

if(NOT MUJOCO_INCLUDE_DIR OR NOT MUJOCO_LIBRARY)
    message(FATAL_ERROR "MuJoCo headers/library not found")
endif()

mfe_mujoco_version_header("${MUJOCO_INCLUDE_DIR}" MFE_MUJOCO_VERSION_HEADER)
if(NOT MFE_MUJOCO_VERSION_HEADER)
    message(FATAL_ERROR
        "Could not determine MuJoCo version from "
        "${MUJOCO_INCLUDE_DIR}/mujoco/mujoco.h")
endif()
if(MFE_MUJOCO_VERSION_HEADER LESS 4000000 OR
   MFE_MUJOCO_VERSION_HEADER GREATER_EQUAL 5000000)
    message(FATAL_ERROR
        "MuJoCo 4.x required, but ${MUJOCO_INCLUDE_DIR} provides "
        "mjVERSION_HEADER=${MFE_MUJOCO_VERSION_HEADER}. Install MuJoCo 4.x or "
        "remove the incompatible MuJoCo installation so CMake can fetch 4.0.1.")
endif()
message(STATUS
    "Using MuJoCo mjVERSION_HEADER=${MFE_MUJOCO_VERSION_HEADER} "
    "(${MUJOCO_INCLUDE_DIR})")

add_library(mujoco::mujoco SHARED IMPORTED GLOBAL)
set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}")

add_library(mujoco_force_exertion
    src/camera_projection.cpp
    src/force_interactor.cpp
    src/force_recall.cpp
    src/force_visualizer.cpp
    src/mass_attachment.cpp
    src/surface_utils.cpp
)
add_library(mfx::mujoco_force_exertion ALIAS mujoco_force_exertion)
target_include_directories(mujoco_force_exertion PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(mujoco_force_exertion PUBLIC
    Eigen3::Eigen mujoco::mujoco)
target_compile_features(mujoco_force_exertion PUBLIC cxx_std_20)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(mujoco_force_exertion PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Pinocchio gravity compensation is reusable but intentionally separate from
# the mouse-force library: consumers that only need interaction do not have to
# link a rigid-body dynamics backend.
add_library(pinocchio_gravity src/pinocchio_gravity_compensator.cpp)
add_library(mfx::pinocchio_gravity ALIAS pinocchio_gravity)
target_include_directories(pinocchio_gravity PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(pinocchio_gravity PUBLIC Eigen3::Eigen ${MFE_PINOCCHIO_TARGET})
target_compile_features(pinocchio_gravity PUBLIC cxx_std_20)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(pinocchio_gravity PRIVATE -Wall -Wextra -Wpedantic)
endif()

# FR3-specific Pinocchio support is deliberately a separate target. The force
# interaction library stays robot-agnostic; examples/tests opt into the FR3
# model only when needed.
add_library(fr3_pinocchio src/fr3_pinocchio.cpp)
add_library(mfx::fr3_pinocchio ALIAS fr3_pinocchio)
target_include_directories(fr3_pinocchio PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(fr3_pinocchio PUBLIC Eigen3::Eigen ${MFE_PINOCCHIO_TARGET})
target_compile_features(fr3_pinocchio PUBLIC cxx_std_20)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(fr3_pinocchio PRIVATE -Wall -Wextra -Wpedantic)
endif()

set(MFE_FR3_MODEL_PATH "${CMAKE_CURRENT_SOURCE_DIR}/models/fr3_torque.xml")

if(MFE_BUILD_EXAMPLES)
    find_package(OpenGL REQUIRED)

    FetchContent_Declare(glfw
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG 7b6aead9fb88b3623e3b3725ebb42670cbe4c579  # glfw 3.4
        GIT_SHALLOW FALSE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(glfw)

    FetchContent_Declare(imgui
        GIT_REPOSITORY https://github.com/ocornut/imgui.git
        GIT_TAG f401021d5a5d56fe2304056c391e78f81c8d4b8f  # imgui v1.91.5
        GIT_SHALLOW FALSE)
    FetchContent_MakeAvailable(imgui)
    add_library(imgui_glfw STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl2.cpp)
    target_include_directories(imgui_glfw PUBLIC
        ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
    target_link_libraries(imgui_glfw PUBLIC glfw OpenGL::GL)

    add_executable(fr3_gravcomp examples/fr3_gravcomp.cpp)
    target_link_libraries(fr3_gravcomp PRIVATE
        mfx::mujoco_force_exertion mfx::pinocchio_gravity mfx::fr3_pinocchio imgui_glfw OpenGL::GL)
    target_compile_definitions(fr3_gravcomp PRIVATE
        MFE_FR3_MODEL_PATH="${MFE_FR3_MODEL_PATH}")

    # Optional surfaceless-EGL render smoke test. This is deliberately part of
    # the example rather than the reusable library: it validates that the
    # decorative force-vector geoms are accepted by MuJoCo's OpenGL renderer
    # even on machines without an X/Wayland display.
    find_library(EGL_LIBRARY EGL)
    find_path(EGL_INCLUDE_DIR EGL/egl.h)
    if(EGL_LIBRARY AND EGL_INCLUDE_DIR)
        target_compile_definitions(fr3_gravcomp PRIVATE MFE_WITH_EGL)
        target_include_directories(fr3_gravcomp PRIVATE ${EGL_INCLUDE_DIR})
        target_link_libraries(fr3_gravcomp PRIVATE ${EGL_LIBRARY})
    endif()

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(fr3_gravcomp PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

if(MFE_BUILD_TESTS)
    enable_testing()
    foreach(test_name IN ITEMS
            test_camera_projection
            test_force_interactor
            test_force_recall
            test_mass_attachment
            test_dynamic_exertion
            test_gravity_compensation)
        add_executable(${test_name} tests/${test_name}.cpp)
        target_link_libraries(${test_name} PRIVATE mfx::mujoco_force_exertion mfx::pinocchio_gravity mfx::fr3_pinocchio)
        target_compile_definitions(${test_name} PRIVATE
            MFE_FR3_MODEL_PATH="${MFE_FR3_MODEL_PATH}")
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        add_test(NAME ${test_name} COMMAND ${test_name})
    endforeach()

    if(TARGET fr3_gravcomp)
        add_test(NAME fr3_gravcomp_smoke
            COMMAND fr3_gravcomp --smoke 1.0)
        if(EGL_LIBRARY AND EGL_INCLUDE_DIR)
            add_test(NAME fr3_force_vector_render_smoke
                COMMAND fr3_gravcomp --render-smoke
                    ${CMAKE_CURRENT_BINARY_DIR}/fr3-force-vector-smoke.ppm)
        endif()
    endif()
endif()
