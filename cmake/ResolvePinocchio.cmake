# Resolve Pinocchio from a system/robotpkg/ROS installation when available.
# As a convenience fallback, optionally fetch a minimal source build. The
# fallback intentionally disables parsers, collision, Python, visualizers,
# examples, tests, and template instantiation: MujocoForceExertion only needs
# the scalar rigid-body model/algorithm headers.
#
# The fallback still needs Boost filesystem/serialization development files.
# On Ubuntu these are small, readily available packages:
#   sudo apt install libboost-filesystem-dev libboost-serialization-dev

option(MFE_FETCH_PINOCCHIO
    "Fetch a minimal Pinocchio source tree if no installed package is found (needs Boost filesystem/serialization)"
    ON)
option(MFE_FORCE_FETCH_PINOCCHIO
    "Use the fetched minimal Pinocchio even if an installed package is available"
    OFF)

if(NOT MFE_FORCE_FETCH_PINOCCHIO)
    find_package(pinocchio QUIET CONFIG)
endif()

if(TARGET pinocchio::pinocchio_default)
    # Pinocchio 3/4 split the scalar rigid-body library from optional parser
    # and collision components. The core target is sufficient here.
    set(MFE_PINOCCHIO_TARGET pinocchio::pinocchio_default)
elseif(TARGET pinocchio::pinocchio)
    # Older packaged versions export only the umbrella target.
    set(MFE_PINOCCHIO_TARGET pinocchio::pinocchio)
endif()

if(MFE_PINOCCHIO_TARGET)
    message(STATUS "Using installed Pinocchio (${MFE_PINOCCHIO_TARGET})")
    set(MFE_USING_FETCHED_PINOCCHIO OFF)
    return()
endif()

if(NOT MFE_FETCH_PINOCCHIO)
    message(FATAL_ERROR
        "Pinocchio was not found. Install it (for example robotpkg-pinocchio "
        "or ros-rolling-pinocchio), set pinocchio_DIR/CMAKE_PREFIX_PATH, or "
        "reconfigure with -DMFE_FETCH_PINOCCHIO=ON.")
endif()

# CMake 4 removes the FindBoost module (CMP0167), and Pinocchio's own build uses
# the BoostConfig/custom module from jrl-cmakemodules instead. Check for the
# required Boost development files directly so this project does not depend on
# the removed FindBoost module either.
find_path(MFE_BOOST_INCLUDE_DIR boost/filesystem.hpp)
find_path(MFE_BOOST_SERIALIZATION_INCLUDE_DIR boost/serialization/serialization.hpp)
find_library(MFE_BOOST_FILESYSTEM_LIBRARY boost_filesystem)
find_library(MFE_BOOST_SERIALIZATION_LIBRARY boost_serialization)
if(NOT MFE_BOOST_INCLUDE_DIR OR NOT MFE_BOOST_SERIALIZATION_INCLUDE_DIR OR
   NOT MFE_BOOST_FILESYSTEM_LIBRARY OR NOT MFE_BOOST_SERIALIZATION_LIBRARY)
    message(FATAL_ERROR
        "The fetched Pinocchio fallback requires Boost filesystem/serialization. "
        "On Ubuntu install them with:\n"
        "  sudo apt install libboost-filesystem-dev libboost-serialization-dev\n"
        "Then re-run CMake. Alternatively install Pinocchio system-wide or point "
        "CMAKE_PREFIX_PATH at a custom Boost installation.")
endif()

message(STATUS
    "Pinocchio not found; fetching minimal Pinocchio 4.1.0 source build")

include(FetchContent)

# Pinocchio normally fetches jrl-cmakemodules itself without pinning it.
# Predeclare the same FetchContent name with a pinned archive/hash; Pinocchio's
# later declaration is ignored by CMake, so the verified copy is used instead.
FetchContent_Declare(jrl-cmakemodules
    URL https://github.com/jrl-umi3218/jrl-cmakemodules/archive/648efca10ffc9081c633e5d23d8b069e89eee341.tar.gz
    URL_HASH SHA256=4a0a7948a7daa64d614ada0a3c5334c939975312adafb8e23b316dfd1c187820
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)

FetchContent_Declare(pinocchio
    URL https://github.com/stack-of-tasks/pinocchio/archive/refs/tags/v4.1.0.tar.gz
    URL_HASH SHA256=6088e6954883af233489cbabc391bc70b884f9a7a57cd79f11dd28bcad62e08d
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    PATCH_COMMAND
        ${CMAKE_COMMAND}
        "-DPINOCCHIO_SOURCE_DIR=<SOURCE_DIR>"
        -P "${CMAKE_CURRENT_LIST_DIR}/PinocchioDisableTests.cmake")

# Keep the source fallback small and avoid optional dependency chains. These
# are normal (non-cache) variables; CMake's option() commands inside Pinocchio
# honor them under CMP0077 without overwriting user cache entries.
set(BUILD_PYTHON_INTERFACE OFF)
set(BUILD_WITH_LIBPYTHON OFF)
set(BUILD_WITH_URDF_SUPPORT OFF)
set(BUILD_WITH_SDF_SUPPORT OFF)
set(BUILD_WITH_COLLISION_SUPPORT OFF)
set(BUILD_WITH_AUTODIFF_SUPPORT OFF)
set(BUILD_WITH_CASADI_SUPPORT OFF)
set(BUILD_WITH_CODEGEN_SUPPORT OFF)
set(BUILD_WITH_OPENMP_SUPPORT OFF)
set(BUILD_WITH_EXTRA_SUPPORT OFF)
set(BUILD_WITH_RTSAN OFF)
set(BUILD_EXAMPLES OFF)
set(BUILD_TESTING OFF)
set(BUILD_ADVANCED_TESTING OFF)
set(BUILD_UTILS OFF)
set(BUILD_BENCHMARK OFF)
set(GENERATE_PYTHON_STUBS OFF)
set(INSTALL_DOCUMENTATION OFF)
set(PINOCCHIO_BUILD_VISUALIZERS OFF)
set(PINOCCHIO_BUILD_WITH_TRACY OFF)
set(ENABLE_TEMPLATE_INSTANTIATION OFF)

FetchContent_MakeAvailable(pinocchio)

if(TARGET pinocchio::pinocchio_default)
    set(MFE_PINOCCHIO_TARGET pinocchio::pinocchio_default)
elseif(TARGET pinocchio::pinocchio)
    set(MFE_PINOCCHIO_TARGET pinocchio::pinocchio)
else()
    message(FATAL_ERROR "Fetched Pinocchio did not provide a usable CMake target")
endif()
set(MFE_USING_FETCHED_PINOCCHIO ON)
