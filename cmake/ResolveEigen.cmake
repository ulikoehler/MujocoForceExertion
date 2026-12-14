# Pinocchio's CMake package calls find_dependency(Eigen3). This project keeps
# Eigen header-only and supplies a small FindEigen3.cmake module; here we first
# locate the headers and create the target that module will reuse.
include(FetchContent)

find_path(MFE_EIGEN_INCLUDE_DIR Eigen/Core
    PATHS
        "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen"
        /opt/openrobots/include/eigen3
        /usr/local/include/eigen3
        /usr/include/eigen3
)

if(NOT MFE_EIGEN_INCLUDE_DIR)
    message(STATUS "Eigen headers not found locally; fetching Eigen 3.4.0")
    set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
    set(EIGEN_BUILD_TESTING OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(eigen
        GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
        GIT_TAG 3147391d946bb4b6c68edd901f2add6ac1f31f8c  # Eigen 3.4.0
        GIT_SHALLOW FALSE)
    FetchContent_MakeAvailable(eigen)
    set(MFE_EIGEN_INCLUDE_DIR "${eigen_SOURCE_DIR}" CACHE PATH "Eigen include root" FORCE)
endif()

if(NOT TARGET Eigen3::Eigen)
    add_library(Eigen3::Eigen INTERFACE IMPORTED GLOBAL)
    set_target_properties(Eigen3::Eigen PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES "${MFE_EIGEN_INCLUDE_DIR}")
endif()
set(EIGEN3_INCLUDE_DIR "${MFE_EIGEN_INCLUDE_DIR}")
