# Minimal Eigen3 package module for header-only Eigen installations. The
# pinocchioConfig.cmake installed at /opt/openrobots uses find_dependency(Eigen3)
# but this machine does not install Eigen's own CMake package file.
if(TARGET Eigen3::Eigen)
    set(Eigen3_FOUND TRUE)
    return()
endif()

find_path(EIGEN3_INCLUDE_DIR Eigen/Core
    PATHS
        ${MFE_EIGEN_INCLUDE_DIR}
        "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen"
        /opt/openrobots/include/eigen3
        /usr/local/include/eigen3
        /usr/include/eigen3
)

if(NOT EIGEN3_INCLUDE_DIR)
    set(Eigen3_FOUND FALSE)
    if(Eigen3_FIND_REQUIRED)
        message(FATAL_ERROR "Eigen headers not found")
    endif()
    return()
endif()

add_library(Eigen3::Eigen INTERFACE IMPORTED GLOBAL)
set_target_properties(Eigen3::Eigen PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${EIGEN3_INCLUDE_DIR}")
set(Eigen3_FOUND TRUE)
