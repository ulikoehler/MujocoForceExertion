# Patch helper applied only to the FetchContent copy of Pinocchio.
# Pinocchio 4.1.0 unconditionally registers and builds its large upstream unit
# test suite through ctest, even when those executables are excluded from the
# default build. MujocoForceExertion fetches Pinocchio strictly as a minimal
# runtime dependency, so remove that subdirectory from the fetched copy.
if(NOT DEFINED PINOCCHIO_SOURCE_DIR)
  message(FATAL_ERROR "PINOCCHIO_SOURCE_DIR is required")
endif()

set(pinocchio_cmake "${PINOCCHIO_SOURCE_DIR}/CMakeLists.txt")
file(READ "${pinocchio_cmake}" pinocchio_cmake_contents)
string(REPLACE
  "\nadd_subdirectory(unittest)\n"
  "\n# add_subdirectory(unittest) # disabled by MujocoForceExertion FetchContent patch\n"
  pinocchio_cmake_contents
  "${pinocchio_cmake_contents}"
)
file(WRITE "${pinocchio_cmake}" "${pinocchio_cmake_contents}")
