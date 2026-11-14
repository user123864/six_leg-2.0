# An official SDK or the include/ and libmujoco.so.* in a Python wheel may be
# selected explicitly. Do not download dependencies during a build.
set(MUJOCO_ROOT "$ENV{MUJOCO_ROOT}" CACHE PATH "MuJoCo SDK root (contains include/mujoco and lib)")
find_path(MuJoCo_INCLUDE_DIR mujoco/mujoco.h
  HINTS "${MUJOCO_ROOT}" ENV MUJOCO_ROOT PATH_SUFFIXES include)
find_library(MuJoCo_LIBRARY NAMES mujoco
  HINTS "${MUJOCO_ROOT}" ENV MUJOCO_ROOT PATH_SUFFIXES lib bin)
if(NOT MuJoCo_LIBRARY AND MUJOCO_ROOT)
  file(GLOB _mujoco_versioned_libs "${MUJOCO_ROOT}/lib/libmujoco.so.*"
    "${MUJOCO_ROOT}/libmujoco.so.*")
  list(SORT _mujoco_versioned_libs)
  list(LENGTH _mujoco_versioned_libs _mujoco_count)
  if(_mujoco_count EQUAL 1)
    list(GET _mujoco_versioned_libs 0 _mujoco_selected_library)
    set(MuJoCo_LIBRARY "${_mujoco_selected_library}" CACHE FILEPATH
      "MuJoCo shared library" FORCE)
  endif()
endif()
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(MuJoCo
  REQUIRED_VARS MuJoCo_INCLUDE_DIR MuJoCo_LIBRARY
  REASON_FAILURE_MESSAGE "Install MuJoCo 3.3.x or 3.11.0 SDK and set -DMUJOCO_ROOT=/absolute/sdk/path. Both headers and the shared library are required.")
if(MuJoCo_FOUND AND NOT TARGET MuJoCo::MuJoCo)
  add_library(MuJoCo::MuJoCo SHARED IMPORTED)
  set_target_properties(MuJoCo::MuJoCo PROPERTIES
    IMPORTED_LOCATION "${MuJoCo_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${MuJoCo_INCLUDE_DIR}")
endif()
