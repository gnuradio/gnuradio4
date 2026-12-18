cmake_minimum_required(VERSION 3.27)
project(gr4-dependency-selection-smoke NONE)

include(CMakePackageConfigHelpers)
include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/ModuleRegistry.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/DependencyPackages.cmake")

# Provide a compatible Magic Enum package without requiring a network download
# or relying on the host distribution's packages.
set(fixture_prefix "${CMAKE_CURRENT_BINARY_DIR}/fixture")
set(config_dir "${fixture_prefix}/lib/cmake/magic_enum")
file(MAKE_DIRECTORY "${config_dir}")
file(WRITE "${config_dir}/magic_enumConfig.cmake" [=[
  add_library(magic_enum::magic_enum INTERFACE IMPORTED)
]=])
write_basic_package_version_file("${config_dir}/magic_enumConfigVersion.cmake"
  VERSION 0.9.3 COMPATIBILITY AnyNewerVersion ARCH_INDEPENDENT)

set(CMAKE_INSTALL_PREFIX "${CMAKE_CURRENT_BINARY_DIR}/install")
set(GR4_BUILD_TESTING OFF)
set(GR4_EXTRA_CMAKE_ARGS "-Dmagic_enum_DIR:PATH=${config_dir}")
set(deps_binary "${CMAKE_CURRENT_BINARY_DIR}/deps-build")
set(toolchain_args "")
foreach(variable CMAKE_C_COMPILER CMAKE_CXX_COMPILER CMAKE_TOOLCHAIN_FILE)
  if(DEFINED ${variable} AND NOT "${${variable}}" STREQUAL "")
    list(APPEND toolchain_args "-D${variable}:FILEPATH=${${variable}}")
  endif()
endforeach()

function(check_selection prefer_system expected_magic_enum)
  set(PREFER_SYSTEM_PACKAGES ${prefer_system})
  gr4_dependency_package_args(package_args "${fixture_prefix}" ${toolchain_args})
  execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${GR4_DEPS_SOURCE_DIR}" -B "${deps_binary}"
      -G "${CMAKE_GENERATOR}" "-DCMAKE_INSTALL_PREFIX=${CMAKE_INSTALL_PREFIX}"
      -DTARGET_GR_CORE=ON -DTARGET_TESTS=OFF ${package_args} ${ARGN}
    COMMAND_ERROR_IS_FATAL ANY)

  file(STRINGS "${deps_binary}/CMakeCache.txt" magic_enum_selection REGEX "^ENABLE_MAGIC_ENUM:BOOL=")
  if(NOT magic_enum_selection STREQUAL "ENABLE_MAGIC_ENUM:BOOL=${expected_magic_enum}")
    message(FATAL_ERROR "PREFER_SYSTEM_PACKAGES=${prefer_system}: expected Magic Enum ${expected_magic_enum}, got ${magic_enum_selection}")
  endif()
  if(NOT prefer_system)
    file(STRINGS "${deps_binary}/CMakeCache.txt" boost_ut_selection REGEX "^ENABLE_BOOST_UT:BOOL=")
    if(NOT boost_ut_selection STREQUAL "ENABLE_BOOST_UT:BOOL=ON")
      message(FATAL_ERROR "Source-only builds must retain Boost.UT with tests disabled")
    endif()
  endif()
endfunction()

# Use the same dependency build tree across preference changes. The final
# configure checks that an explicit user override takes precedence.
check_selection(ON OFF)
check_selection(OFF ON)
check_selection(ON OFF)
check_selection(ON ON -DENABLE_MAGIC_ENUM:BOOL=ON)
list(APPEND GR4_EXTRA_CMAKE_ARGS "-DCMAKE_DISABLE_FIND_PACKAGE_magic_enum:BOOL=ON")
check_selection(ON ON)
