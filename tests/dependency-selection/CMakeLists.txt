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
set(GR4_EXTRA_CMAKE_ARGS "-Dmagic_enum_DIR:PATH=${config_dir}")
set(deps_binary "${CMAKE_CURRENT_BINARY_DIR}/deps-build")
set(toolchain_args "")
foreach(variable CMAKE_C_COMPILER CMAKE_CXX_COMPILER CMAKE_TOOLCHAIN_FILE)
  if(DEFINED ${variable} AND NOT "${${variable}}" STREQUAL "")
    list(APPEND toolchain_args "-D${variable}:FILEPATH=${${variable}}")
  endif()
endforeach()

function(check_selection prefer_system target_tests expected_magic_enum)
  set(PREFER_SYSTEM_PACKAGES ${prefer_system})
  set(GR4_BUILD_TESTING ${target_tests})
  gr4_dependency_package_args(package_args "${fixture_prefix}"
    "gnuradio4-core;gnuradio4-blocks" ${toolchain_args})
  execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${GR4_DEPS_SOURCE_DIR}" -B "${deps_binary}"
      -G "${CMAKE_GENERATOR}" "-DCMAKE_INSTALL_PREFIX=${CMAKE_INSTALL_PREFIX}"
      -DTARGET_GR_CORE=ON "-DTARGET_TESTS=${target_tests}" ${package_args} ${ARGN}
    COMMAND_ERROR_IS_FATAL ANY)

  file(STRINGS "${deps_binary}/CMakeCache.txt" magic_enum_selection REGEX "^ENABLE_MAGIC_ENUM:BOOL=")
  if(NOT magic_enum_selection STREQUAL "ENABLE_MAGIC_ENUM:BOOL=${expected_magic_enum}")
    message(FATAL_ERROR "PREFER_SYSTEM_PACKAGES=${prefer_system}: expected Magic Enum ${expected_magic_enum}, got ${magic_enum_selection}")
  endif()
  if(NOT prefer_system)
    file(STRINGS "${deps_binary}/CMakeCache.txt" boost_ut_selection REGEX "^ENABLE_BOOST_UT:BOOL=")
    if(NOT boost_ut_selection STREQUAL "ENABLE_BOOST_UT:BOOL=ON")
      message(FATAL_ERROR "Source-only builds must retain Boost.UT with TARGET_TESTS=${target_tests}")
    endif()
  endif()
endfunction()

# Start with a fresh cache and disable testing in the same dependency build
# tree. Boost.UT must remain enabled for the default Blocks examples.
check_selection(OFF ON ON --fresh)
check_selection(OFF OFF ON)

# Reuse that tree across preference changes and an explicit override.
check_selection(ON OFF OFF)
check_selection(OFF OFF ON)
check_selection(ON OFF OFF)
check_selection(ON OFF ON -DENABLE_MAGIC_ENUM:BOOL=ON)
list(APPEND GR4_EXTRA_CMAKE_ARGS "-DCMAKE_DISABLE_FIND_PACKAGE_magic_enum:BOOL=ON")
check_selection(ON OFF ON)

# Simulate a distribution that ships Boost headers and cpp-httplib.pc, but
# neither of their CMake package configs. Restrict config-mode lookups to the
# fixture so the result does not depend on the host's installed configs.
set(lookup_prefix "${CMAKE_CURRENT_BINARY_DIR}/lookup-fixture")
set(boost_include_dir "${lookup_prefix}/include")
file(MAKE_DIRECTORY "${boost_include_dir}/boost" "${lookup_prefix}/lib/pkgconfig")
file(WRITE "${boost_include_dir}/boost/version.hpp"
  "#define BOOST_VERSION 109000\n#define BOOST_LIB_VERSION \"1_90\"\n")
foreach(header config asio beast)
  file(WRITE "${boost_include_dir}/boost/${header}.hpp" "")
endforeach()
file(WRITE "${lookup_prefix}/lib/pkgconfig/cpp-httplib.pc" [=[
Name: cpp-httplib
Description: Header-only httplib test fixture
Version: 0.26.0
]=])
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  set(ENV{PKG_CONFIG_LIBDIR} "${lookup_prefix}/lib/pkgconfig")
  set(ENV{PKG_CONFIG_PATH} "")
endif()

set(PREFER_SYSTEM_PACKAGES ON)
set(GR4_BUILD_TESTING OFF)
set(GR4_EXTRA_CMAKE_ARGS
  "-DCMAKE_FIND_ROOT_PATH:PATH=${lookup_prefix}"
  "-DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE:STRING=ONLY"
  "-DBoost_NO_SYSTEM_PATHS:BOOL=ON"
  "-DBoost_INCLUDE_DIR:PATH=${boost_include_dir}")
set(base_modules "gnuradio4-core;gnuradio4-blocks")
gr4_dependency_package_args(control_args "${lookup_prefix}" "${base_modules};gnuradio4-control-plane" ${toolchain_args})
if("-DENABLE_BOOST:BOOL=OFF" IN_LIST control_args OR "-DENABLE_HTTPLIB:BOOL=OFF" IN_LIST control_args)
  message(FATAL_ERROR "Control Plane requires Boost and httplib CMake packages, even with testing disabled")
endif()

gr4_dependency_package_args(studio_args "${lookup_prefix}" "${base_modules};gnuradio4-studio-blocks" ${toolchain_args})
if("-DENABLE_HTTPLIB:BOOL=OFF" IN_LIST studio_args)
  message(FATAL_ERROR "Studio blocks require the httplib CMake package even without Control Plane or tests")
endif()

if(PkgConfig_FOUND)
  gr4_dependency_package_args(base_args "${lookup_prefix}" "${base_modules}" ${toolchain_args})
  if(NOT "-DENABLE_HTTPLIB:BOOL=OFF" IN_LIST base_args)
    message(FATAL_ERROR "Core and blocks without tests should accept cpp-httplib.pc")
  endif()
  list(APPEND GR4_EXTRA_CMAKE_ARGS "-DENABLE_TESTING:BOOL=ON")
  gr4_dependency_package_args(test_args "${lookup_prefix}" "${base_modules}" ${toolchain_args})
  if("-DENABLE_HTTPLIB:BOOL=OFF" IN_LIST test_args)
    message(FATAL_ERROR "Native core/blocks tests also require the httplib CMake package")
  endif()
endif()

# Confirm that both consumers accept compatible package configs.
set(config_prefix "${CMAKE_CURRENT_BINARY_DIR}/config-fixture")
set(boost_config_dir "${config_prefix}/lib/cmake/Boost")
set(httplib_config_dir "${config_prefix}/lib/cmake/httplib")
file(MAKE_DIRECTORY "${boost_config_dir}" "${httplib_config_dir}")
file(WRITE "${boost_config_dir}/BoostConfig.cmake"
  "add_library(Boost::headers INTERFACE IMPORTED)\n"
  "set_target_properties(Boost::headers PROPERTIES INTERFACE_INCLUDE_DIRECTORIES \"${boost_include_dir}\")\n")
file(WRITE "${httplib_config_dir}/httplibConfig.cmake" [=[
  add_library(httplib::httplib INTERFACE IMPORTED)
]=])
set(GR4_EXTRA_CMAKE_ARGS
  "-DCMAKE_FIND_ROOT_PATH:PATH=${config_prefix}"
  "-DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE:STRING=ONLY")
gr4_dependency_package_args(config_args "${config_prefix}" "gnuradio4-control-plane" ${toolchain_args})
if(NOT "-DENABLE_BOOST:BOOL=OFF" IN_LIST config_args OR NOT "-DENABLE_HTTPLIB:BOOL=OFF" IN_LIST config_args)
  message(FATAL_ERROR "Control Plane should reuse compatible Boost and httplib CMake packages")
endif()
gr4_dependency_package_args(studio_config_args "${config_prefix}" "gnuradio4-studio-blocks" ${toolchain_args})
if(NOT "-DENABLE_HTTPLIB:BOOL=OFF" IN_LIST studio_config_args)
  message(FATAL_ERROR "Studio blocks should reuse a compatible httplib CMake package")
endif()
