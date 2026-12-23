# gr-deps owns the actual dependency builds. The workspace chooses which
# installed packages can satisfy them before those builds are configured.
function(gr4_dependency_package_args output prefix_path selected_modules)
  set(packages MAGIC_ENUM VIR_SIMD BOOST_UT HTTPLIB SOAPY_SDR LIBZMQ CPPZMQ
               LIBSOUNDIO NLOHMANN_JSON BOOST ZLIB GTEST OPENSSL)
  set(installed_packages "")

  if(PREFER_SYSTEM_PACKAGES)
    # Use a separate C++ project so find_package can locate multiarch libraries
    # and check imported targets without changing the language-free superbuild.
    # A fresh probe also picks up packages installed since the last configure.
    set(probe_source "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/SystemPackages")
    set(probe_binary "${CMAKE_BINARY_DIR}/system-packages")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${probe_source}/CMakeLists.txt")

    set(generator_args -G "${CMAKE_GENERATOR}")
    if(CMAKE_GENERATOR_PLATFORM)
      list(APPEND generator_args -A "${CMAKE_GENERATOR_PLATFORM}")
    endif()
    if(CMAKE_GENERATOR_TOOLSET)
      list(APPEND generator_args -T "${CMAKE_GENERATOR_TOOLSET}")
    endif()

    # Control Plane and native Studio blocks require the httplib CMake
    # package even without tests. For core and blocks, match gr4_add_project's
    # testing defaults and argument precedence.
    set(httplib_requires_config OFF)
    if("gnuradio4-control-plane" IN_LIST selected_modules OR
       "gnuradio4-studio-blocks" IN_LIST selected_modules)
      set(httplib_requires_config ON)
    endif()
    foreach(module gnuradio4-core gnuradio4-blocks)
      if(NOT module IN_LIST selected_modules)
        continue()
      endif()
      _gr4_get_module_property(module_tests "${module}" TESTS)
      _gr4_get_module_property(module_args "${module}" CMAKE_ARGS)
      _gr4_get_module_property(args_variable "${module}" CMAKE_ARGS_VARIABLE)
      set(child_testing OFF)
      if(module_tests AND GR4_BUILD_TESTING)
        set(child_testing ON)
      endif()
      foreach(argument IN LISTS GR4_EXTRA_CMAKE_ARGS module_args ${args_variable})
        if(argument MATCHES "^-DENABLE_TESTING(:[^=]+)?=(.*)$")
          set(child_testing "${CMAKE_MATCH_2}")
        endif()
      endforeach()
      if(child_testing)
        set(httplib_requires_config ON)
      endif()
    endforeach()

    execute_process(
      COMMAND "${CMAKE_COMMAND}" --fresh -S "${probe_source}" -B "${probe_binary}"
        ${generator_args}
        "-DCMAKE_INSTALL_PREFIX:PATH=${CMAKE_INSTALL_PREFIX}"
        "-DCMAKE_PREFIX_PATH:STRING=${prefix_path}"
        "-DCMAKE_BUILD_TYPE:STRING=${CMAKE_BUILD_TYPE}"
        ${ARGN} ${GR4_EXTRA_CMAKE_ARGS}
        "-DGR4_HTTPLIB_REQUIRES_CONFIG:BOOL=${httplib_requires_config}"
      RESULT_VARIABLE result
      OUTPUT_VARIABLE probe_output
      ERROR_VARIABLE probe_error)
    if(result EQUAL 0)
      file(READ "${probe_binary}/installed-packages.txt" installed_packages)
      message(STATUS "Compatible installed dependency packages: ${installed_packages}")
    else()
      message(WARNING "System package discovery failed; using source dependencies.\n${probe_output}${probe_error}")
    endif()
  endif()

  set(args "")
  foreach(package IN LISTS packages)
    # Remove last configure's derived selection so missing packages and
    # source-only builds return to gr-deps' group defaults. Explicit arguments
    # in GR4_DEPS_CMAKE_ARGS are appended after these defaults. Mark an
    # explicitly supplied value as such (the gr-deps selection logic ignores
    # this marker when ENABLE_<package> is absent).
    list(APPEND args "-UENABLE_${package}"
                     "-D_GR_DEPS_ENABLE_${package}_USER_SET:INTERNAL=ON")
    if(package IN_LIST installed_packages)
      list(APPEND args "-DENABLE_${package}:BOOL=OFF")
    elseif(package STREQUAL "BOOST_UT")
      # Blocks examples and the exported benchmark harness use Boost.UT even
      # with tests disabled.
      list(APPEND args "-DENABLE_BOOST_UT:BOOL=ON")
    endif()
  endforeach()
  set("${output}" "${args}" PARENT_SCOPE)
endfunction()
