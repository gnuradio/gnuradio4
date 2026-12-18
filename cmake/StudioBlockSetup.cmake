include("${CMAKE_CURRENT_LIST_DIR}/EnableTesting.cmake")

# Studio's block project links the core SDK through pkg-config. The SDK's
# .pc file does not carry the include directories of externally installed
# header-only dependencies. Use the CMake package to supply their usage
# requirements when they live outside the workspace prefix.
find_package(gnuradio4 CONFIG REQUIRED)
foreach(dependency magic_enum::magic_enum vir-simd::vir-simd)
  if(TARGET "${dependency}")
    link_libraries("${dependency}")
  endif()
endforeach()
