cmake_minimum_required(VERSION 3.27)
project(gr4-system-packages LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(installed_packages "")

# Probe the package names, minimum versions and targets that the first-party
# projects actually use. The source checkouts may not exist at this point.
find_package(magic_enum 0.9.3 CONFIG QUIET)
if(magic_enum_FOUND AND TARGET magic_enum::magic_enum)
  list(APPEND installed_packages MAGIC_ENUM)
endif()

# vir-simd has no CMake version file. Check its header version and the SIMD
# facilities used by GR4; older unpatched releases also lack these on MSVC.
find_package(vir-simd CONFIG QUIET)
if(vir-simd_FOUND AND TARGET vir-simd::vir-simd)
  include(CheckCXXSourceCompiles)
  set(CMAKE_REQUIRED_LIBRARIES vir-simd::vir-simd)
  check_cxx_source_compiles([=[
    #include <vir/simd.h>
    #include <vir/simdize.h>
    #include <vir/simd_permute.h>
    static_assert(VIR_SIMD_VERSION >= 0x000404);
    int main() {
      vir::constexpr_wrapper<1> constant{};
      vir::simdize<float, 4> value(1.f);
      (void)constant;
      (void)vir::simd_permute(value, [](int i) { return i; });
    }
  ]=] GR4_SYSTEM_VIR_SIMD_USABLE)
  unset(CMAKE_REQUIRED_LIBRARIES)
  if(GR4_SYSTEM_VIR_SIMD_USABLE)
    list(APPEND installed_packages VIR_SIMD)
  endif()
endif()

find_package(ut 2.3.1 CONFIG QUIET)
if(ut_FOUND AND TARGET Boost::ut)
  list(APPEND installed_packages BOOST_UT)
endif()

find_package(PkgConfig QUIET)
find_package(httplib CONFIG QUIET)
if(httplib_FOUND AND TARGET httplib::httplib
   AND (NOT httplib_VERSION OR httplib_VERSION VERSION_GREATER_EQUAL 0.18.1))
  list(APPEND installed_packages HTTPLIB)
elseif(NOT httplib_FOUND AND NOT GR4_HTTPLIB_REQUIRES_CONFIG AND PkgConfig_FOUND)
  # Studio blocks still accept cpp-httplib through pkg-config.
  pkg_check_modules(GR4_SYSTEM_HTTP QUIET cpp-httplib>=0.18.1)
  if(GR4_SYSTEM_HTTP_FOUND)
    list(APPEND installed_packages HTTPLIB)
  endif()
endif()

find_package(SoapySDR 0.8 CONFIG QUIET)
if(SoapySDR_FOUND AND TARGET SoapySDR)
  list(APPEND installed_packages SOAPY_SDR)
endif()

# cppzmq's config requires ZeroMQ, even for a QUIET lookup. Check the same
# config/pkg-config alternatives first; a source-built cppzmq can also use
# this installed libzmq if its own package is unavailable.
find_package(ZeroMQ CONFIG QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(GR4_SYSTEM_ZMQ QUIET libzmq)
endif()
if(ZeroMQ_FOUND OR GR4_SYSTEM_ZMQ_FOUND)
  list(APPEND installed_packages LIBZMQ)
  find_package(cppzmq 4.7 CONFIG QUIET)
  if(cppzmq_FOUND AND TARGET cppzmq)
    list(APPEND installed_packages CPPZMQ)
  endif()
endif()

# Blocks' Findlibsoundio accepts a CMake config, then pkg-config or a plain
# header/library search (without a version when the library supplies none).
find_package(libsoundio 2.0 CONFIG QUIET)
if(libsoundio_FOUND AND TARGET libsoundio::libsoundio)
  list(APPEND installed_packages LIBSOUNDIO)
elseif(NOT libsoundio_CONSIDERED_CONFIGS)
  if(PkgConfig_FOUND)
    pkg_check_modules(GR4_SYSTEM_SOUNDIO QUIET libsoundio)
  endif()
  find_path(GR4_SYSTEM_SOUNDIO_INCLUDE NAMES soundio/soundio.h HINTS ${GR4_SYSTEM_SOUNDIO_INCLUDE_DIRS})
  find_library(GR4_SYSTEM_SOUNDIO_LIBRARY NAMES soundio HINTS ${GR4_SYSTEM_SOUNDIO_LIBRARY_DIRS})
  if(GR4_SYSTEM_SOUNDIO_INCLUDE AND GR4_SYSTEM_SOUNDIO_LIBRARY
     AND (NOT GR4_SYSTEM_SOUNDIO_VERSION OR GR4_SYSTEM_SOUNDIO_VERSION VERSION_GREATER_EQUAL 2.0))
    list(APPEND installed_packages LIBSOUNDIO)
  endif()
endif()

find_package(nlohmann_json CONFIG QUIET)
if(nlohmann_json_FOUND AND TARGET nlohmann_json::nlohmann_json)
  list(APPEND installed_packages NLOHMANN_JSON)
endif()

find_package(Boost CONFIG QUIET)
if(Boost_FOUND AND TARGET Boost::headers)
  get_target_property(boost_include_dirs Boost::headers INTERFACE_INCLUDE_DIRECTORIES)
  find_path(GR4_SYSTEM_BOOST_ASIO NAMES boost/asio.hpp PATHS ${Boost_INCLUDE_DIRS} ${boost_include_dirs} NO_DEFAULT_PATH)
  find_path(GR4_SYSTEM_BOOST_BEAST NAMES boost/beast.hpp PATHS ${Boost_INCLUDE_DIRS} ${boost_include_dirs} NO_DEFAULT_PATH)
  if(GR4_SYSTEM_BOOST_ASIO AND GR4_SYSTEM_BOOST_BEAST)
    list(APPEND installed_packages BOOST)
  endif()
endif()

find_package(ZLIB QUIET)
if(ZLIB_FOUND AND TARGET ZLIB::ZLIB)
  list(APPEND installed_packages ZLIB)
endif()

find_package(GTest CONFIG QUIET)
if(GTest_FOUND AND TARGET GTest::gtest_main)
  list(APPEND installed_packages GTEST)
endif()

find_package(OpenSSL QUIET COMPONENTS Crypto)
if(OpenSSL_FOUND AND TARGET OpenSSL::Crypto)
  list(APPEND installed_packages OPENSSL)
endif()

file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/installed-packages.txt" "${installed_packages}")
