# cmake/deps_tls.cmake - FetchContent for the HTTPS client of on-demand acquisition (docs/pipeline/acquisition.md).
# The fetcher reaches remote sources (Mapterhorn, Geofabrik) over https; plain http (cpp-httplib, deps_http.cmake)
# stays for the local fixtures. TLS is libcurl with a native or pinned backend, never a bundled OpenSSL:
#
# | Dependency | Pin                                                        | Licence    | Target              | Used by            |
# |------------|------------------------------------------------------------|------------|---------------------|--------------------|
# | libcurl    | curl-8_23_0 (commit 4c24dd7ba7244e0206d91a72fe414823add8a034) | curl (MIT-like) | g2m_dep_curl   | g2m_http (PRIVATE) |
# | mbedTLS    | mbedtls-3.6.8 (commit 82e69999f91126589a28b70dd75b69fbcabe2711) | Apache-2.0 OR GPL-2.0+ | (curl's backend, non-Windows only) | libcurl |
#
# Windows uses Schannel (the system TLS stack and certificate store: nothing to ship or update); everywhere else
# curl links the pinned mbedTLS and reads the CA bundle named by the `tls_ca_bundle_path` key of limits.json.
# HTTP and HTTPS only: every other curl protocol, compression library, IDN, PSL and HTTP/2 stack is off.
# Certificate and host verification are never switched off (fail closed).
include(FetchContent)

set(BUILD_CURL_EXE OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(BUILD_STATIC_LIBS ON CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(BUILD_LIBCURL_DOCS OFF CACHE BOOL "" FORCE)
set(BUILD_MISC_DOCS OFF CACHE BOOL "" FORCE)
set(ENABLE_CURL_MANUAL OFF CACHE BOOL "" FORCE)
set(CURL_ENABLE_EXPORT_TARGET OFF CACHE BOOL "" FORCE)
set(HTTP_ONLY ON CACHE BOOL "" FORCE)
set(CURL_USE_OPENSSL OFF CACHE BOOL "" FORCE)
set(CURL_USE_LIBPSL OFF CACHE BOOL "" FORCE)
set(CURL_USE_LIBSSH2 OFF CACHE BOOL "" FORCE)
set(CURL_USE_LIBSSH OFF CACHE BOOL "" FORCE)
set(CURL_ZLIB OFF CACHE STRING "" FORCE)
set(CURL_BROTLI OFF CACHE STRING "" FORCE)
set(CURL_ZSTD OFF CACHE STRING "" FORCE)
set(USE_NGHTTP2 OFF CACHE BOOL "" FORCE)
set(USE_LIBIDN2 OFF CACHE BOOL "" FORCE)
set(CURL_DISABLE_LDAP ON CACHE BOOL "" FORCE)
set(CURL_DISABLE_INSTALL ON CACHE BOOL "" FORCE)

if(WIN32)
  set(CURL_USE_SCHANNEL ON CACHE BOOL "" FORCE)
  set(CURL_USE_MBEDTLS OFF CACHE BOOL "" FORCE)
else()
  FetchContent_Declare(
    g2m_mbedtls
    GIT_REPOSITORY https://github.com/Mbed-TLS/mbedtls.git
    GIT_TAG        82e69999f91126589a28b70dd75b69fbcabe2711 # mbedtls-3.6.8
    GIT_SUBMODULES framework   # mbedTLS 3.6 generates its configuration with scripts from this submodule (pinned by the commit)
    GIT_SUBMODULES_RECURSE OFF
  )
  set(ENABLE_PROGRAMS OFF CACHE BOOL "" FORCE)
  set(ENABLE_TESTING OFF CACHE BOOL "" FORCE)
  set(USE_SHARED_MBEDTLS_LIBRARY OFF CACHE BOOL "" FORCE)
  set(USE_STATIC_MBEDTLS_LIBRARY ON CACHE BOOL "" FORCE)
  set(MBEDTLS_FATAL_WARNINGS OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(g2m_mbedtls)
  # curl's FindMbedTLS looks for files; the libraries are targets of this very build, so name them directly.
  set(MBEDTLS_INCLUDE_DIR "${g2m_mbedtls_SOURCE_DIR}/include" CACHE PATH "" FORCE)
  set(MBEDTLS_LIBRARY mbedtls CACHE STRING "" FORCE)
  set(MBEDX509_LIBRARY mbedx509 CACHE STRING "" FORCE)
  set(MBEDCRYPTO_LIBRARY mbedcrypto CACHE STRING "" FORCE)
  set(CURL_USE_MBEDTLS ON CACHE BOOL "" FORCE)
  set(CURL_USE_SCHANNEL OFF CACHE BOOL "" FORCE)
endif()

FetchContent_Declare(
  g2m_curl
  GIT_REPOSITORY https://github.com/curl/curl.git
  GIT_TAG        4c24dd7ba7244e0206d91a72fe414823add8a034 # curl-8_23_0
)
FetchContent_MakeAvailable(g2m_curl)

add_library(g2m_dep_curl INTERFACE)
target_link_libraries(g2m_dep_curl INTERFACE libcurl_static)
target_compile_definitions(g2m_dep_curl INTERFACE CURL_STATICLIB)
