# cmake/deps_webp.cmake - FetchContent for libwebp, the WebP decoder of on-demand Mapterhorn acquisition
# (owner approved 2026-11-24, Q7). Mapterhorn tiles are lossless WebP carrying Terrarium-encoded heights.
#
# | Dependency | Pin                                                       | Licence      | Target | Used by                 |
# |------------|-----------------------------------------------------------|--------------|--------|-------------------------|
# | libwebp    | v1.6.0 (commit 4fa21912338357f89e4fd51cf2368325b59e9bd9)  | BSD-3-Clause | webp   | g2m_acquire (PRIVATE; the encoder half only in tests) |
#
# Static, library only: no command line tools, no mux/demux, no animation, no examples.
include(FetchContent)
set(WEBP_BUILD_ANIM_UTILS OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_CWEBP OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_DWEBP OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_GIF2WEBP OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_IMG2WEBP OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_VWEBP OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_WEBPINFO OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_WEBPMUX OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_EXTRAS OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_LIBWEBPMUX OFF CACHE BOOL "" FORCE)
set(WEBP_BUILD_FUZZTEST OFF CACHE BOOL "" FORCE)
set(WEBP_USE_THREAD OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
  g2m_libwebp
  GIT_REPOSITORY https://github.com/webmproject/libwebp.git
  GIT_TAG        4fa21912338357f89e4fd51cf2368325b59e9bd9 # v1.6.0
)
FetchContent_MakeAvailable(g2m_libwebp)
