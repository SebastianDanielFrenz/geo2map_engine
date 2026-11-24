# g2m_acquire (on-demand acquisition, docs/pipeline/acquisition.md): the PMTiles v3 reader over byte ranges and the
# IFetcher-backed range source. gzip comes from libdeflate (PRIVATE, declared in cmake/deps_decoders.cmake); no
# third-party type appears in include/g2m/acquire.
add_library(g2m_acquire STATIC
  pmtiles.cpp
  range_source.cpp
  webp_decode.cpp
  mapterhorn.cpp
  glo30_acquirer.cpp
  md5.cpp
  osm_acquirer.cpp
  raw_acquirers.cpp
)
target_include_directories(g2m_acquire PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(g2m_acquire
  PUBLIC  g2m_server g2m_decode
  PRIVATE g2m_import libdeflate::libdeflate_static webp g2m_dep_json g2m_warnings g2m_options
)
