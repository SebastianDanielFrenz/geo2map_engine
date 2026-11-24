# g2m_acquire_tests: the PMTiles reader against committed fixture archives (testdata/pmtiles, produced and described
# by the Python reference reader via tools/pmtiles_fixture_gen.py), served from a local cpp-httplib server. Tags
# [acquire], [pmtiles]. No outside network.
add_executable(g2m_acquire_tests
  test_pmtiles.cpp
  test_mapterhorn.cpp
  test_osm_acquirer.cpp
  test_glo30_acquirer.cpp
)
target_link_libraries(g2m_acquire_tests PRIVATE
  g2m_acquire g2m_import webp g2m_http g2m_dep_httplib g2m_dep_json g2m_test_catch_main g2m_warnings g2m_options
)
target_include_directories(g2m_acquire_tests PRIVATE ${PROJECT_SOURCE_DIR}/tests/support)
target_compile_definitions(g2m_acquire_tests PRIVATE G2M_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
include(Catch)
catch_discover_tests(g2m_acquire_tests ADD_TAGS_AS_LABELS DISCOVERY_MODE PRE_TEST)
