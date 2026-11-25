# g2m_acquire_smoke: the manual, opt-in live smoke run of the Mapterhorn acquirer (never a CTest test, never run by CI).
# It talks to a real source through the fetcher, under a hard byte cap and a request rate limit. Added from the top-level
# CMakeLists.txt only with G2M_BUILD_APPS and G2M_BUILD_HTTP (it needs g2m_http and g2m_acquire).
add_executable(g2m_acquire_smoke main.cpp)
target_link_libraries(g2m_acquire_smoke PRIVATE g2m_acquire g2m_import g2m_http g2m_layers g2m_server g2m_dep_json g2m_warnings g2m_options)
