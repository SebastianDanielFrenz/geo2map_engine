# g2m_batch_bench: the manual batch-size measurement (never a CTest test, never run by CI; Windows only - it spawns g2m_server and
# reads its peak working set). See the file header of main.cpp and docs/pipeline/acquisition.md "Batch size measurement".
add_executable(g2m_batch_bench main.cpp)
target_link_libraries(g2m_batch_bench PRIVATE g2m_import g2m_http g2m_server g2m_dep_httplib g2m_warnings g2m_options)
add_dependencies(g2m_batch_bench g2m_server_app)
