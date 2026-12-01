// tests/support/test_tmp.h - the ONE place tests get temporary directories from (item N, docs/pipeline/testing.md).
//
//   temp_root()        per-process directory <base>/g2m_run_<pid>_<time>, created on first use. <base> = env G2M_TEST_TMP,
//                      else the build tree's own test_tmp (compile definition G2M_TEST_TMP_DEFAULT), else the system temp
//                      dir. Removed again when the test process ends (Catch listener in catch_main.cpp + atexit), pass or
//                      fail, so nothing a test forgot to clean up outlives the run (a hard crash can still leave it).
//   fresh_path(tag)    a unique, NOT yet created path under temp_root().
//   ScopedTempDir      creates a unique directory, removes it on scope exit (also when a REQUIRE throws). Windows keeps a
//                      directory undeletable while any handle is open: removal retries briefly, and a directory that stays
//                      is reported on stderr and counted (leftover_count()) instead of being ignored - close stores and
//                      servers BEFORE the ScopedTempDir goes out of scope (declare it first, so it is destroyed last).
#pragma once

#include <filesystem>
#include <string>

namespace g2m_test {

const std::filesystem::path& temp_root();
std::filesystem::path fresh_path(const std::string& tag);

// Removes `p` recursively, retrying for up to ~2 s; true when it is gone. A failure is printed to stderr.
bool remove_tree(const std::filesystem::path& p);
// Number of directories remove_tree could not delete in this process.
int leftover_count();
// Removes temp_root() (called at process end; safe to call twice).
void cleanup_temp_root();

class ScopedTempDir {
public:
    explicit ScopedTempDir(const std::string& tag) : path_(fresh_path(tag)) { std::filesystem::create_directories(path_); }
    ~ScopedTempDir() { remove_tree(path_); }
    ScopedTempDir(const ScopedTempDir&) = delete;
    ScopedTempDir& operator=(const ScopedTempDir&) = delete;
    const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

} // namespace g2m_test
