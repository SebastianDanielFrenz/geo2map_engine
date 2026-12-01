// tests/support/test_tmp.cpp - see test_tmp.h.
#include "test_tmp.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <system_error>
#include <thread>

#ifdef _WIN32
#include <process.h>
#define G2M_GETPID _getpid
#else
#include <unistd.h>
#define G2M_GETPID getpid
#endif

namespace g2m_test {
namespace {

std::atomic<int> g_leftovers{0};

std::filesystem::path base_dir() {
#ifdef _WIN32
    char* e = nullptr;
    std::size_t n = 0;
    if (_dupenv_s(&e, &n, "G2M_TEST_TMP") == 0 && e) {
        const std::filesystem::path p(e);
        std::free(e);
        if (!p.empty()) return p;
    }
#else
    if (const char* e = std::getenv("G2M_TEST_TMP"); e && *e) return std::filesystem::path(e);
#endif
#ifdef G2M_TEST_TMP_DEFAULT
    return std::filesystem::path(G2M_TEST_TMP_DEFAULT);
#else
    return std::filesystem::temp_directory_path();
#endif
}

std::mutex g_mu;
std::filesystem::path g_root;

} // namespace

const std::filesystem::path& temp_root() {
    std::lock_guard lock(g_mu);
    if (g_root.empty()) {
        const auto now = static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
        g_root = base_dir() / ("g2m_run_" + std::to_string(G2M_GETPID()) + "_" + std::to_string(now));
        std::filesystem::create_directories(g_root);
        std::atexit([] { cleanup_temp_root(); });
    }
    return g_root;
}

std::filesystem::path fresh_path(const std::string& tag) {
    static std::atomic<std::uint64_t> counter{0};
    return temp_root() / ("g2m_" + tag + "_" + std::to_string(counter.fetch_add(1)));
}

bool remove_tree(const std::filesystem::path& p) {
    std::error_code ec;
    for (int attempt = 0; attempt < 40; ++attempt) {
        std::filesystem::remove_all(p, ec);
        if (!std::filesystem::exists(p, ec)) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::fprintf(stderr, "g2m_test: could not remove temp directory %s (a handle is still open?)\n", p.string().c_str());
    g_leftovers.fetch_add(1);
    return false;
}

int leftover_count() { return g_leftovers.load(); }

void cleanup_temp_root() {
    std::filesystem::path root;
    {
        std::lock_guard lock(g_mu);
        root = g_root;
        g_root.clear();
    }
    if (!root.empty()) remove_tree(root);
}

} // namespace g2m_test
