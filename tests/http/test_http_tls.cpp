// HTTPS in the fetcher (docs/pipeline/acquisition.md "HTTPS (TLS) in the fetcher"): certificate verification fails
// closed. A local TLS server with a self-signed, test-only certificate (tools/tls_fixture_server.py, run with Python)
// stands in for a remote source; nothing leaves 127.0.0.1. Skips with a message when no Python is on the path.

#include "g2m/http/http_fetcher.h"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>

using namespace g2m;

namespace {

std::string python_exe() {
#ifdef _WIN32
    char* env = nullptr;
    std::size_t n = 0;
    std::string out = "python";
    if (_dupenv_s(&env, &n, "G2M_TEST_PYTHON") == 0 && env && *env) out = env;
    std::free(env);
    return out;
#else
    const char* env = std::getenv("G2M_TEST_PYTHON");
    return env && *env ? env : "python3";
#endif
}

int run_command(const std::string& cmd) {
#ifdef _WIN32
    return std::system(("\"" + cmd + "\"").c_str());   // cmd /c strips one outer pair of quotes
#else
    return std::system(cmd.c_str());
#endif
}

bool python_available() {
#ifdef _WIN32
    const std::string null_dev = " >NUL 2>&1";
#else
    const std::string null_dev = " >/dev/null 2>&1";
#endif
    return run_command("\"" + python_exe() + "\" -c \"import ssl\"" + null_dev) == 0;
}

struct TlsServer {
    std::thread thread;
    int port = 0;
    std::filesystem::path port_file;

    TlsServer(int max_connections, const std::string& tag, const std::string& leaf = "test_server") {
        const std::filesystem::path src = G2M_SOURCE_DIR;
        port_file = std::filesystem::temp_directory_path() / ("g2m_tls_port_" + tag + ".txt");
        std::filesystem::remove(port_file);
        const std::string cmd = "\"" + python_exe() + "\" \"" + (src / "tools" / "tls_fixture_server.py").string() + "\" \"" +
                                (src / "testdata" / "tls" / (leaf + "_cert.pem")).string() + "\" \"" +
                                (src / "testdata" / "tls" / (leaf + "_key.pem")).string() + "\" \"" + port_file.string() + "\" " +
                                std::to_string(max_connections);
        thread = std::thread([cmd] { (void)run_command(cmd); });
        for (int i = 0; i < 200 && port == 0; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            std::ifstream f(port_file);
            int p = 0;
            if (f >> p) port = p;
        }
    }
    ~TlsServer() {
        if (thread.joinable()) thread.join();   // the server exits after its connection budget; a 20 s accept timeout backs it up
        std::error_code ec;
        std::filesystem::remove(port_file, ec);
    }
    std::string url() const { return "https://localhost:" + std::to_string(port) + "/x"; }
};

std::string cert_path() { return (std::filesystem::path(G2M_SOURCE_DIR) / "testdata" / "tls" / "test_server_cert.pem").string(); }

std::unique_ptr<IFetcher> make(const std::string& ca) {
    http::HttpFetcherConfig c;
    c.tls_ca_bundle_path = ca;
    c.default_timeout_s = 10;
    auto f = http::make_http_fetcher(c);
    REQUIRE(f.ok());
    return std::move(*f);
}

} // namespace

TEST_CASE("https: an untrusted certificate is refused; naming it as the CA accepts it; a wrong bundle refuses again", "[http][tls]") {
    if (!python_available()) {
        WARN("python with ssl not found (set G2M_TEST_PYTHON): TLS fixture test skipped");
        return;
    }
    // three connections: default trust (refused), explicit CA (served), unrelated bundle (refused)
    TlsServer server(3, "main");
    REQUIRE(server.port > 0);

#ifdef _WIN32
    {   // Windows: the system store does not know the self-signed certificate
        auto f = make("");
        const auto r = f->fetch(FetchRequest{server.url()});
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().message.find("TLS verification failed") != std::string::npos);
    }
#else
    {   // elsewhere an empty bundle means the system bundle, which does not know it either
        auto f = make("");
        const auto r = f->fetch(FetchRequest{server.url()});
        REQUIRE_FALSE(r.ok());
    }
#endif
    {
        auto f = make(cert_path());
        FetchRequest req(server.url());
        const auto r = f->fetch(req);
        REQUIRE(r.ok());
        CHECK(r->http_status == 200);
        CHECK(std::string(r->body.begin(), r->body.end()) == "hello over tls\n");
        CHECK(r->etag == "\"tls-1\"");
        CHECK(r->content_length == 15);
    }
    {
        // a bundle that exists but is not this server's certificate: refused
        const auto other = std::filesystem::temp_directory_path() / "g2m_tls_other_ca.pem";
        {
            std::ofstream o(other);
            o << "-----BEGIN CERTIFICATE-----\nMIIBszCCAVmgAwIBAgIUZ3JhbmRvbWNlcnRpZmljYXRlMAoGCCqGSM49BAMCMBEx\n-----END CERTIFICATE-----\n";
        }
        auto f = make(other.string());
        const auto r = f->fetch(FetchRequest{server.url()});
        REQUIRE_FALSE(r.ok());
        std::filesystem::remove(other);
    }
}

TEST_CASE("https: a missing CA bundle is an error, never a skipped verification", "[http][tls]") {
    auto f = make("S:/does/not/exist/ca.pem");
    const auto r = f->fetch(FetchRequest{"https://localhost:1/x"});
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().code == ErrorCode::InvalidArgument);
    CHECK(r.error().message.find("refusing to skip verification") != std::string::npos);
}

// Host verification: the leaf certificates are signed by the test CA (test_server_cert.pem, trusted below). The one that
// names only "wrong.test" must be refused for https://localhost; the one that names localhost is the positive control.
// Sabotage: giving leaf_wrong_cert.pem the SAN DNS:localhost makes the first case fail. (A host given as an IP literal is
// not used: Schannel's IP-SAN handling is its own matter and the chain, not the name, failed there.)
TEST_CASE("https: a CA-signed certificate for another host name is refused", "[http][tls]") {
    if (!python_available()) {
        WARN("python with ssl not found (set G2M_TEST_PYTHON): TLS fixture test skipped");
        return;
    }
    {
        TlsServer server(1, "wrong", "leaf_wrong");
        REQUIRE(server.port > 0);
        auto f = make(cert_path());
        const auto r = f->fetch(FetchRequest{"https://localhost:" + std::to_string(server.port) + "/x"});
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().message.find("TLS verification failed") != std::string::npos);
    }
    {
        TlsServer server(1, "good", "leaf_good");
        REQUIRE(server.port > 0);
        auto f = make(cert_path());
        const auto r = f->fetch(FetchRequest{"https://localhost:" + std::to_string(server.port) + "/x"});
                REQUIRE(r.ok());
        CHECK(r->http_status == 200);
    }
}
