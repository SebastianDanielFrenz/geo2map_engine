// src/http/curl_fetch.cpp - see curl_fetch.h.

#include "curl_fetch.h"

#include <curl/curl.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <mutex>

namespace g2m::http {
namespace {

void ensure_curl_global() {
    static std::once_flag once;
    std::call_once(once, [] { curl_global_init(CURL_GLOBAL_DEFAULT); });
}

struct Sink {
    RawResponse* out = nullptr;
    std::uint64_t max_body = 0;
    bool over_cap = false;
};

std::size_t on_body(char* data, std::size_t size, std::size_t nmemb, void* user) {
    auto* s = static_cast<Sink*>(user);
    const std::size_t n = size * nmemb;
    if (s->max_body && s->out->body.size() + n > s->max_body) {
        s->over_cap = true;
        return 0;   // aborts the transfer with CURLE_WRITE_ERROR
    }
    s->out->body.insert(s->out->body.end(), reinterpret_cast<std::uint8_t*>(data), reinterpret_cast<std::uint8_t*>(data) + n);
    return n;
}

std::size_t on_header(char* data, std::size_t size, std::size_t nmemb, void* user) {
    auto* out = static_cast<RawResponse*>(user);
    const std::size_t n = size * nmemb;
    std::string line(data, n);
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
    if (line.rfind("HTTP/", 0) == 0) {   // a new status line (also after a 100-continue): start over
        out->headers.clear();
        return n;
    }
    const auto colon = line.find(':');
    if (colon == std::string::npos || colon == 0) return n;
    std::string name = line.substr(0, colon);
    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    std::size_t v = colon + 1;
    while (v < line.size() && (line[v] == ' ' || line[v] == '\t')) ++v;
    out->headers[name] = line.substr(v);
    return n;
}

bool starts_with_https(const std::string& u) {
    static const char p[] = "https://";
    if (u.size() < sizeof p - 1) return false;
    for (std::size_t i = 0; i < sizeof p - 1; ++i)
        if (std::tolower(static_cast<unsigned char>(u[i])) != p[i]) return false;
    return true;
}

} // namespace

Result<RawResponse> curl_https_get(const CurlGetParams& p) {
    if (!starts_with_https(p.url)) return make_error(ErrorCode::InvalidArgument, "fetch url '" + p.url + "': not https://");
    std::string ca_bundle = p.ca_bundle_path;
#ifndef _WIN32
    if (ca_bundle.empty()) ca_bundle = "/etc/ssl/certs/ca-certificates.crt";   // mbedTLS has no system store
#endif
    if (!ca_bundle.empty()) {
        std::error_code ec;
        if (!std::filesystem::is_regular_file(std::filesystem::path(std::u8string(ca_bundle.begin(), ca_bundle.end())), ec))
            return make_error(ErrorCode::InvalidArgument,
                              "https fetch: CA bundle '" + ca_bundle + "' does not exist (limits.json tls_ca_bundle_path); refusing to skip verification");
    }
    ensure_curl_global();
    CURL* h = curl_easy_init();
    if (!h) return make_error(ErrorCode::Io, "https fetch: curl_easy_init failed");
    struct Guard {
        CURL* h;
        curl_slist* list = nullptr;
        ~Guard() {
            if (list) curl_slist_free_all(list);
            curl_easy_cleanup(h);
        }
    } guard{h};

    RawResponse out;
    Sink sink{&out, p.max_body_bytes, false};
    for (const auto& line : p.headers) guard.list = curl_slist_append(guard.list, line.c_str());
    curl_easy_setopt(h, CURLOPT_URL, p.url.c_str());
    curl_easy_setopt(h, CURLOPT_PROTOCOLS_STR, "https");
    curl_easy_setopt(h, CURLOPT_REDIR_PROTOCOLS_STR, "https");
    curl_easy_setopt(h, CURLOPT_FOLLOWLOCATION, 0L);
    curl_easy_setopt(h, CURLOPT_SSL_VERIFYPEER, 1L);
    curl_easy_setopt(h, CURLOPT_SSL_VERIFYHOST, 2L);
    // Schannel: a chain with no revocation information (no CRL/OCSP URL, as in the test CA) or an unreachable responder
    // is "unknown", not "revoked"; best effort accepts only that. A revoked certificate is still refused.
    curl_easy_setopt(h, CURLOPT_SSL_OPTIONS, static_cast<long>(CURLSSLOPT_REVOKE_BEST_EFFORT));
    if (!ca_bundle.empty()) curl_easy_setopt(h, CURLOPT_CAINFO, ca_bundle.c_str());
    curl_easy_setopt(h, CURLOPT_NOSIGNAL, 1L);
    curl_easy_setopt(h, CURLOPT_USERAGENT, p.user_agent.c_str());
    curl_easy_setopt(h, CURLOPT_TIMEOUT, static_cast<long>(p.timeout_s));
    curl_easy_setopt(h, CURLOPT_CONNECTTIMEOUT, static_cast<long>(p.connect_timeout_s));
    curl_easy_setopt(h, CURLOPT_HTTPHEADER, guard.list);
    curl_easy_setopt(h, CURLOPT_WRITEFUNCTION, on_body);
    curl_easy_setopt(h, CURLOPT_WRITEDATA, &sink);
    curl_easy_setopt(h, CURLOPT_HEADERFUNCTION, on_header);
    curl_easy_setopt(h, CURLOPT_HEADERDATA, &out);

    const CURLcode rc = curl_easy_perform(h);
    if (sink.over_cap)
        return make_error(ErrorCode::LimitExceeded,
                          "fetch " + p.url + ": body is larger than " + std::to_string(p.max_body_bytes) + " bytes");
    if (rc != CURLE_OK) {
        const char* msg = curl_easy_strerror(rc);
        const bool tls = rc == CURLE_PEER_FAILED_VERIFICATION || rc == CURLE_SSL_CONNECT_ERROR || rc == CURLE_SSL_CACERT_BADFILE ||
                         rc == CURLE_SSL_CERTPROBLEM || rc == CURLE_SSL_CIPHER || rc == CURLE_SSL_ISSUER_ERROR ||
                         rc == CURLE_SSL_INVALIDCERTSTATUS || rc == CURLE_SSL_PINNEDPUBKEYNOTMATCH;
        return make_error(ErrorCode::Io, std::string("fetch ") + p.url + (tls ? ": TLS verification failed: " : ": ") + msg);
    }
    long status = 0;
    curl_easy_getinfo(h, CURLINFO_RESPONSE_CODE, &status);
    out.status = static_cast<int>(status);
    return out;
}

} // namespace g2m::http
