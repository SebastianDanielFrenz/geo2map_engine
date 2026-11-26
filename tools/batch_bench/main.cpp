// g2m_batch_bench - how many tiles per batched request? (docs/pipeline/acquisition.md "Batch size measurement", vault G2M-038)
//
// NOT a test and NOT part of default CI (walltime): it builds a store from a local OSM index and times the sidecar over
// localhost. Windows only (it spawns g2m_server and reads its peak working set).
//
//   g2m_batch_bench build-store --pbf-index DIR --golden FILE --store DIR --scope S [--tiles 6000] [--seed 1] [--jobs 8]
//       Stage 2 of the OSM index (the Hessen index of `g2m_acquire_smoke --source osm-index`, offline) for a seeded random
//       subset of the golden keys, written as g2m.src.osm tiles into the source store DIR (scope S, pinned).
//   g2m_batch_bench run --server g2m_server.exe --store DIR --scope S --limits data/acquisition/limits.json --out DIR
//       [--keys 4096] [--seed 7] [--sizes 1,4,8,16,32,64,128,256] [--warm-repeats 3] [--layers terrain]
//       For each batch size a FRESH sidecar (its own process, so the peak RSS is that size's own) is started with
//       global.tile_batch_max_keys raised to 4096 in a private copy of the limits file (the data file is untouched), and the
//       same seeded set of --keys tile keys of g2m.src.osm is fetched through the batch endpoint by ONE client connection (one
//       request in flight): first run cold (server just started, SQLite/blob caches cold), then --warm-repeats warm runs, then
//       one run where every second key carries its matching ETag (answered not_modified). The client is the shipped codec
//       (g2m/http/batch_wire.h: batch_target + decode_batch_response) over cpp-httplib; there is no other batch client.
//   Output: <out>/batch_bench.csv and the same table on stdout.
#include "g2m/core/tile_key.h"
#include "g2m/http/batch_wire.h"
#include "g2m/import/osm_index.h"
#include "g2m/import/osm_index_tiles.h"
#include "g2m/import/sink.h"
#include "g2m/server/tile_store.h"

#include <httplib.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#if !defined(_WIN32)
#error "g2m_batch_bench is Windows-only"
#endif
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>

using namespace g2m;
namespace fs = std::filesystem;

namespace {

using Clock = std::chrono::steady_clock;
const std::string kLayer = "g2m.src.osm";

std::map<std::string, std::string> parse(int argc, char** argv, int from) {
    std::map<std::string, std::string> a;
    for (int i = from; i + 1 < argc; i += 2) a[std::string(argv[i]).substr(2)] = argv[i + 1];
    return a;
}

std::string text_of(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

std::vector<TileKey> golden_keys(const std::string& path) {
    std::vector<TileKey> keys;
    std::ifstream in(path);
    std::string line;
    while (std::getline(in, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
        if (line.size() < 18) continue;
        if (const auto k = TileKey::unpack(std::stoull(line.substr(0, 16), nullptr, 16))) keys.push_back(*k);
    }
    std::sort(keys.begin(), keys.end(), [](const TileKey& l, const TileKey& r) { return l.packed() < r.packed(); });
    return keys;
}

int build_store(std::map<std::string, std::string>& a) {
    for (const char* k : {"pbf-index", "golden", "store", "scope"})
        if (!a.count(k)) { std::fprintf(stderr, "build-store needs --%s\n", k); return 2; }
    auto keys = golden_keys(a["golden"]);
    std::mt19937_64 rng(std::stoull(a.count("seed") ? a["seed"] : "1"));
    std::shuffle(keys.begin(), keys.end(), rng);
    keys.resize(std::min<std::size_t>(keys.size(), std::stoull(a.count("tiles") ? a["tiles"] : "6000")));
    auto idx = import::OsmIndex::open(a["pbf-index"], false);
    if (!idx) { std::fprintf(stderr, "open index: %s\n", idx.error().message.c_str()); return 1; }
    TileStoreConfig sc;
    sc.dir = a["store"];
    sc.name = "tiles";
    auto store = TileStore::open(sc);
    if (!store) { std::fprintf(stderr, "open store: %s\n", store.error().message.c_str()); return 1; }
    import::StoreSink sink(**store, a["scope"], /*pin=*/true);
    import::OsmIndexImportOptions opt;
    opt.jobs = static_cast<unsigned>(std::stoi(a.count("jobs") ? a["jobs"] : "8"));
    const std::shared_ptr<const import::OsmIndex> ix[] = {*idx};
    const auto t0 = Clock::now();
    auto rep = import::import_osm_from_index(ix, keys, sink, opt);
    if (!rep) { std::fprintf(stderr, "import: %s\n", rep.error().message.c_str()); return 1; }
    std::printf("store: %llu tiles written, %llu empty, %.1f s\n", static_cast<unsigned long long>(rep->tiles_written),
                static_cast<unsigned long long>(rep->tiles_empty), std::chrono::duration<double>(Clock::now() - t0).count());
    return 0;
}

// ---- the sidecar as a child process ----------------------------------------------------------------------------------

struct Sidecar {
    HANDLE process = nullptr, out_read = nullptr, in_write = nullptr;
    int port = 0;
    std::string rid_hex;
    ~Sidecar() { stop(); }
    bool start(const std::string& exe, const std::vector<std::string>& args) {
        SECURITY_ATTRIBUTES sa{sizeof sa, nullptr, TRUE};
        HANDLE out_w = nullptr, in_r = nullptr;
        if (!CreatePipe(&out_read, &out_w, &sa, 0) || !CreatePipe(&in_r, &in_write, &sa, 0)) return false;
        SetHandleInformation(out_read, HANDLE_FLAG_INHERIT, 0);
        SetHandleInformation(in_write, HANDLE_FLAG_INHERIT, 0);
        STARTUPINFOA si{};
        si.cb = sizeof si;
        si.dwFlags = STARTF_USESTDHANDLES;
        si.hStdInput = in_r;
        si.hStdOutput = out_w;
        si.hStdError = GetStdHandle(STD_ERROR_HANDLE);
        std::string cmd = "\"" + exe + "\"";
        for (const auto& s : args) cmd += " \"" + s + "\"";
        PROCESS_INFORMATION pi{};
        std::vector<char> buf(cmd.begin(), cmd.end());
        buf.push_back('\0');
        const BOOL ok = CreateProcessA(nullptr, buf.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi);
        CloseHandle(out_w);
        CloseHandle(in_r);
        if (!ok) return false;
        CloseHandle(pi.hThread);
        process = pi.hProcess;
        std::string line;
        char c;
        DWORD n = 0;
        while (ReadFile(out_read, &c, 1, &n, nullptr) && n == 1) {
            if (c == '\n') break;
            if (c != '\r') line += c;
        }
        const auto p = line.find("port=");
        const auto r = line.find("rid=");
        if (line.rfind("G2M_SERVER_READY", 0) != 0 || p == std::string::npos || r == std::string::npos) {
            std::fprintf(stderr, "sidecar did not become ready: '%s'\n", line.c_str());
            return false;
        }
        port = std::stoi(line.substr(p + 5));
        rid_hex = line.substr(r + 4, 64);
        return true;
    }
    // Peak working set of the child in bytes (process lifetime).
    std::uint64_t peak_rss() const {
        PROCESS_MEMORY_COUNTERS pmc{};
        return K32GetProcessMemoryInfo(process, &pmc, sizeof pmc) ? pmc.PeakWorkingSetSize : 0;
    }
    void stop() {
        if (in_write) { CloseHandle(in_write); in_write = nullptr; }   // --exit-on-stdin-eof
        if (process) {
            if (WaitForSingleObject(process, 5000) != WAIT_OBJECT_0) TerminateProcess(process, 1);
            CloseHandle(process);
            process = nullptr;
        }
        if (out_read) { CloseHandle(out_read); out_read = nullptr; }
    }
};

ReleaseId rid_of(const std::string& hex) {
    ReleaseId r{};
    for (std::size_t i = 0; i < r.size(); ++i) r[i] = static_cast<std::uint8_t>(std::stoi(hex.substr(2 * i, 2), nullptr, 16));
    return r;
}

struct RunStats {
    std::string kind;   // cold | warm | etag
    int size = 0;
    std::size_t requests = 0, tiles = 0, data = 0, not_modified = 0, other = 0;
    double seconds = 0, p50_ms = 0, p99_ms = 0, max_ms = 0;
    std::uint64_t bytes = 0, max_body = 0, rss = 0;
    int refused_status = 0;   // != 0: the first request was refused with this HTTP status
    std::string refused_message;
};

double pct(std::vector<double> v, double q) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[std::min<std::size_t>(v.size() - 1, static_cast<std::size_t>(q * static_cast<double>(v.size())))];
}

RunStats fetch_run(const Sidecar& sc, httplib::Client& cli, const ReleaseId& rid, const std::vector<TileKey>& keys, int size,
                   const std::string& kind, std::map<std::uint64_t, ContentHash>& etags) {
    RunStats st;
    st.kind = kind;
    st.size = size;
    std::vector<double> ms;
    const auto t_all = Clock::now();
    for (std::size_t i = 0; i < keys.size(); i += static_cast<std::size_t>(size)) {
        BatchRequest req;
        req.rid = rid;
        for (std::size_t j = i; j < std::min(keys.size(), i + static_cast<std::size_t>(size)); ++j) {
            BatchItem it{kLayer, keys[j], std::nullopt};
            if (kind == "etag" && (j % 2 == 0)) {
                const auto e = etags.find(keys[j].packed());
                if (e != etags.end()) it.if_none_match = e->second;
            }
            req.items.push_back(std::move(it));
        }
        const std::string target = http::batch_target("", req);
        const auto t0 = Clock::now();
        const auto r = cli.Get(target);
        const auto t1 = Clock::now();
        if (!r) { std::fprintf(stderr, "request failed (no response)\n"); st.refused_status = -1; return st; }
        if (r->status != 200) {
            st.refused_status = r->status;
            st.refused_message = r->body.substr(0, 160);
            st.max_body = std::max<std::uint64_t>(st.max_body, 0);
            return st;
        }
        http::Message m;
        m.status = r->status;
        m.body.assign(r->body.begin(), r->body.end());
        const auto d = http::decode_batch_response(req, m);
        if (!d) { std::fprintf(stderr, "decode: %s\n", d.error().message.c_str()); st.refused_status = -2; return st; }
        ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
        ++st.requests;
        st.bytes += r->body.size();
        st.max_body = std::max<std::uint64_t>(st.max_body, r->body.size());
        for (const auto& res : *d) {
            ++st.tiles;
            if (res.state == BatchState::Data) { ++st.data; if (kind != "etag") etags[res.key.packed()] = res.meta.etag.value_or(ContentHash{}); }
            else if (res.state == BatchState::NotModified) ++st.not_modified;
            else ++st.other;
        }
    }
    st.seconds = std::chrono::duration<double>(Clock::now() - t_all).count();
    st.p50_ms = pct(ms, 0.50);
    st.p99_ms = pct(ms, 0.99);
    st.max_ms = pct(ms, 1.0);
    st.rss = sc.peak_rss();
    return st;
}

int run(std::map<std::string, std::string>& a) {
    for (const char* k : {"server", "store", "scope", "limits", "out"})
        if (!a.count(k)) { std::fprintf(stderr, "run needs --%s\n", k); return 2; }
    const fs::path out = a["out"];
    fs::create_directories(out);
    // the private limits copy: only tile_batch_max_keys raised
    std::string lim = text_of(a["limits"]);
    const std::string needle = "\"tile_batch_max_keys\": ";
    const auto p = lim.find(needle);
    if (p == std::string::npos) { std::fprintf(stderr, "limits file has no tile_batch_max_keys\n"); return 1; }
    const auto e = lim.find_first_of(",\n", p);
    lim.replace(p + needle.size(), e - p - needle.size(), "4096");
    const fs::path lim_path = out / "limits_bench.json";
    { std::ofstream(lim_path, std::ios::binary) << lim; }

    // the key set: every key of the store (read from the golden keys that the store holds) -> seeded 4096
    auto all = golden_keys(a["store"] + "/keys.txt");   // written by `list-keys`; see below
    std::mt19937_64 rng(std::stoull(a.count("seed") ? a["seed"] : "7"));
    std::shuffle(all.begin(), all.end(), rng);
    const std::size_t want = std::stoull(a.count("keys") ? a["keys"] : "4096");
    if (all.size() < want) { std::fprintf(stderr, "store has only %zu keys, need %zu\n", all.size(), want); return 1; }
    all.resize(want);

    std::vector<int> sizes;
    {
        std::stringstream ss(a.count("sizes") ? a["sizes"] : "1,4,8,16,32,64,128,256");
        std::string t;
        while (std::getline(ss, t, ',')) sizes.push_back(std::stoi(t));
    }
    const int warm = std::stoi(a.count("warm-repeats") ? a["warm-repeats"] : "3");
    std::map<std::uint64_t, ContentHash> etags;

    auto launch = [&](Sidecar& sc) {
        std::vector<std::string> args{"--source", a["store"], "--scope", a["scope"], "--layers", a.count("layers") ? a["layers"] : "terrain",
                                       "--limits", lim_path.string(), "--threads", "8", "--exit-on-stdin-eof"};
        return sc.start(a["server"], args);
    };
    auto client = [&](const Sidecar& sc) {
        auto c = std::make_unique<httplib::Client>("127.0.0.1", sc.port);
        c->set_path_encode(false);
        c->set_keep_alive(true);
        c->set_read_timeout(120);
        return c;
    };
    {   // prime the etags (not reported): one pass at size 64
        Sidecar sc;
        if (!launch(sc)) return 1;
        auto cli = client(sc);
        const auto s = fetch_run(sc, *cli, rid_of(sc.rid_hex), all, 64, "prime", etags);
        if (s.refused_status != 0 || s.data != all.size()) {
            std::fprintf(stderr, "prime run: status %d '%s', data %zu of %zu (is g2m.src.osm in the release?)\n", s.refused_status,
                         s.refused_message.c_str(), s.data, all.size());
            return 1;
        }
    }

    std::vector<RunStats> rows;
    for (const int size : sizes) {
        Sidecar sc;
        if (!launch(sc)) return 1;
        auto cli = client(sc);
        const ReleaseId rid = rid_of(sc.rid_hex);
        std::vector<std::string> plan{"cold"};
        for (int i = 0; i < warm; ++i) plan.push_back("warm");
        plan.push_back("etag");
        for (const auto& kind : plan) {
            auto s = fetch_run(sc, *cli, rid, all, size, kind, etags);
            rows.push_back(s);
            std::printf("size %3d %-4s: %s\n", size, kind.c_str(),
                        s.refused_status ? ("REFUSED http " + std::to_string(s.refused_status) + " " + s.refused_message).c_str()
                                         : (std::to_string(s.tiles / std::max(1e-9, s.seconds)) + " tiles/s").c_str());
            std::fflush(stdout);
            if (s.refused_status) break;
        }
    }
    std::ofstream csv(out / "batch_bench.csv");
    csv << "size,kind,requests,tiles,data,not_modified,other,seconds,tiles_per_s,mb_per_s,p50_ms,p99_ms,max_ms,max_body_bytes,server_peak_rss_mb,refused\n";
    for (const auto& s : rows) {
        char b[512];
        std::snprintf(b, sizeof b, "%d,%s,%zu,%zu,%zu,%zu,%zu,%.3f,%.1f,%.2f,%.2f,%.2f,%.2f,%llu,%.0f,%d\n", s.size, s.kind.c_str(), s.requests, s.tiles, s.data,
                      s.not_modified, s.other, s.seconds, s.tiles / std::max(1e-9, s.seconds), static_cast<double>(s.bytes) / 1048576.0 / std::max(1e-9, s.seconds),
                      s.p50_ms, s.p99_ms, s.max_ms, static_cast<unsigned long long>(s.max_body), static_cast<double>(s.rss) / 1048576.0, s.refused_status);
        csv << b;
        std::fputs(b, stdout);
    }
    return 0;
}

// list-keys: the keys of the g2m.src.osm tiles the store holds, one golden-style line per key (`<packed hex> -`), the key list `run` reads.
int list_keys(std::map<std::string, std::string>& a) {
    for (const char* k : {"golden", "store"})
        if (!a.count(k)) { std::fprintf(stderr, "list-keys needs --%s\n", k); return 2; }
    TileStoreConfig sc;
    sc.dir = a["store"];
    sc.name = "tiles";
    sc.read_only = true;
    auto store = TileStore::open(sc);
    if (!store) { std::fprintf(stderr, "open store: %s\n", store.error().message.c_str()); return 1; }
    std::ofstream out(fs::path(a["store"]) / "keys.txt");
    std::size_t n = 0;
    for (const auto& k : golden_keys(a["golden"])) {
        auto got = (**store).get(TileAddress{a.count("scope") ? a["scope"] : "bench", kLayer, k});
        if (got && *got) { char b[64]; std::snprintf(b, sizeof b, "%016llx -\n", static_cast<unsigned long long>(k.packed())); out << b; ++n; }
    }
    std::printf("keys.txt: %zu keys\n", n);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) { std::fprintf(stderr, "usage: g2m_batch_bench build-store|list-keys|run ... (see the file header)\n"); return 2; }
    const std::string cmd = argv[1];
    auto a = parse(argc, argv, 2);
    if (cmd == "build-store") return build_store(a);
    if (cmd == "list-keys") return list_keys(a);
    if (cmd == "run") return run(a);
    std::fprintf(stderr, "unknown command %s\n", cmd.c_str());
    return 2;
}
