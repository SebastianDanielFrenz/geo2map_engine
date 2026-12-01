// Acquisition store (docs/pipeline/acquisition.md, increment 2): origin store, pins, worlds, append-only ledger, crash
// order. Pure local files, no network.

#include "test_tmp.h"
#include "g2m/server/acquisition_store.h"

#include <catch2/catch_test_macros.hpp>
#include <sqlite3.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>

using namespace g2m;

namespace {

std::filesystem::path fresh_dir(const char* name) {
    static std::atomic<int> n{0};
    auto p = g2m_test::temp_root() / ("g2m_acq_" + std::string(name) + "_" + std::to_string(static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())) + "_" + std::to_string(n++));
    std::filesystem::remove_all(p);
    return p;
}

std::vector<std::uint8_t> bytes_of(const std::string& s) { return {s.begin(), s.end()}; }

std::unique_ptr<AcquisitionStore> open_store(const std::filesystem::path& dir, int inline_max = 16,
                                             std::function<bool(std::string_view)> fault = nullptr) {
    AcquisitionStoreConfig c;
    c.dir = dir;
    c.inline_max_bytes = inline_max;
    c.fault = std::move(fault);
    auto s = AcquisitionStore::open(c);
    REQUIRE(s.ok());
    return std::move(*s);
}

OriginHash hash_str(const std::string& s) {
    return Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(s.data()), s.size()));
}

} // namespace

TEST_CASE("origin store: inline and file blobs round trip, idempotent, hash verified", "[acquisition][store]") {
    const auto dir = fresh_dir("origin");
    auto st = open_store(dir);
    const auto small = bytes_of("tiny");
    const auto big = bytes_of("this one is longer than sixteen bytes");
    auto hs = st->put_origin(small, 100);
    auto hb = st->put_origin(big, 101);
    REQUIRE(hs.ok());
    REQUIRE(hb.ok());
    CHECK(*hs == hash_str("tiny"));
    CHECK(*st->put_origin(small, 999) == *hs);   // idempotent

    auto list = st->list_origin();
    REQUIRE(list.ok());
    REQUIRE(list->size() == 2);
    for (const auto& i : *list) {
        CHECK_FALSE(i.pinned);
        CHECK(i.inline_in_db == (i.hash == *hs));
    }
    auto got = st->get_origin(*hb);
    REQUIRE(got.ok());
    REQUIRE(got->has_value());
    CHECK(**got == big);
    CHECK_FALSE(st->get_origin(hash_str("absent"))->has_value());

    // A damaged blob file is reported, never returned.
    const std::string x = [&] {
        static const char* d = "0123456789abcdef";
        std::string r;
        for (auto b : *hb) { r += d[b >> 4]; r += d[b & 15]; }
        return r;
    }();
    {
        std::ofstream f(dir / "origin_blobs" / x.substr(0, 2) / x, std::ios::binary | std::ios::trunc);
        f << "tampered";
    }
    auto bad = st->get_origin(*hb);
    REQUIRE_FALSE(bad.ok());
    CHECK(bad.error().code == ErrorCode::HashMismatch);
}

TEST_CASE("ledger: append is atomic, pins origins, is idempotent and never re-imports different content", "[acquisition][store]") {
    auto st = open_store(fresh_dir("ledger"));
    auto pin = st->put_source_pin("mapterhorn", hash_str("archive-1"), "{}", 1);
    REQUIRE(pin.ok());
    auto h1 = *st->put_origin(bytes_of("a-tile-of-some-size-1"), 2);
    auto h2 = *st->put_origin(bytes_of("a-tile-of-some-size-2"), 2);

    LedgerRequest r;
    r.source_id = "mapterhorn";
    r.raw_key = 42;
    r.pin_id = pin->id;
    r.created_at = 3;
    const OriginHash two[] = {h2, h1};
    auto first = st->append_ledger(r, two);
    REQUIRE(first.ok());
    CHECK(*first == AppendOutcome::Inserted);

    auto e = st->find_ledger("mapterhorn", 42);
    REQUIRE(e.ok());
    REQUIRE(e->has_value());
    CHECK((*e)->origins.size() == 2);
    CHECK(std::is_sorted((*e)->origins.begin(), (*e)->origins.end()));
    auto origins = st->list_origin();   // not a temporary in the range-for: the vector would die before the loop (ASan: stack-use-after-scope)
    REQUIRE(origins.ok());
    for (const auto& i : *origins) CHECK(i.pinned);

    // identical repeat (origins in another order): nothing new
    const OriginHash again[] = {h1, h2};
    CHECK(*st->append_ledger(r, again) == AppendOutcome::AlreadyPresent);
    CHECK(st->ledger(0, 100)->size() == 1);

    // different content for the same key is refused and changes nothing
    const OriginHash other[] = {h1};
    auto refused = st->append_ledger(r, other);
    REQUIRE_FALSE(refused.ok());
    CHECK(refused.error().code == ErrorCode::HashMismatch);
    CHECK(st->ledger(0, 100)->size() == 1);

    // a missing origin blob writes nothing (atomic)
    LedgerRequest r2 = r;
    r2.raw_key = 43;
    const OriginHash ghost[] = {h1, hash_str("never stored")};
    auto miss = st->append_ledger(r2, ghost);
    REQUIRE_FALSE(miss.ok());
    CHECK(miss.error().code == ErrorCode::NotFound);
    CHECK_FALSE(st->find_ledger("mapterhorn", 43)->has_value());

    // data entry without origins, tombstone without reason: rejected
    CHECK_FALSE(st->append_ledger(r2, {}).ok());
    r2.kind = AcquisitionKind::Tombstone;
    CHECK_FALSE(st->append_ledger(r2, {}).ok());
    r2.reason = "no tile in the archive for this pin";
    CHECK(*st->append_ledger(r2, {}) == AppendOutcome::Inserted);
    auto t = st->find_ledger("mapterhorn", 43);
    CHECK((*t)->kind == AcquisitionKind::Tombstone);
    CHECK((*t)->origins.empty());
}

TEST_CASE("ledger is append-only at the database level", "[acquisition][store]") {
    const auto dir = fresh_dir("appendonly");
    {
        auto st = open_store(dir);
        auto pin = *st->put_source_pin("osm", hash_str("pbf"), "{}", 1);
        LedgerRequest r;
        r.source_id = "osm";
        r.raw_key = 7;
        r.pin_id = pin.id;
        r.kind = AcquisitionKind::Tombstone;
        r.reason = "outside every extract";
        REQUIRE(st->append_ledger(r, {}).ok());
    }
    sqlite3* db = nullptr;
    REQUIRE(sqlite3_open((dir / "acquisition.sqlite3").string().c_str(), &db) == SQLITE_OK);
    CHECK(sqlite3_exec(db, "UPDATE acquisition SET reason = 'x'", nullptr, nullptr, nullptr) != SQLITE_OK);
    CHECK(sqlite3_exec(db, "DELETE FROM acquisition", nullptr, nullptr, nullptr) != SQLITE_OK);
    sqlite3_close(db);
}

TEST_CASE("worlds: id over versions, settings and pins; sealing freezes them", "[acquisition][store]") {
    const auto dir = fresh_dir("world");
    std::int64_t wid = 0;
    OriginHash id{};
    {
        auto st = open_store(dir);
        auto pm = *st->put_source_pin("mapterhorn", hash_str("m"), "{}", 1);
        auto po = *st->put_source_pin("osm", hash_str("o"), "{}", 1);
        auto w = st->create_world("{\"layers\":1}", "{\"z\":16}", 5);
        REQUIRE(w.ok());
        wid = w->id;
        REQUIRE(st->add_world_pin(wid, pm).ok());
        CHECK_FALSE(st->add_world_pin(wid, pm).ok());   // one pin per source
        REQUIRE(st->add_world_pin(wid, po).ok());
        auto sealed = st->seal_world(wid);
        REQUIRE(sealed.ok());
        id = *sealed;
        CHECK(*st->compute_world_id(wid) == id);
        CHECK_FALSE(st->seal_world(wid).ok());

        // sealed: no new pin, no change
        auto extra = *st->put_source_pin("other", hash_str("x"), "{}", 1);
        CHECK_FALSE(st->add_world_pin(wid, extra).ok());
        CHECK(st->check_consistency().ok());

        // a world with the same inputs gets the same id; a different pin gives another
        auto w2 = *st->create_world("{\"layers\":1}", "{\"z\":16}", 99);
        (void)st->add_world_pin(w2.id, po);
        (void)st->add_world_pin(w2.id, pm);
        CHECK(*st->seal_world(w2.id) == id);
        auto pm2 = *st->put_source_pin("mapterhorn", hash_str("m-new"), "{}", 1);
        auto w3 = *st->create_world("{\"layers\":1}", "{\"z\":16}", 99);
        (void)st->add_world_pin(w3.id, pm2);
        (void)st->add_world_pin(w3.id, po);
        CHECK(*st->seal_world(w3.id) != id);
    }
    // Direct tampering with a sealed world is stopped by the trigger; with the trigger bypassed the id no longer
    // recomputes and the consistency check refuses.
    sqlite3* db = nullptr;
    REQUIRE(sqlite3_open((dir / "acquisition.sqlite3").string().c_str(), &db) == SQLITE_OK);
    CHECK(sqlite3_exec(db, "UPDATE world SET settings = '{}' WHERE id = 1", nullptr, nullptr, nullptr) != SQLITE_OK);
    REQUIRE(sqlite3_exec(db, "DROP TRIGGER world_sealed_no_update; UPDATE world SET settings = '{\"z\":17}' WHERE id = 1",
                         nullptr, nullptr, nullptr) == SQLITE_OK);
    sqlite3_close(db);
    auto st = open_store(dir);
    auto c = st->check_consistency();
    REQUIRE_FALSE(c.ok());
    CHECK(c.error().code == ErrorCode::HashMismatch);
}

TEST_CASE("crash after blobs: garbage only, evictable, key still acquirable", "[acquisition][crash]") {
    const auto dir = fresh_dir("crash1");
    const auto payload = bytes_of("origin bytes of one raw tile");
    {
        auto st = open_store(dir, 16, [](std::string_view p) { return p == "after_blobs"; });
        auto pin = *st->put_source_pin("mapterhorn", hash_str("a"), "{}", 1);
        LedgerRequest r;
        r.source_id = "mapterhorn";
        r.raw_key = 5;
        r.pin_id = pin.id;
        const AcquisitionStore::Blob blobs[] = {{payload}};
        auto res = st->commit_acquisition(r, blobs, 10, [](const LedgerEntry&) -> Result<void> { FAIL("apply must not run"); return {}; });
        REQUIRE_FALSE(res.ok());
        CHECK(res.error().message.find("injected fault") != std::string::npos);
    }
    auto st = open_store(dir);
    CHECK(st->ledger(0, 10)->empty());
    auto list = st->list_origin();
    REQUIRE(list->size() == 1);
    CHECK_FALSE((*list)[0].pinned);

    // reconcile finds nothing to repair and nothing wrong
    auto rec = st->reconcile([](const LedgerEntry&) { return true; }, {});
    REQUIRE(rec.ok());
    CHECK(rec->missing_source_rows.empty());

    // the garbage is evictable
    CHECK(*st->evict_unpinned(0) == payload.size());
    CHECK(st->list_origin()->empty());

    // and the key can be acquired afterwards
    auto pin = *st->put_source_pin("mapterhorn", hash_str("a"), "{}", 1);
    LedgerRequest r;
    r.source_id = "mapterhorn";
    r.raw_key = 5;
    r.pin_id = pin.id;
    const AcquisitionStore::Blob blobs[] = {{payload}};
    int applied = 0;
    auto ok = st->commit_acquisition(r, blobs, 11, [&](const LedgerEntry&) -> Result<void> { ++applied; return {}; });
    REQUIRE(ok.ok());
    CHECK(applied == 1);
}

TEST_CASE("crash after the ledger row: reconcile lists the missing source row; repair needs no network", "[acquisition][crash]") {
    const auto dir = fresh_dir("crash2");
    const auto payload = bytes_of("origin bytes that outlive the crash");
    std::map<std::pair<std::string, std::uint64_t>, int> source;   // the source store, by key
    {
        auto st = open_store(dir, 16, [](std::string_view p) { return p == "after_ledger"; });
        auto pin = *st->put_source_pin("mapterhorn", hash_str("a"), "{}", 1);
        LedgerRequest r;
        r.source_id = "mapterhorn";
        r.raw_key = 9;
        r.pin_id = pin.id;
        const AcquisitionStore::Blob blobs[] = {{payload}};
        auto res = st->commit_acquisition(r, blobs, 10, [&](const LedgerEntry& e) -> Result<void> { source[{e.source_id, e.raw_key}] = 1; return {}; });
        REQUIRE_FALSE(res.ok());
        CHECK(source.empty());
    }
    auto st = open_store(dir);
    auto has = [&](const LedgerEntry& e) { return source.count({e.source_id, e.raw_key}) != 0; };
    auto rec = st->reconcile(has, {});
    REQUIRE(rec.ok());
    REQUIRE(rec->missing_source_rows.size() == 1);
    const LedgerEntry& e = rec->missing_source_rows[0];
    CHECK(e.raw_key == 9);
    // re-import from the origin blobs
    for (const auto& h : e.origins) {
        auto b = st->get_origin(h);
        REQUIRE(b.ok());
        REQUIRE(b->has_value());
        CHECK(**b == payload);
    }
    source[{e.source_id, e.raw_key}] = 1;
    CHECK(st->reconcile(has, {})->missing_source_rows.empty());

    // an apply failure also leaves the row for reconcile; a repeat heals without a second ledger row
    source.clear();
    LedgerRequest r;
    r.source_id = "mapterhorn";
    r.raw_key = 9;
    r.pin_id = e.pin_id;
    const AcquisitionStore::Blob blobs[] = {{payload}};
    auto fail = st->commit_acquisition(r, blobs, 20, [](const LedgerEntry&) -> Result<void> { return make_error(ErrorCode::Io, "disk full"); });
    REQUIRE_FALSE(fail.ok());
    auto heal = st->commit_acquisition(r, blobs, 21, [&](const LedgerEntry& x) -> Result<void> { source[{x.source_id, x.raw_key}] = 1; return {}; });
    REQUIRE(heal.ok());
    CHECK(st->ledger(0, 10)->size() == 1);
    CHECK(source.size() == 1);
}

TEST_CASE("reconcile: orphan source row and lost origin blob are hard errors", "[acquisition][crash]") {
    const auto dir = fresh_dir("orphan");
    auto st = open_store(dir);
    auto pin = *st->put_source_pin("osm", hash_str("pbf"), "{}", 1);
    LedgerRequest r;
    r.source_id = "osm";
    r.raw_key = 1;
    r.pin_id = pin.id;
    const auto big = bytes_of("an origin blob bigger than the inline limit");
    const AcquisitionStore::Blob blobs[] = {{big}};
    auto ok = st->commit_acquisition(r, blobs, 5, nullptr);
    REQUIRE(ok.ok());

    const SourceRowKey orphan[] = {{"osm", 1}, {"osm", 2}};
    auto o = st->reconcile([](const LedgerEntry&) { return true; }, orphan);
    REQUIRE_FALSE(o.ok());
    CHECK(o.error().code == ErrorCode::Malformed);

    // delete the blob file behind the store's back
    const OriginHash h = ok->origins[0];
    static const char* d = "0123456789abcdef";
    std::string x;
    for (auto b : h) { x += d[b >> 4]; x += d[b & 15]; }
    std::filesystem::remove(dir / "origin_blobs" / x.substr(0, 2) / x);
    auto lost = st->reconcile([](const LedgerEntry&) { return true; }, {});
    REQUIRE_FALSE(lost.ok());
    CHECK(lost.error().code == ErrorCode::HashMismatch);
    CHECK_FALSE(st->check_consistency().ok());
}

TEST_CASE("transient failures write no row: only record_fetch of a success touches origin_fetch", "[acquisition][store]") {
    auto st = open_store(fresh_dir("fetch"));
    CHECK(st->list_origin()->empty());
    CHECK(st->ledger(0, 10)->empty());
    auto h = *st->put_origin(bytes_of("body"), 1);
    auto id = st->record_fetch("mapterhorn", "https://example.invalid/a", h, "\"etag\"", 206, 2);
    REQUIRE(id.ok());
    CHECK(*id > 0);
    // a fetch record of an unknown blob violates the reference and is refused
    CHECK_FALSE(st->record_fetch("mapterhorn", "https://example.invalid/b", hash_str("unknown"), "", 200, 3).ok());
}

TEST_CASE("store reopens with the same content; a future schema version is refused", "[acquisition][store]") {
    const auto dir = fresh_dir("reopen");
    {
        auto st = open_store(dir);
        (void)st->put_source_pin("osm", hash_str("pbf"), "{\"url\":\"u\"}", 1);
    }
    {
        auto st = open_store(dir);
        auto p = st->get_source_pin(1);
        REQUIRE(p.ok());
        REQUIRE(p->has_value());
        CHECK((*p)->detail == "{\"url\":\"u\"}");
    }
    sqlite3* db = nullptr;
    REQUIRE(sqlite3_open((dir / "acquisition.sqlite3").string().c_str(), &db) == SQLITE_OK);
    REQUIRE(sqlite3_exec(db, "PRAGMA user_version = 99", nullptr, nullptr, nullptr) == SQLITE_OK);
    sqlite3_close(db);
    AcquisitionStoreConfig c;
    c.dir = dir;
    auto s = AcquisitionStore::open(c);
    REQUIRE_FALSE(s.ok());
    CHECK(s.error().code == ErrorCode::Unsupported);
}

TEST_CASE("origin store: a file is hashed in chunks and moved in, small files go inline, a repeat removes the source", "[acquisition][store]") {
    const auto dir = fresh_dir("origin_file");
    auto st = open_store(dir);
    std::filesystem::create_directories(dir / "in");
    const std::string big(3 * 1024 * 1024 + 17, 'q');
    const auto write = [&](const char* name, const std::string& s) {
        const auto p = dir / "in" / name;
        std::ofstream(p, std::ios::binary) << s;
        return p;
    };
    const auto pf = write("big.bin", big);
    auto h = st->put_origin_file(pf, 100);
    REQUIRE(h.ok());
    CHECK(*h == hash_str(big));
    CHECK_FALSE(std::filesystem::exists(pf));   // moved
    auto path = st->origin_file_path(*h);
    REQUIRE(path.ok());
    REQUIRE(path->has_value());
    CHECK(std::filesystem::file_size(**path) == big.size());
    auto got = st->get_origin(*h);
    REQUIRE(got.ok());
    REQUIRE(got->has_value());
    CHECK((*got)->size() == big.size());

    // the same bytes again: the new file is removed, nothing changes
    const auto again = write("again.bin", big);
    CHECK(*st->put_origin_file(again, 200) == *h);
    CHECK_FALSE(std::filesystem::exists(again));
    auto list = st->list_origin();
    REQUIRE(list.ok());
    CHECK(list->size() == 1);

    // at or below inline_max_bytes (16) the bytes live in the database
    const auto ps = write("small.bin", "tiny");
    auto hs = st->put_origin_file(ps, 300);
    REQUIRE(hs.ok());
    CHECK(*hs == hash_str("tiny"));
    CHECK_FALSE(std::filesystem::exists(ps));
    auto sp = st->origin_file_path(*hs);
    REQUIRE(sp.ok());
    CHECK_FALSE(sp->has_value());
    CHECK((*st->get_origin(*hs))->size() == 4);
    // an unknown hash and a missing file
    OriginHash none{};
    auto np = st->origin_file_path(none);
    REQUIRE(np.ok());
    CHECK_FALSE(np->has_value());
    CHECK_FALSE(st->put_origin_file(dir / "in" / "nope.bin", 400).ok());
}
