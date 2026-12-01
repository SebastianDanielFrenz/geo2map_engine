// Per-tile identity (docs/pipeline/acquisition.md, increment 5): the served ledger, the gate that hands out only complete
// tiles, the credits query and the world id. Pure local files, no network.
//
// Recorded sabotages (verified by hand, each fails the named case):
//   - record_served answering AlreadyServed without comparing the hash       -> "a key is recorded once; a different hash is refused",
//                                                                                "a tile whose halo is not final" (the Refused step)
//   - ServedGate::serve skipping the missing-inputs check (`if (false)`)     -> "a tile whose halo is not final"

#include "test_tmp.h"
#include "g2m/server/served_gate.h"

#include <catch2/catch_test_macros.hpp>
#include <sqlite3.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <filesystem>
#include <thread>

using namespace g2m;

namespace {

std::filesystem::path fresh_dir(const char* name) {
    static std::atomic<int> n{0};
    auto p = g2m_test::temp_root() / ("g2m_served_" + std::string(name) + "_" + std::to_string(static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())) + "_" + std::to_string(n++));
    std::filesystem::remove_all(p);
    return p;
}

std::unique_ptr<AcquisitionStore> open_store(const std::filesystem::path& dir) {
    AcquisitionStoreConfig c;
    c.dir = dir;
    auto s = AcquisitionStore::open(c);
    REQUIRE(s.ok());
    return std::move(*s);
}

OriginHash hash_str(const std::string& s) {
    return Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(s.data()), s.size()));
}

std::vector<std::uint8_t> bytes_of(const std::string& s) { return {s.begin(), s.end()}; }

struct World {
    std::int64_t id = 0;
    OriginHash world_id{};
    SourcePin pin;
};

World make_world(AcquisitionStore& st, const std::string& versions, const std::string& settings, const std::string& pin_name) {
    auto pin = st.put_source_pin("mapterhorn:region", hash_str(pin_name), "{}", 1);
    REQUIRE(pin.ok());
    auto w = st.create_world(versions, settings, 1);
    REQUIRE(w.ok());
    REQUIRE(st.add_world_pin(w->id, *pin).ok());
    auto id = st.seal_world(w->id);
    REQUIRE(id.ok());
    return {w->id, *id, *pin};
}

TileKey key_at(int x, int y) { return TileKey{geo::UtmZone{32, geo::Hemisphere::North}, 2, x, y}; }

// A data entry or a tombstone for (source, key).
void acquire(AcquisitionStore& st, const World& w, const std::string& source, const TileKey& k, bool tombstone = false) {
    LedgerRequest req;
    req.source_id = source;
    req.raw_key = k.packed();
    req.pin_id = w.pin.id;
    req.created_at = 5;
    if (tombstone) {
        req.kind = AcquisitionKind::Tombstone;
        req.reason = "ocean";
        REQUIRE(st.append_ledger(req, {}).ok());
        return;
    }
    const auto h = st.put_origin(bytes_of("blob " + std::to_string(k.x) + "," + std::to_string(k.y)), 5);
    REQUIRE(h.ok());
    const OriginHash hs[] = {*h};
    REQUIRE(st.append_ledger(req, hs).ok());
}

std::vector<RequiredInput> halo_inputs(const TileKey& k, int ring) {
    std::vector<RequiredInput> in;
    for (const auto& h : halo_keys(k, ring)) in.push_back({"mapterhorn", h.packed()});
    return in;
}

} // namespace

TEST_CASE("served ledger: a key is recorded once; a different hash is refused and nothing changes", "[acquisition][served]") {
    auto st = open_store(fresh_dir("ledger"));
    const World w = make_world(*st, "{\"v\":1}", "{}", "arch-1");
    const std::string srcs[] = {"mapterhorn"};
    const auto a = hash_str("body A"), b = hash_str("body B");
    auto r1 = st->record_served(w.id, "g2m.src.elev.mapterhorn", 77, a, srcs, 10);
    REQUIRE(r1.ok());
    CHECK(*r1 == ServedOutcome::Recorded);
    auto r2 = st->record_served(w.id, "g2m.src.elev.mapterhorn", 77, a, srcs, 99);
    REQUIRE(r2.ok());
    CHECK(*r2 == ServedOutcome::AlreadyServed);
    auto r3 = st->record_served(w.id, "g2m.src.elev.mapterhorn", 77, b, srcs, 100);   // a key is never changed
    REQUIRE_FALSE(r3.ok());
    CHECK(r3.error().code == ErrorCode::HashMismatch);
    auto got = st->find_served(w.id, "g2m.src.elev.mapterhorn", 77);
    REQUIRE(got.ok());
    REQUIRE(got->has_value());
    CHECK((*got)->etag == a);
    CHECK((*got)->first_served_at == 10);
    CHECK((*got)->sources == std::vector<std::string>{"mapterhorn"});
    CHECK_FALSE(st->find_served(w.id, "g2m.src.elev.mapterhorn", 78)->has_value());

    // an unsealed world serves nothing
    auto open_w = st->create_world("{}", "{}", 2);
    REQUIRE(open_w.ok());
    auto bad = st->record_served(open_w->id, "g2m.src.elev.mapterhorn", 1, a, srcs, 3);
    REQUIRE_FALSE(bad.ok());
    CHECK(bad.error().code == ErrorCode::InvalidArgument);
    CHECK(st->check_consistency().ok());
}

TEST_CASE("served ledger: rows cannot be updated or deleted behind the API", "[acquisition][served]") {
    const auto dir = fresh_dir("triggers");
    {
        auto st = open_store(dir);
        const World w = make_world(*st, "{}", "{}", "arch-1");
        const std::string srcs[] = {"mapterhorn"};
        REQUIRE(st->record_served(w.id, "g2m.src.elev.mapterhorn", 5, hash_str("x"), srcs, 1).ok());
    }
    sqlite3* db = nullptr;
    REQUIRE(sqlite3_open((dir / "acquisition.sqlite3").string().c_str(), &db) == SQLITE_OK);
    CHECK(sqlite3_exec(db, "UPDATE served SET etag = zeroblob(32)", nullptr, nullptr, nullptr) != SQLITE_OK);
    CHECK(sqlite3_exec(db, "DELETE FROM served", nullptr, nullptr, nullptr) != SQLITE_OK);
    CHECK(sqlite3_exec(db, "DELETE FROM served_source", nullptr, nullptr, nullptr) != SQLITE_OK);
    sqlite3_close(db);
}

TEST_CASE("served gate: a tile whose halo is not final is pending; a tombstone is final; a served key never changes", "[acquisition][served]") {
    auto st = open_store(fresh_dir("gate"));
    const World w = make_world(*st, "{}", "{}", "arch-1");
    ServedGate gate(*st, w.id);
    const std::string srcs[] = {"mapterhorn"};
    const TileKey centre = key_at(100, 200);
    const auto inputs = halo_inputs(centre, 1);
    REQUIRE(inputs.size() == 9);
    const auto body = hash_str("derived tile");

    // only the centre is acquired: pending, the 8 neighbours are listed, nothing is recorded
    acquire(*st, w, "mapterhorn", centre);
    auto d = gate.serve("g2m.derived.x", centre, body, inputs, srcs, 10);
    REQUIRE(d.ok());
    CHECK(d->state == ServeState::Pending);
    CHECK(d->missing.size() == 8);
    CHECK_FALSE(st->find_served(w.id, "g2m.derived.x", centre.packed())->has_value());

    // seven neighbours arrive (one of them as a definitive absence): still pending on the last one
    const auto halo = halo_keys(centre, 1);
    for (std::size_t i = 1; i < halo.size() - 1; ++i) acquire(*st, w, "mapterhorn", halo[i], /*tombstone=*/i == 3);
    d = gate.serve("g2m.derived.x", centre, body, inputs, srcs, 11);
    REQUIRE(d.ok());
    CHECK(d->state == ServeState::Pending);
    REQUIRE(d->missing.size() == 1);
    CHECK(d->missing[0].raw_key == halo.back().packed());

    // the last one arrives: served, recorded, first time
    acquire(*st, w, "mapterhorn", halo.back());
    d = gate.serve("g2m.derived.x", centre, body, inputs, srcs, 12);
    REQUIRE(d.ok());
    CHECK(d->state == ServeState::Serve);
    CHECK(d->first_time);
    CHECK(d->served_etag == body);

    // asking again is the same answer, not a new record; a different body for the same key is refused with the served hash
    d = gate.serve("g2m.derived.x", centre, body, inputs, srcs, 13);
    REQUIRE(d.ok());
    CHECK(d->state == ServeState::Serve);
    CHECK_FALSE(d->first_time);
    d = gate.serve("g2m.derived.x", centre, hash_str("a re-import changed the tile"), inputs, srcs, 14);
    REQUIRE(d.ok());
    CHECK(d->state == ServeState::Refused);
    CHECK(d->served_etag == body);

    // neighbours of the neighbours arriving later change nothing about the served key
    for (const auto& k : halo_keys(key_at(102, 200), 1)) {
        if (!st->find_ledger("mapterhorn", k.packed())->has_value()) acquire(*st, w, "mapterhorn", k);
    }
    CHECK((*st->find_served(w.id, "g2m.derived.x", centre.packed()))->etag == body);
}

TEST_CASE("world id: moves with a layer version, a setting or a pin; not with tiles added", "[acquisition][served]") {
    auto st = open_store(fresh_dir("worldid"));
    const World a = make_world(*st, "{\"elev\":1}", "{\"x\":1}", "arch-1");
    const World same = make_world(*st, "{\"elev\":1}", "{\"x\":1}", "arch-1");
    const World ver = make_world(*st, "{\"elev\":2}", "{\"x\":1}", "arch-1");
    const World set = make_world(*st, "{\"elev\":1}", "{\"x\":2}", "arch-1");
    const World pin = make_world(*st, "{\"elev\":1}", "{\"x\":1}", "arch-2");
    CHECK(same.world_id == a.world_id);   // equal start, equal id
    CHECK(ver.world_id != a.world_id);
    CHECK(set.world_id != a.world_id);
    CHECK(pin.world_id != a.world_id);

    ServedGate gate(*st, a.id);
    const std::string srcs[] = {"mapterhorn"};
    for (int i = 0; i < 20; ++i) {
        const TileKey k = key_at(i, 0);
        acquire(*st, a, "mapterhorn", k);
        const RequiredInput in[] = {{"mapterhorn", k.packed()}};
        REQUIRE(gate.serve("g2m.src.elev.mapterhorn", k, hash_str("t" + std::to_string(i)), in, srcs, 20 + i).ok());
    }
    auto again = st->compute_world_id(a.id);
    REQUIRE(again.ok());
    CHECK(*again == a.world_id);   // tiles were added and served: the id is where it was
    CHECK(st->check_consistency().ok());
}

TEST_CASE("credits: the sources of the served tiles asked for, none of an unserved area", "[acquisition][served]") {
    auto st = open_store(fresh_dir("credits"));
    const World w = make_world(*st, "{}", "{}", "arch-1");
    ServedGate gate(*st, w.id);
    const std::string elev[] = {"mapterhorn"};
    const std::string both[] = {"mapterhorn", "osm"};
    const TileKey west = key_at(1, 1), east = key_at(50, 1), far = key_at(900, 900);
    acquire(*st, w, "mapterhorn", west);
    acquire(*st, w, "mapterhorn", east);
    acquire(*st, w, "osm", east);
    const RequiredInput in_w[] = {{"mapterhorn", west.packed()}};
    const RequiredInput in_e[] = {{"mapterhorn", east.packed()}, {"osm", east.packed()}};
    REQUIRE(gate.serve("g2m.derived.x", west, hash_str("w"), in_w, elev, 1).ok());
    REQUIRE(gate.serve("g2m.derived.x", east, hash_str("e"), in_e, both, 2).ok());

    const TileKey only_west[] = {west};
    auto c1 = gate.credits("g2m.derived.x", only_west);
    REQUIRE(c1.ok());
    CHECK(*c1 == std::vector<std::string>{"mapterhorn"});
    const TileKey west_east[] = {west, east};
    CHECK(*gate.credits("g2m.derived.x", west_east) == std::vector<std::string>{"mapterhorn", "osm"});
    const TileKey unserved[] = {far};
    CHECK(gate.credits("g2m.derived.x", unserved)->empty());
    CHECK(*gate.credits("g2m.derived.x", {}) == std::vector<std::string>{"mapterhorn", "osm"});   // empty = every served tile
}

namespace {

// `workers` threads walk the same keys in their own orders and serve them; body_of(key index, worker) is the body each
// proposes. Returns the served rows and how many serve calls were refused.
struct RaceResult {
    std::vector<ServedRecord> rows;
    int refused = 0;
    int first_time = 0;
};

RaceResult race(int workers, int keys, const std::function<std::string(int, int)>& body_of) {
    auto st = open_store(fresh_dir("race"));
    const World w = make_world(*st, "{}", "{}", "arch-1");
    ServedGate gate(*st, w.id);
    const std::string srcs[] = {"mapterhorn"};
    for (int i = 0; i < keys; ++i) acquire(*st, w, "mapterhorn", key_at(i, 0));
    std::atomic<int> first_time{0}, refused{0}, errors{0};   // Catch2 assertions are not thread safe: workers only count
    std::vector<std::thread> threads;
    for (int t = 0; t < workers; ++t)
        threads.emplace_back([&, t] {
            for (int n = 0; n < keys; ++n) {
                const int i = (n * 7 + t * 13) % keys;   // every worker walks the keys in its own order
                const TileKey k = key_at(i, 0);
                const RequiredInput in[] = {{"mapterhorn", k.packed()}};
                auto d = gate.serve("g2m.src.elev.mapterhorn", k, hash_str(body_of(i, t)), in, srcs, 100 + n);
                if (!d.ok()) { ++errors; continue; }
                if (d->first_time) ++first_time;
                if (d->state == ServeState::Refused) ++refused;
            }
        });
    for (auto& th : threads) th.join();
    REQUIRE(errors == 0);
    auto all = st->list_served(w.id);
    REQUIRE(all.ok());
    return {*all, refused.load(), first_time.load()};
}

} // namespace

TEST_CASE("served gate: 1 and 12 racing workers record identical served hashes", "[acquisition][served][determinism]") {
    constexpr int kKeys = 60;
    const auto body = [](int i, int) { return "tile " + std::to_string(i); };
    const RaceResult one = race(1, kKeys, body), many = race(12, kKeys, body);
    CHECK(one.first_time == kKeys);
    CHECK(many.first_time == kKeys);   // each key recorded exactly once, whoever got there first
    CHECK(many.refused == 0);
    REQUIRE(one.rows.size() == static_cast<std::size_t>(kKeys));
    REQUIRE(many.rows.size() == one.rows.size());
    for (std::size_t i = 0; i < one.rows.size(); ++i) {
        CHECK(one.rows[i].layer == many.rows[i].layer);
        CHECK(one.rows[i].key == many.rows[i].key);
        CHECK(one.rows[i].etag == many.rows[i].etag);
    }
}

TEST_CASE("served gate: workers that disagree about a body - exactly one wins, the rest are refused", "[acquisition][served][determinism]") {
    constexpr int kKeys = 30;
    const RaceResult r = race(12, kKeys, [](int i, int t) { return "tile " + std::to_string(i) + " by " + std::to_string(t); });
    CHECK(r.first_time == kKeys);
    CHECK(r.rows.size() == static_cast<std::size_t>(kKeys));
    CHECK(r.refused == 11 * kKeys);   // all 12 workers ask for every key; 1 serve is recorded, 11 refused
}
