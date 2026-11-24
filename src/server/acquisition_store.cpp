// src/server/acquisition_store.cpp - see g2m/server/acquisition_store.h and docs/pipeline/acquisition.md.

#include "g2m/server/acquisition_store.h"

#include <sqlite3.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <mutex>
#include <set>
#include <system_error>

namespace g2m {
namespace {

constexpr int kSchemaVersion = 1;

const char* const kSchema = R"sql(
CREATE TABLE origin(
  hash BLOB PRIMARY KEY,
  size INTEGER NOT NULL,
  data BLOB,
  pinned INTEGER NOT NULL,
  stored_at INTEGER NOT NULL) WITHOUT ROWID;
CREATE INDEX origin_evict ON origin(pinned, stored_at);
CREATE TABLE origin_fetch(
  id INTEGER PRIMARY KEY,
  source_id TEXT NOT NULL,
  url TEXT NOT NULL,
  hash BLOB NOT NULL REFERENCES origin(hash),
  etag TEXT NOT NULL,
  status INTEGER NOT NULL,
  fetched_at INTEGER NOT NULL);
CREATE TABLE source_pin(
  id INTEGER PRIMARY KEY,
  source_id TEXT NOT NULL,
  identity BLOB NOT NULL,
  detail TEXT NOT NULL,
  created_at INTEGER NOT NULL,
  UNIQUE(source_id, identity));
CREATE TABLE world(
  id INTEGER PRIMARY KEY,
  versions TEXT NOT NULL,
  settings TEXT NOT NULL,
  world_id BLOB,
  sealed INTEGER NOT NULL,
  created_at INTEGER NOT NULL);
CREATE TABLE world_pin(
  world INTEGER NOT NULL REFERENCES world(id),
  source_id TEXT NOT NULL,
  pin INTEGER NOT NULL REFERENCES source_pin(id),
  PRIMARY KEY(world, source_id)) WITHOUT ROWID;
CREATE TRIGGER world_sealed_no_update BEFORE UPDATE ON world
  WHEN OLD.sealed = 1 BEGIN SELECT RAISE(ABORT, 'sealed world'); END;
CREATE TRIGGER world_sealed_no_delete BEFORE DELETE ON world
  WHEN OLD.sealed = 1 BEGIN SELECT RAISE(ABORT, 'sealed world'); END;
CREATE TRIGGER world_pin_sealed_no_insert BEFORE INSERT ON world_pin
  WHEN (SELECT sealed FROM world WHERE id = NEW.world) = 1 BEGIN SELECT RAISE(ABORT, 'sealed world'); END;
CREATE TRIGGER world_pin_sealed_no_update BEFORE UPDATE ON world_pin
  WHEN (SELECT sealed FROM world WHERE id = OLD.world) = 1 BEGIN SELECT RAISE(ABORT, 'sealed world'); END;
CREATE TRIGGER world_pin_sealed_no_delete BEFORE DELETE ON world_pin
  WHEN (SELECT sealed FROM world WHERE id = OLD.world) = 1 BEGIN SELECT RAISE(ABORT, 'sealed world'); END;
CREATE TABLE acquisition(
  seq INTEGER PRIMARY KEY AUTOINCREMENT,
  source_id TEXT NOT NULL,
  raw_key INTEGER NOT NULL,
  pin INTEGER NOT NULL REFERENCES source_pin(id),
  kind INTEGER NOT NULL,
  reason TEXT NOT NULL,
  created_at INTEGER NOT NULL,
  UNIQUE(source_id, raw_key));
CREATE TABLE acquisition_origin(
  seq INTEGER NOT NULL REFERENCES acquisition(seq),
  hash BLOB NOT NULL REFERENCES origin(hash),
  PRIMARY KEY(seq, hash)) WITHOUT ROWID;
CREATE TRIGGER acquisition_no_update BEFORE UPDATE ON acquisition BEGIN SELECT RAISE(ABORT, 'ledger is append-only'); END;
CREATE TRIGGER acquisition_no_delete BEFORE DELETE ON acquisition BEGIN SELECT RAISE(ABORT, 'ledger is append-only'); END;
CREATE TRIGGER acquisition_origin_no_update BEFORE UPDATE ON acquisition_origin BEGIN SELECT RAISE(ABORT, 'ledger is append-only'); END;
CREATE TRIGGER acquisition_origin_no_delete BEFORE DELETE ON acquisition_origin BEGIN SELECT RAISE(ABORT, 'ledger is append-only'); END;
CREATE TABLE served(
  world INTEGER NOT NULL REFERENCES world(id),
  layer TEXT NOT NULL,
  key INTEGER NOT NULL,
  etag BLOB NOT NULL,
  first_served_at INTEGER NOT NULL,
  PRIMARY KEY(world, layer, key)) WITHOUT ROWID;
PRAGMA user_version = 1;
)sql";

// Added with the served-tile ledger (increment 5); idempotent, run on every open so a store created before it gets them.
const char* const kServedSchema = R"sql(
CREATE TABLE IF NOT EXISTS served_source(
  world INTEGER NOT NULL,
  layer TEXT NOT NULL,
  key INTEGER NOT NULL,
  source_id TEXT NOT NULL,
  PRIMARY KEY(world, layer, key, source_id)) WITHOUT ROWID;
CREATE TABLE IF NOT EXISTS source_event(
  seq INTEGER PRIMARY KEY AUTOINCREMENT,
  source_id TEXT NOT NULL,
  pin INTEGER NOT NULL,
  kind TEXT NOT NULL,
  detail TEXT NOT NULL,
  created_at INTEGER NOT NULL,
  UNIQUE(source_id, pin, kind));
CREATE TRIGGER IF NOT EXISTS source_event_no_update BEFORE UPDATE ON source_event BEGIN SELECT RAISE(ABORT, 'source events are append-only'); END;
CREATE TRIGGER IF NOT EXISTS source_event_no_delete BEFORE DELETE ON source_event BEGIN SELECT RAISE(ABORT, 'source events are append-only'); END;
CREATE TRIGGER IF NOT EXISTS served_no_update BEFORE UPDATE ON served BEGIN SELECT RAISE(ABORT, 'served ledger is append-only'); END;
CREATE TRIGGER IF NOT EXISTS served_no_delete BEFORE DELETE ON served BEGIN SELECT RAISE(ABORT, 'served ledger is append-only'); END;
CREATE TRIGGER IF NOT EXISTS served_source_no_update BEFORE UPDATE ON served_source BEGIN SELECT RAISE(ABORT, 'served ledger is append-only'); END;
CREATE TRIGGER IF NOT EXISTS served_source_no_delete BEFORE DELETE ON served_source BEGIN SELECT RAISE(ABORT, 'served ledger is append-only'); END;
)sql";

std::string path_utf8(const std::filesystem::path& p) {
    const std::u8string u = p.u8string();
    return std::string(u.begin(), u.end());
}

std::string hex(const OriginHash& h) {
    static const char* d = "0123456789abcdef";
    std::string s;
    for (auto b : h) { s += d[b >> 4]; s += d[b & 15]; }
    return s;
}

OriginHash hash_of_blob(const void* p, int n) {
    OriginHash h{};
    if (p && n == 32) std::memcpy(h.data(), p, 32);
    return h;
}

void hash_str(Sha256& s, std::string_view v) {
    std::uint8_t len[8];
    for (int i = 0; i < 8; ++i) len[i] = static_cast<std::uint8_t>(static_cast<std::uint64_t>(v.size()) >> (8 * i));
    s.update(len, 8);
    s.update(v);
}

} // namespace

struct AcquisitionStore::Impl {
    AcquisitionStoreConfig cfg;
    std::filesystem::path blob_dir;
    sqlite3* db = nullptr;
    std::recursive_mutex mu;

    ~Impl() { if (db) sqlite3_close(db); }

    Error db_error(int rc, const char* what) const {
        const ErrorCode code = (rc == SQLITE_BUSY || rc == SQLITE_LOCKED) ? ErrorCode::Busy : ErrorCode::Io;
        return make_error(code, std::string("acquisition store: ") + what + ": " + (db ? sqlite3_errmsg(db) : sqlite3_errstr(rc)));
    }
    Result<void> exec(const char* sql) {
        const int rc = sqlite3_exec(db, sql, nullptr, nullptr, nullptr);
        if (rc != SQLITE_OK) return db_error(rc, sql);
        return {};
    }
    bool fault(std::string_view point) const { return cfg.fault && cfg.fault(point); }

    // A prepared statement, finalised at scope end.
    class Stmt {
    public:
        Stmt(Impl& impl, const char* sql) {
            rc_ = sqlite3_prepare_v2(impl.db, sql, -1, &s_, nullptr);
            if (rc_ != SQLITE_OK) s_ = nullptr;
        }
        ~Stmt() { if (s_) sqlite3_finalize(s_); }
        Stmt(const Stmt&) = delete;
        Stmt& operator=(const Stmt&) = delete;
        Stmt& text(int i, const std::string& v) { if (s_) sqlite3_bind_text(s_, i, v.data(), static_cast<int>(v.size()), SQLITE_TRANSIENT); return *this; }
        Stmt& blob(int i, const void* p, std::size_t n) {
            if (!s_) return *this;
            if (n == 0) sqlite3_bind_zeroblob(s_, i, 0); else sqlite3_bind_blob64(s_, i, p, n, SQLITE_TRANSIENT);
            return *this;
        }
        Stmt& hash(int i, const OriginHash& h) { return blob(i, h.data(), h.size()); }
        Stmt& null(int i) { if (s_) sqlite3_bind_null(s_, i); return *this; }
        Stmt& i64(int i, std::int64_t v) { if (s_) sqlite3_bind_int64(s_, i, v); return *this; }
        int step() { return s_ ? sqlite3_step(s_) : (rc_ == SQLITE_OK ? SQLITE_ERROR : rc_); }
        bool ok() const { return s_ != nullptr; }
        std::int64_t col_i64(int c) const { return sqlite3_column_int64(s_, c); }
        bool col_null(int c) const { return sqlite3_column_type(s_, c) == SQLITE_NULL; }
        std::string col_text(int c) const {
            const auto* p = reinterpret_cast<const char*>(sqlite3_column_text(s_, c));
            return p ? std::string(p, static_cast<std::size_t>(sqlite3_column_bytes(s_, c))) : std::string();
        }
        std::vector<std::uint8_t> col_blob(int c) const {
            const auto* p = static_cast<const std::uint8_t*>(sqlite3_column_blob(s_, c));
            const int n = sqlite3_column_bytes(s_, c);
            return p ? std::vector<std::uint8_t>(p, p + n) : std::vector<std::uint8_t>();
        }
        OriginHash col_hash(int c) const { return hash_of_blob(sqlite3_column_blob(s_, c), sqlite3_column_bytes(s_, c)); }
    private:
        sqlite3_stmt* s_ = nullptr;
        int rc_ = SQLITE_OK;
    };

    Result<void> run(Stmt& q, const char* what) {
        int rc = q.step();
        while (rc == SQLITE_ROW) rc = q.step();
        if (rc != SQLITE_DONE) return db_error(rc, what);
        return {};
    }

    class Txn {
    public:
        explicit Txn(Impl& impl) : impl_(impl) {}
        ~Txn() { if (open_) (void)impl_.exec("ROLLBACK"); }
        Result<void> begin() {
            if (auto r = impl_.exec("BEGIN IMMEDIATE"); !r) return r;
            open_ = true;
            return {};
        }
        Result<void> commit() {
            auto r = impl_.exec("COMMIT");
            if (r) open_ = false;
            return r;
        }
    private:
        Impl& impl_;
        bool open_ = false;
    };

    std::filesystem::path blob_path(const OriginHash& h) const {
        const std::string x = hex(h);
        return blob_dir / x.substr(0, 2) / x;
    }

    Result<void> write_blob_file(const OriginHash& h, std::span<const std::uint8_t> bytes) {
        const auto p = blob_path(h);
        std::error_code ec;
        if (std::filesystem::exists(p, ec)) return {};
        std::filesystem::create_directories(p.parent_path(), ec);
        if (ec) return make_error(ErrorCode::Io, "acquisition store: cannot create " + path_utf8(p.parent_path()));
        auto tmp = p;
        tmp += ".tmp";
        {
            std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
            if (!f) return make_error(ErrorCode::Io, "acquisition store: cannot write " + path_utf8(tmp));
            f.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
            f.flush();
            if (!f) return make_error(ErrorCode::Io, "acquisition store: short write " + path_utf8(tmp));
        }
        std::filesystem::rename(tmp, p, ec);
        if (ec) {
            std::error_code ec2;
            const bool there = std::filesystem::exists(p, ec2);
            std::filesystem::remove(tmp, ec2);
            if (!there) return make_error(ErrorCode::Io, "acquisition store: cannot rename " + path_utf8(tmp));
        }
        return {};
    }

    // ---- unlocked cores ----------------------------------------------------------------------------------------
    Result<OriginHash> put_origin_impl(std::span<const std::uint8_t> bytes, std::int64_t at) {
        const OriginHash h = Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(bytes.data()), bytes.size()));
        {
            Stmt q(*this, "SELECT 1 FROM origin WHERE hash = ?1");
            q.hash(1, h);
            const int rc = q.step();
            if (rc == SQLITE_ROW) return h;
            if (rc != SQLITE_DONE) return db_error(rc, "origin lookup");
        }
        const bool inl = bytes.size() <= static_cast<std::size_t>(std::max(0, cfg.inline_max_bytes));
        if (!inl) {
            if (auto r = write_blob_file(h, bytes); !r) return r.error();
        }
        Stmt q(*this, "INSERT INTO origin(hash, size, data, pinned, stored_at) VALUES(?1, ?2, ?3, 0, ?4)");
        q.hash(1, h).i64(2, static_cast<std::int64_t>(bytes.size()));
        if (inl) q.blob(3, bytes.data(), bytes.size()); else q.null(3);
        q.i64(4, at);
        if (auto r = run(q, "origin insert"); !r) return r.error();
        return h;
    }

    Result<std::optional<std::vector<std::uint8_t>>> get_origin_impl(const OriginHash& h) {
        Stmt q(*this, "SELECT size, data FROM origin WHERE hash = ?1");
        q.hash(1, h);
        const int rc = q.step();
        if (rc == SQLITE_DONE) return std::optional<std::vector<std::uint8_t>>{};
        if (rc != SQLITE_ROW) return db_error(rc, "origin read");
        const auto size = static_cast<std::uint64_t>(q.col_i64(0));
        std::vector<std::uint8_t> data;
        if (!q.col_null(1)) {
            data = q.col_blob(1);
        } else {
            std::ifstream f(blob_path(h), std::ios::binary);
            if (!f) return make_error(ErrorCode::HashMismatch, "acquisition store: origin blob file missing " + hex(h));
            data.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
        }
        const OriginHash again = Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(data.data()), data.size()));
        if (data.size() != size || again != h)
            return make_error(ErrorCode::HashMismatch, "acquisition store: origin blob corrupt " + hex(h));
        return std::optional<std::vector<std::uint8_t>>(std::move(data));
    }

    Result<std::vector<LedgerEntry>> read_ledger(const char* sql, std::int64_t a, std::int64_t b, const std::string* source,
                                                 const std::uint64_t* key) {
        std::vector<LedgerEntry> out;
        {
            Stmt q(*this, sql);
            if (source) q.text(1, *source).i64(2, static_cast<std::int64_t>(*key)); else q.i64(1, a).i64(2, b);
            int rc;
            while ((rc = q.step()) == SQLITE_ROW) {
                LedgerEntry e;
                e.seq = q.col_i64(0);
                e.source_id = q.col_text(1);
                e.raw_key = static_cast<std::uint64_t>(q.col_i64(2));
                e.pin_id = q.col_i64(3);
                e.kind = static_cast<AcquisitionKind>(q.col_i64(4));
                e.reason = q.col_text(5);
                e.created_at = q.col_i64(6);
                out.push_back(std::move(e));
            }
            if (rc != SQLITE_DONE) return db_error(rc, "ledger read");
        }
        for (auto& e : out) {
            Stmt q(*this, "SELECT hash FROM acquisition_origin WHERE seq = ?1 ORDER BY hash");
            q.i64(1, e.seq);
            int rc;
            while ((rc = q.step()) == SQLITE_ROW) e.origins.push_back(q.col_hash(0));
            if (rc != SQLITE_DONE) return db_error(rc, "ledger origins");
        }
        return out;
    }

    Result<OriginHash> compute_world_id_impl(std::int64_t world) {
        std::string versions, settings;
        {
            Stmt q(*this, "SELECT versions, settings FROM world WHERE id = ?1");
            q.i64(1, world);
            const int rc = q.step();
            if (rc == SQLITE_DONE) return make_error(ErrorCode::NotFound, "acquisition store: no such world");
            if (rc != SQLITE_ROW) return db_error(rc, "world read");
            versions = q.col_text(0);
            settings = q.col_text(1);
        }
        Sha256 s;
        hash_str(s, "g2m.world/1");
        hash_str(s, versions);
        hash_str(s, settings);
        Stmt q(*this, "SELECT wp.source_id, p.identity FROM world_pin wp JOIN source_pin p ON p.id = wp.pin "
                      "WHERE wp.world = ?1 ORDER BY wp.source_id");
        q.i64(1, world);
        int rc;
        while ((rc = q.step()) == SQLITE_ROW) {
            hash_str(s, q.col_text(0));
            const OriginHash id = q.col_hash(1);
            s.update(id.data(), id.size());
        }
        if (rc != SQLITE_DONE) return db_error(rc, "world pins");
        return s.finish();
    }
};

AcquisitionStore::AcquisitionStore(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
AcquisitionStore::~AcquisitionStore() = default;

Result<std::unique_ptr<AcquisitionStore>> AcquisitionStore::open(const AcquisitionStoreConfig& config) {
    auto impl = std::make_unique<Impl>();
    impl->cfg = config;
    impl->blob_dir = config.dir / "origin_blobs";
    std::error_code ec;
    std::filesystem::create_directories(config.dir, ec);
    if (ec) return make_error(ErrorCode::Io, "acquisition store: cannot create " + path_utf8(config.dir));
    const std::string db_path = path_utf8(config.dir / "acquisition.sqlite3");
    const int rc = sqlite3_open_v2(db_path.c_str(), &impl->db, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_NOMUTEX, nullptr);
    if (rc != SQLITE_OK) return impl->db_error(rc, "open");
    sqlite3_busy_timeout(impl->db, config.busy_timeout_ms);
    sqlite3_extended_result_codes(impl->db, 0);
    if (auto r = impl->exec("PRAGMA journal_mode = WAL"); !r) return r.error();
    if (auto r = impl->exec("PRAGMA synchronous = NORMAL"); !r) return r.error();
    if (auto r = impl->exec("PRAGMA foreign_keys = ON"); !r) return r.error();
    {
        Impl::Txn txn(*impl);
        if (auto r = txn.begin(); !r) return r.error();
        std::int64_t version = 0;
        {
            Impl::Stmt q(*impl, "PRAGMA user_version");
            if (q.step() != SQLITE_ROW) return impl->db_error(SQLITE_ERROR, "user_version");
            version = q.col_i64(0);
        }
        if (version == 0) {
            if (auto r = impl->exec(kSchema); !r) return r.error();
        } else if (version != kSchemaVersion) {
            return make_error(ErrorCode::Unsupported, "acquisition store: schema version " + std::to_string(version));
        }
        if (auto r = impl->exec(kServedSchema); !r) return r.error();
        if (auto r = txn.commit(); !r) return r.error();
    }
    return std::unique_ptr<AcquisitionStore>(new AcquisitionStore(std::move(impl)));
}

// ---- origin ---------------------------------------------------------------------------------------------------

Result<OriginHash> AcquisitionStore::put_origin_file(const std::filesystem::path& file, std::int64_t at) {
    std::lock_guard lock(impl_->mu);
    std::error_code ec;
    const auto size = std::filesystem::file_size(file, ec);
    if (ec) return make_error(ErrorCode::Io, "acquisition store: cannot stat " + path_utf8(file));
    Sha256 sha;
    {
        std::ifstream f(file, std::ios::binary);
        if (!f) return make_error(ErrorCode::Io, "acquisition store: cannot read " + path_utf8(file));
        std::vector<char> buf(1 << 20);
        while (f) {
            f.read(buf.data(), static_cast<std::streamsize>(buf.size()));
            if (f.gcount() > 0) sha.update(buf.data(), static_cast<std::size_t>(f.gcount()));
        }
    }
    const OriginHash h = sha.finish();
    {
        Impl::Stmt q(*impl_, "SELECT 1 FROM origin WHERE hash = ?1");
        q.hash(1, h);
        const int rc = q.step();
        if (rc == SQLITE_ROW) { std::filesystem::remove(file, ec); return h; }
        if (rc != SQLITE_DONE) return impl_->db_error(rc, "origin lookup");
    }
    if (size <= static_cast<std::uintmax_t>(std::max(0, impl_->cfg.inline_max_bytes))) {
        std::ifstream f(file, std::ios::binary);
        std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        f.close();
        auto r = impl_->put_origin_impl(bytes, at);
        if (!r) return r.error();
        std::filesystem::remove(file, ec);
        return *r;
    }
    const auto p = impl_->blob_path(h);
    std::filesystem::create_directories(p.parent_path(), ec);
    if (ec) return make_error(ErrorCode::Io, "acquisition store: cannot create " + path_utf8(p.parent_path()));
    if (!std::filesystem::exists(p, ec)) {
        std::filesystem::rename(file, p, ec);
        if (ec) {
            ec.clear();
            std::filesystem::copy_file(file, p, std::filesystem::copy_options::overwrite_existing, ec);
            if (ec) return make_error(ErrorCode::Io, "acquisition store: cannot move " + path_utf8(file) + " into the store");
            std::filesystem::remove(file, ec);
        }
    } else {
        std::filesystem::remove(file, ec);
    }
    Impl::Stmt q(*impl_, "INSERT INTO origin(hash, size, data, pinned, stored_at) VALUES(?1, ?2, ?3, 0, ?4)");
    q.hash(1, h).i64(2, static_cast<std::int64_t>(size));
    q.null(3);
    q.i64(4, at);
    if (auto r = impl_->run(q, "origin insert"); !r) return r.error();
    return h;
}

Result<std::optional<std::filesystem::path>> AcquisitionStore::origin_file_path(const OriginHash& hash) {
    std::lock_guard lock(impl_->mu);
    Impl::Stmt q(*impl_, "SELECT data IS NULL FROM origin WHERE hash = ?1");
    q.hash(1, hash);
    const int rc = q.step();
    if (rc == SQLITE_DONE) return std::optional<std::filesystem::path>{};
    if (rc != SQLITE_ROW) return impl_->db_error(rc, "origin lookup");
    if (q.col_i64(0) == 0) return std::optional<std::filesystem::path>{};
    return std::optional<std::filesystem::path>(impl_->blob_path(hash));
}

Result<OriginHash> AcquisitionStore::put_origin(std::span<const std::uint8_t> bytes, std::int64_t at) {
    std::lock_guard lock(impl_->mu);
    return impl_->put_origin_impl(bytes, at);
}

Result<std::optional<std::vector<std::uint8_t>>> AcquisitionStore::get_origin(const OriginHash& hash) {
    std::lock_guard lock(impl_->mu);
    return impl_->get_origin_impl(hash);
}

Result<std::vector<OriginInfo>> AcquisitionStore::list_origin() {
    std::lock_guard lock(impl_->mu);
    Impl::Stmt q(*impl_, "SELECT hash, size, data IS NOT NULL, pinned FROM origin ORDER BY hash");
    std::vector<OriginInfo> out;
    int rc;
    while ((rc = q.step()) == SQLITE_ROW) {
        OriginInfo i;
        i.hash = q.col_hash(0);
        i.size = static_cast<std::uint64_t>(q.col_i64(1));
        i.inline_in_db = q.col_i64(2) != 0;
        i.pinned = q.col_i64(3) != 0;
        out.push_back(i);
    }
    if (rc != SQLITE_DONE) return impl_->db_error(rc, "origin list");
    return out;
}

Result<std::int64_t> AcquisitionStore::record_fetch(const std::string& source_id, const std::string& url, const OriginHash& hash,
                                                    const std::string& etag, int http_status, std::int64_t at) {
    std::lock_guard lock(impl_->mu);
    if (source_id.empty() || url.empty()) return make_error(ErrorCode::InvalidArgument, "acquisition store: fetch needs source id and url");
    Impl::Stmt q(*impl_, "INSERT INTO origin_fetch(source_id, url, hash, etag, status, fetched_at) VALUES(?1, ?2, ?3, ?4, ?5, ?6)");
    q.text(1, source_id).text(2, url).hash(3, hash).text(4, etag).i64(5, http_status).i64(6, at);
    if (auto r = impl_->run(q, "fetch insert"); !r) return r.error();
    return static_cast<std::int64_t>(sqlite3_last_insert_rowid(impl_->db));
}

Result<std::optional<OriginHash>> AcquisitionStore::latest_fetch(const std::string& source_id, const std::string& url) {
    std::lock_guard lock(impl_->mu);
    Impl::Stmt q(*impl_, "SELECT hash FROM origin_fetch WHERE source_id = ?1 AND url = ?2 ORDER BY id DESC LIMIT 1");
    q.text(1, source_id).text(2, url);
    const int rc = q.step();
    if (rc == SQLITE_ROW) return std::optional<OriginHash>(q.col_hash(0));
    if (rc != SQLITE_DONE) return impl_->db_error(rc, "latest fetch");
    return std::optional<OriginHash>{};
}

Result<void> AcquisitionStore::pin_origin(const OriginHash& hash) {
    std::lock_guard lock(impl_->mu);
    {
        Impl::Stmt q(*impl_, "SELECT 1 FROM origin WHERE hash = ?1");
        q.hash(1, hash);
        if (q.step() != SQLITE_ROW) return make_error(ErrorCode::NotFound, "acquisition store: pin_origin: no such blob");
    }
    Impl::Stmt p(*impl_, "UPDATE origin SET pinned = 1 WHERE hash = ?1");
    p.hash(1, hash);
    return impl_->run(p, "origin pin");
}

Result<std::uint64_t> AcquisitionStore::evict_unpinned(std::uint64_t target_bytes) {
    std::lock_guard lock(impl_->mu);
    struct Row { OriginHash h; std::uint64_t size; bool inl; };
    std::vector<Row> rows;
    std::uint64_t total = 0;
    {
        Impl::Stmt q(*impl_, "SELECT hash, size, data IS NOT NULL FROM origin WHERE pinned = 0 ORDER BY stored_at, hash");
        int rc;
        while ((rc = q.step()) == SQLITE_ROW) {
            rows.push_back({q.col_hash(0), static_cast<std::uint64_t>(q.col_i64(1)), q.col_i64(2) != 0});
            total += rows.back().size;
        }
        if (rc != SQLITE_DONE) return impl_->db_error(rc, "evict scan");
    }
    std::uint64_t removed = 0;
    for (const auto& r : rows) {
        if (total <= target_bytes) break;
        {
            // origin_fetch rows reference the blob; a fetch record of an evicted blob goes with it.
            Impl::Stmt d1(*impl_, "DELETE FROM origin_fetch WHERE hash = ?1");
            d1.hash(1, r.h);
            if (auto x = impl_->run(d1, "evict fetch"); !x) return x.error();
            Impl::Stmt d2(*impl_, "DELETE FROM origin WHERE hash = ?1 AND pinned = 0");
            d2.hash(1, r.h);
            if (auto x = impl_->run(d2, "evict origin"); !x) return x.error();
        }
        if (!r.inl) {
            std::error_code ec;
            std::filesystem::remove(impl_->blob_path(r.h), ec);
        }
        total -= r.size;
        removed += r.size;
    }
    return removed;
}

// ---- pins and worlds ------------------------------------------------------------------------------------------

Result<SourcePin> AcquisitionStore::put_source_pin(const std::string& source_id, const OriginHash& identity,
                                                   const std::string& detail, std::int64_t at) {
    std::lock_guard lock(impl_->mu);
    if (source_id.empty()) return make_error(ErrorCode::InvalidArgument, "acquisition store: pin needs a source id");
    {
        Impl::Stmt q(*impl_, "INSERT OR IGNORE INTO source_pin(source_id, identity, detail, created_at) VALUES(?1, ?2, ?3, ?4)");
        q.text(1, source_id).hash(2, identity).text(3, detail).i64(4, at);
        if (auto r = impl_->run(q, "pin insert"); !r) return r.error();
    }
    Impl::Stmt q(*impl_, "SELECT id, detail, created_at FROM source_pin WHERE source_id = ?1 AND identity = ?2");
    q.text(1, source_id).hash(2, identity);
    if (q.step() != SQLITE_ROW) return impl_->db_error(SQLITE_ERROR, "pin read");
    SourcePin p;
    p.id = q.col_i64(0);
    p.source_id = source_id;
    p.identity = identity;
    p.detail = q.col_text(1);
    p.created_at = q.col_i64(2);
    return p;
}

Result<std::optional<SourcePin>> AcquisitionStore::get_source_pin(std::int64_t id) {
    std::lock_guard lock(impl_->mu);
    Impl::Stmt q(*impl_, "SELECT source_id, identity, detail, created_at FROM source_pin WHERE id = ?1");
    q.i64(1, id);
    const int rc = q.step();
    if (rc == SQLITE_DONE) return std::optional<SourcePin>{};
    if (rc != SQLITE_ROW) return impl_->db_error(rc, "pin read");
    SourcePin p;
    p.id = id;
    p.source_id = q.col_text(0);
    p.identity = q.col_hash(1);
    p.detail = q.col_text(2);
    p.created_at = q.col_i64(3);
    return std::optional<SourcePin>(p);
}

Result<WorldInfo> AcquisitionStore::create_world(const std::string& versions, const std::string& settings, std::int64_t at) {
    std::lock_guard lock(impl_->mu);
    Impl::Stmt q(*impl_, "INSERT INTO world(versions, settings, world_id, sealed, created_at) VALUES(?1, ?2, NULL, 0, ?3)");
    q.text(1, versions).text(2, settings).i64(3, at);
    if (auto r = impl_->run(q, "world insert"); !r) return r.error();
    WorldInfo w;
    w.id = sqlite3_last_insert_rowid(impl_->db);
    w.versions = versions;
    w.settings = settings;
    w.created_at = at;
    return w;
}

Result<void> AcquisitionStore::add_world_pin(std::int64_t world, const SourcePin& pin) {
    std::lock_guard lock(impl_->mu);
    Impl::Stmt q(*impl_, "INSERT INTO world_pin(world, source_id, pin) VALUES(?1, ?2, ?3)");
    q.i64(1, world).text(2, pin.source_id).i64(3, pin.id);
    const int rc = q.step();
    if (rc == SQLITE_DONE) return {};
    return make_error(ErrorCode::InvalidArgument, std::string("acquisition store: cannot add world pin: ") + sqlite3_errmsg(impl_->db));
}

Result<OriginHash> AcquisitionStore::compute_world_id(std::int64_t world) {
    std::lock_guard lock(impl_->mu);
    return impl_->compute_world_id_impl(world);
}

Result<OriginHash> AcquisitionStore::seal_world(std::int64_t world) {
    std::lock_guard lock(impl_->mu);
    Impl::Txn txn(*impl_);
    if (auto r = txn.begin(); !r) return r.error();
    {
        Impl::Stmt q(*impl_, "SELECT sealed FROM world WHERE id = ?1");
        q.i64(1, world);
        if (q.step() != SQLITE_ROW) return make_error(ErrorCode::NotFound, "acquisition store: no such world");
        if (q.col_i64(0) != 0) return make_error(ErrorCode::InvalidArgument, "acquisition store: world already sealed");
    }
    auto id = impl_->compute_world_id_impl(world);
    if (!id) return id.error();
    Impl::Stmt u(*impl_, "UPDATE world SET world_id = ?2, sealed = 1 WHERE id = ?1");
    u.i64(1, world).hash(2, *id);
    if (auto r = impl_->run(u, "world seal"); !r) return r.error();
    if (auto r = txn.commit(); !r) return r.error();
    return *id;
}

Result<std::optional<WorldInfo>> AcquisitionStore::get_world(std::int64_t world) {
    std::lock_guard lock(impl_->mu);
    Impl::Stmt q(*impl_, "SELECT versions, settings, world_id, sealed, created_at FROM world WHERE id = ?1");
    q.i64(1, world);
    const int rc = q.step();
    if (rc == SQLITE_DONE) return std::optional<WorldInfo>{};
    if (rc != SQLITE_ROW) return impl_->db_error(rc, "world read");
    WorldInfo w;
    w.id = world;
    w.versions = q.col_text(0);
    w.settings = q.col_text(1);
    if (!q.col_null(2)) w.world_id = q.col_hash(2);
    w.sealed = q.col_i64(3) != 0;
    w.created_at = q.col_i64(4);
    return std::optional<WorldInfo>(std::move(w));
}

Result<std::vector<SourcePin>> AcquisitionStore::world_pins(std::int64_t world) {
    std::lock_guard lock(impl_->mu);
    Impl::Stmt q(*impl_, "SELECT p.id, p.source_id, p.identity, p.detail, p.created_at FROM world_pin wp "
                         "JOIN source_pin p ON p.id = wp.pin WHERE wp.world = ?1 ORDER BY p.source_id");
    q.i64(1, world);
    std::vector<SourcePin> out;
    int rc;
    while ((rc = q.step()) == SQLITE_ROW) {
        SourcePin p;
        p.id = q.col_i64(0);
        p.source_id = q.col_text(1);
        p.identity = q.col_hash(2);
        p.detail = q.col_text(3);
        p.created_at = q.col_i64(4);
        out.push_back(std::move(p));
    }
    if (rc != SQLITE_DONE) return impl_->db_error(rc, "world pins");
    return out;
}

// ---- ledger ---------------------------------------------------------------------------------------------------

namespace {
const char* const kLedgerSelectKey =
    "SELECT seq, source_id, raw_key, pin, kind, reason, created_at FROM acquisition WHERE source_id = ?1 AND raw_key = ?2";
const char* const kLedgerSelectAfter =
    "SELECT seq, source_id, raw_key, pin, kind, reason, created_at FROM acquisition WHERE seq > ?1 ORDER BY seq LIMIT ?2";
} // namespace

Result<AppendOutcome> AcquisitionStore::append_ledger(const LedgerRequest& request, std::span<const OriginHash> origins) {
    std::lock_guard lock(impl_->mu);
    if (request.source_id.empty()) return make_error(ErrorCode::InvalidArgument, "acquisition store: ledger entry needs a source id");
    std::vector<OriginHash> sorted(origins.begin(), origins.end());
    std::sort(sorted.begin(), sorted.end());
    sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());
    if (request.kind == AcquisitionKind::Data && sorted.empty())
        return make_error(ErrorCode::InvalidArgument, "acquisition store: a data entry needs at least one origin blob");
    if (request.kind == AcquisitionKind::Tombstone && (!sorted.empty() || request.reason.empty()))
        return make_error(ErrorCode::InvalidArgument, "acquisition store: a tombstone needs a reason and no origin blobs");

    Impl::Txn txn(*impl_);
    if (auto r = txn.begin(); !r) return r.error();

    {
        const std::uint64_t key = request.raw_key;
        auto existing = impl_->read_ledger(kLedgerSelectKey, 0, 0, &request.source_id, &key);
        if (!existing) return existing.error();
        if (!existing->empty()) {
            const LedgerEntry& e = existing->front();
            if (e.pin_id == request.pin_id && e.kind == request.kind && e.origins == sorted) return AppendOutcome::AlreadyPresent;
            return make_error(ErrorCode::HashMismatch, "acquisition store: key " + std::to_string(request.raw_key) + " of source '" +
                                                           request.source_id + "' is already in the ledger with different content; never re-imported");
        }
    }
    for (const auto& h : sorted) {
        Impl::Stmt q(*impl_, "SELECT 1 FROM origin WHERE hash = ?1");
        q.hash(1, h);
        const int rc = q.step();
        if (rc == SQLITE_DONE) return make_error(ErrorCode::NotFound, "acquisition store: ledger origin blob " + hex(h) + " is not in the origin store");
        if (rc != SQLITE_ROW) return impl_->db_error(rc, "origin check");
    }
    std::int64_t seq = 0;
    {
        Impl::Stmt q(*impl_, "INSERT INTO acquisition(source_id, raw_key, pin, kind, reason, created_at) VALUES(?1, ?2, ?3, ?4, ?5, ?6)");
        q.text(1, request.source_id).i64(2, static_cast<std::int64_t>(request.raw_key)).i64(3, request.pin_id)
            .i64(4, static_cast<std::int64_t>(request.kind)).text(5, request.reason).i64(6, request.created_at);
        if (q.step() != SQLITE_DONE)
            return make_error(ErrorCode::InvalidArgument, std::string("acquisition store: ledger insert: ") + sqlite3_errmsg(impl_->db));
        seq = sqlite3_last_insert_rowid(impl_->db);
    }
    for (const auto& h : sorted) {
        Impl::Stmt q(*impl_, "INSERT INTO acquisition_origin(seq, hash) VALUES(?1, ?2)");
        q.i64(1, seq).hash(2, h);
        if (auto r = impl_->run(q, "ledger origin insert"); !r) return r.error();
        Impl::Stmt p(*impl_, "UPDATE origin SET pinned = 1 WHERE hash = ?1");
        p.hash(1, h);
        if (auto r = impl_->run(p, "origin pin"); !r) return r.error();
    }
    if (auto r = txn.commit(); !r) return r.error();
    return AppendOutcome::Inserted;
}

Result<std::optional<LedgerEntry>> AcquisitionStore::find_ledger(const std::string& source_id, std::uint64_t raw_key) {
    std::lock_guard lock(impl_->mu);
    auto v = impl_->read_ledger(kLedgerSelectKey, 0, 0, &source_id, &raw_key);
    if (!v) return v.error();
    if (v->empty()) return std::optional<LedgerEntry>{};
    return std::optional<LedgerEntry>(std::move(v->front()));
}

Result<std::vector<LedgerEntry>> AcquisitionStore::ledger(std::int64_t after_seq, std::size_t limit) {
    std::lock_guard lock(impl_->mu);
    return impl_->read_ledger(kLedgerSelectAfter, after_seq, static_cast<std::int64_t>(limit), nullptr, nullptr);
}

Result<LedgerEntry> AcquisitionStore::commit_acquisition(const LedgerRequest& request, std::span<const Blob> blobs, std::int64_t at,
                                                         const std::function<Result<void>(const LedgerEntry&)>& apply) {
    std::lock_guard lock(impl_->mu);
    std::vector<OriginHash> hashes;
    for (const auto& b : blobs) {
        auto h = impl_->put_origin_impl(b.bytes, at);
        if (!h) return h.error();
        hashes.push_back(*h);
    }
    if (impl_->fault("after_blobs")) return make_error(ErrorCode::Io, "acquisition store: injected fault after_blobs");
    auto outcome = append_ledger(request, hashes);
    if (!outcome) return outcome.error();
    if (impl_->fault("after_ledger")) return make_error(ErrorCode::Io, "acquisition store: injected fault after_ledger");
    auto entry = find_ledger(request.source_id, request.raw_key);
    if (!entry) return entry.error();
    if (!*entry) return make_error(ErrorCode::Io, "acquisition store: ledger row vanished");
    if (apply) {
        if (auto r = apply(**entry); !r) return r.error();
    }
    return std::move(**entry);
}

Result<Reconciliation> AcquisitionStore::reconcile(const std::function<bool(const LedgerEntry&)>& source_has,
                                                   std::span<const SourceRowKey> source_rows) {
    std::lock_guard lock(impl_->mu);
    Reconciliation out;
    std::set<std::pair<std::string, std::uint64_t>> in_ledger;
    std::int64_t after = 0;
    for (;;) {
        auto page = impl_->read_ledger(kLedgerSelectAfter, after, 1000, nullptr, nullptr);
        if (!page) return page.error();
        if (page->empty()) break;
        for (auto& e : *page) {
            after = e.seq;
            in_ledger.insert({e.source_id, e.raw_key});
            for (const auto& h : e.origins) {
                auto bytes = impl_->get_origin_impl(h);
                if (!bytes) return bytes.error();
                if (!*bytes) return make_error(ErrorCode::HashMismatch, "acquisition store: ledger entry " + std::to_string(e.seq) +
                                                                            " references a missing origin blob " + hex(h));
            }
            if (source_has && !source_has(e)) out.missing_source_rows.push_back(std::move(e));
        }
    }
    for (const auto& row : source_rows) {
        if (!in_ledger.count({row.source_id, row.raw_key}))
            return make_error(ErrorCode::Malformed, "acquisition store: source-store row (" + row.source_id + ", " + std::to_string(row.raw_key) +
                                                        ") has no ledger entry");
    }
    return out;
}

// ---- source events ----------------------------------------------------------------------------------------------

Result<AppendOutcome> AcquisitionStore::record_source_event(const std::string& source_id, std::int64_t pin_id, const std::string& kind,
                                                            const std::string& detail, std::int64_t at) {
    std::lock_guard lock(impl_->mu);
    if (source_id.empty() || kind.empty()) return make_error(ErrorCode::InvalidArgument, "acquisition store: a source event needs a source id and a kind");
    Impl::Stmt q(*impl_, "INSERT OR IGNORE INTO source_event(source_id, pin, kind, detail, created_at) VALUES(?1, ?2, ?3, ?4, ?5)");
    q.text(1, source_id).i64(2, pin_id).text(3, kind).text(4, detail).i64(5, at);
    if (auto r = impl_->run(q, "source event insert"); !r) return r.error();
    return sqlite3_changes(impl_->db) == 1 ? AppendOutcome::Inserted : AppendOutcome::AlreadyPresent;
}

Result<std::vector<SourceEvent>> AcquisitionStore::source_events(const std::string& source_id) {
    std::lock_guard lock(impl_->mu);
    Impl::Stmt q(*impl_, "SELECT seq, pin, kind, detail, created_at FROM source_event WHERE source_id = ?1 ORDER BY seq");
    q.text(1, source_id);
    std::vector<SourceEvent> out;
    int rc;
    while ((rc = q.step()) == SQLITE_ROW) {
        SourceEvent e;
        e.seq = q.col_i64(0);
        e.source_id = source_id;
        e.pin_id = q.col_i64(1);
        e.kind = q.col_text(2);
        e.detail = q.col_text(3);
        e.created_at = q.col_i64(4);
        out.push_back(std::move(e));
    }
    if (rc != SQLITE_DONE) return impl_->db_error(rc, "source events read");
    return out;
}

// ---- served-tile ledger -----------------------------------------------------------------------------------------

Result<ServedOutcome> AcquisitionStore::record_served(std::int64_t world, const std::string& layer, std::uint64_t key, const OriginHash& etag,
                                                      std::span<const std::string> sources, std::int64_t at) {
    std::lock_guard lock(impl_->mu);
    Impl::Txn txn(*impl_);
    if (auto r = txn.begin(); !r) return r.error();
    {
        Impl::Stmt q(*impl_, "SELECT sealed FROM world WHERE id = ?1");
        q.i64(1, world);
        const int rc = q.step();
        if (rc == SQLITE_DONE) return make_error(ErrorCode::NotFound, "acquisition store: no such world");
        if (rc != SQLITE_ROW) return impl_->db_error(rc, "world read");
        if (q.col_i64(0) == 0) return make_error(ErrorCode::InvalidArgument, "acquisition store: tiles are served only from a sealed world");
    }
    {
        Impl::Stmt q(*impl_, "SELECT etag FROM served WHERE world = ?1 AND layer = ?2 AND key = ?3");
        q.i64(1, world).text(2, layer).i64(3, static_cast<std::int64_t>(key));
        const int rc = q.step();
        if (rc == SQLITE_ROW) {
            if (q.col_hash(0) == etag) return ServedOutcome::AlreadyServed;
            return make_error(ErrorCode::HashMismatch, "acquisition store: key " + std::to_string(key) + " of layer '" + layer +
                                                           "' was served with different content; a served key is never changed");
        }
        if (rc != SQLITE_DONE) return impl_->db_error(rc, "served read");
    }
    {
        Impl::Stmt q(*impl_, "INSERT INTO served(world, layer, key, etag, first_served_at) VALUES(?1, ?2, ?3, ?4, ?5)");
        q.i64(1, world).text(2, layer).i64(3, static_cast<std::int64_t>(key)).hash(4, etag).i64(5, at);
        if (auto r = impl_->run(q, "served insert"); !r) return r.error();
    }
    std::vector<std::string> sorted(sources.begin(), sources.end());
    std::sort(sorted.begin(), sorted.end());
    sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());
    for (const auto& src : sorted) {
        Impl::Stmt q(*impl_, "INSERT INTO served_source(world, layer, key, source_id) VALUES(?1, ?2, ?3, ?4)");
        q.i64(1, world).text(2, layer).i64(3, static_cast<std::int64_t>(key)).text(4, src);
        if (auto r = impl_->run(q, "served source insert"); !r) return r.error();
    }
    if (auto r = txn.commit(); !r) return r.error();
    return ServedOutcome::Recorded;
}

Result<std::optional<ServedRecord>> AcquisitionStore::find_served(std::int64_t world, const std::string& layer, std::uint64_t key) {
    std::lock_guard lock(impl_->mu);
    ServedRecord r;
    {
        Impl::Stmt q(*impl_, "SELECT etag, first_served_at FROM served WHERE world = ?1 AND layer = ?2 AND key = ?3");
        q.i64(1, world).text(2, layer).i64(3, static_cast<std::int64_t>(key));
        const int rc = q.step();
        if (rc == SQLITE_DONE) return std::optional<ServedRecord>{};
        if (rc != SQLITE_ROW) return impl_->db_error(rc, "served read");
        r.world = world;
        r.layer = layer;
        r.key = key;
        r.etag = q.col_hash(0);
        r.first_served_at = q.col_i64(1);
    }
    Impl::Stmt q(*impl_, "SELECT source_id FROM served_source WHERE world = ?1 AND layer = ?2 AND key = ?3 ORDER BY source_id");
    q.i64(1, world).text(2, layer).i64(3, static_cast<std::int64_t>(key));
    int rc;
    while ((rc = q.step()) == SQLITE_ROW) r.sources.push_back(q.col_text(0));
    if (rc != SQLITE_DONE) return impl_->db_error(rc, "served sources read");
    return std::optional<ServedRecord>(std::move(r));
}

Result<std::vector<ServedRecord>> AcquisitionStore::list_served(std::int64_t world) {
    std::lock_guard lock(impl_->mu);
    std::vector<ServedRecord> out;
    {
        Impl::Stmt q(*impl_, "SELECT layer, key, etag, first_served_at FROM served WHERE world = ?1 ORDER BY layer, key");
        q.i64(1, world);
        int rc;
        while ((rc = q.step()) == SQLITE_ROW) {
            ServedRecord r;
            r.world = world;
            r.layer = q.col_text(0);
            r.key = static_cast<std::uint64_t>(q.col_i64(1));
            r.etag = q.col_hash(2);
            r.first_served_at = q.col_i64(3);
            out.push_back(std::move(r));
        }
        if (rc != SQLITE_DONE) return impl_->db_error(rc, "served list");
    }
    Impl::Stmt q(*impl_, "SELECT layer, key, source_id FROM served_source WHERE world = ?1 ORDER BY layer, key, source_id");
    q.i64(1, world);
    std::size_t at = 0;
    int rc;
    while ((rc = q.step()) == SQLITE_ROW) {
        const std::string layer = q.col_text(0);
        const auto key = static_cast<std::uint64_t>(q.col_i64(1));
        while (at < out.size() && (out[at].layer != layer || out[at].key != key)) ++at;
        if (at == out.size()) return make_error(ErrorCode::Malformed, "acquisition store: served source row without a served row");
        out[at].sources.push_back(q.col_text(2));
    }
    if (rc != SQLITE_DONE) return impl_->db_error(rc, "served sources list");
    return out;
}

Result<std::vector<std::string>> AcquisitionStore::served_sources(std::int64_t world, const std::string& layer, std::span<const std::uint64_t> keys) {
    std::lock_guard lock(impl_->mu);
    std::vector<std::string> out;
    const auto collect = [&](Impl::Stmt& q) -> Result<void> {
        int rc;
        while ((rc = q.step()) == SQLITE_ROW) out.push_back(q.col_text(0));
        if (rc != SQLITE_DONE) return impl_->db_error(rc, "served sources");
        return {};
    };
    if (keys.empty()) {
        Impl::Stmt q(*impl_, "SELECT DISTINCT source_id FROM served_source WHERE world = ?1 AND layer = ?2");
        q.i64(1, world).text(2, layer);
        if (auto r = collect(q); !r) return r.error();
    } else {
        for (const std::uint64_t k : keys) {
            Impl::Stmt q(*impl_, "SELECT source_id FROM served_source WHERE world = ?1 AND layer = ?2 AND key = ?3");
            q.i64(1, world).text(2, layer).i64(3, static_cast<std::int64_t>(k));
            if (auto r = collect(q); !r) return r.error();
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

Result<void> AcquisitionStore::check_consistency() {
    std::lock_guard lock(impl_->mu);
    {
        Impl::Stmt q(*impl_, "PRAGMA user_version");
        if (q.step() != SQLITE_ROW || q.col_i64(0) != kSchemaVersion) return make_error(ErrorCode::Unsupported, "acquisition store: schema version");
    }
    std::vector<std::pair<std::int64_t, OriginHash>> sealed;
    {
        Impl::Stmt q(*impl_, "SELECT id, world_id FROM world WHERE sealed = 1");
        int rc;
        while ((rc = q.step()) == SQLITE_ROW) sealed.emplace_back(q.col_i64(0), q.col_hash(1));
        if (rc != SQLITE_DONE) return impl_->db_error(rc, "worlds");
    }
    for (const auto& [id, stored] : sealed) {
        auto again = impl_->compute_world_id_impl(id);
        if (!again) return again.error();
        if (*again != stored) return make_error(ErrorCode::HashMismatch, "acquisition store: world " + std::to_string(id) + " id does not recompute");
    }
    auto r = reconcile(nullptr, {});
    if (!r) return r.error();
    return {};
}

} // namespace g2m
