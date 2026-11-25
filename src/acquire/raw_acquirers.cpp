#include "g2m/acquire/raw_acquirers.h"

#include <atomic>

namespace g2m {
namespace {

RawOutcome to_raw(AcquireOutcome o) { return static_cast<RawOutcome>(static_cast<std::uint8_t>(o)); }

class OsmRaw final : public IRawAcquirer {
public:
    explicit OsmRaw(std::unique_ptr<OsmAcquirer> a) : a_(std::move(a)) {}
    Result<RawOutcome> acquire(const TileKey& key, std::int64_t now) override {
        auto r = a_->acquire(key, now);
        if (!r) return r.error();
        return to_raw(*r);
    }
    bool frozen() const override { return a_->frozen(); }
    std::string frozen_reason() const override { return a_->frozen_reason(); }
    RawProgress progress() const override {
        const OsmStatus s = a_->status();
        RawProgress p;
        switch (s.phase) {
            case OsmStatus::Phase::Idle: p.phase = "idle"; break;
            case OsmStatus::Phase::Downloading: p.phase = "downloading"; break;
            case OsmStatus::Phase::Indexing: p.phase = "indexing"; break;
            case OsmStatus::Phase::Ready: p.phase = "ready"; break;
            case OsmStatus::Phase::Frozen: p.phase = "frozen"; break;
            case OsmStatus::Phase::Failed: p.phase = "failed"; break;
        }
        p.detail = s.detail.empty() ? s.extract_id : s.extract_id + ": " + s.detail;
        p.bytes_done = s.bytes_done;
        p.bytes_total = s.bytes_total;
        p.tiles_done = s.tiles_done;
        p.tiles_total = s.tiles_total;
        if (s.phase != OsmStatus::Phase::Frozen) p.last_error = s.message;
        return p;
    }
private:
    std::unique_ptr<OsmAcquirer> a_;
};

class MapterhornRaw final : public IRawAcquirer {
public:
    explicit MapterhornRaw(std::unique_ptr<MapterhornAcquirer> a) : a_(std::move(a)) {}
    Result<RawOutcome> acquire(const TileKey& key, std::int64_t now) override {
        auto r = a_->acquire(key, now);
        if (!r) return r.error();
        return to_raw(*r);
    }
    bool frozen() const override { return a_->frozen(); }
    std::string frozen_reason() const override { return a_->frozen_reason(); }
    RawProgress progress() const override {
        const auto s = a_->status();
        RawProgress p;
        p.phase = s.busy ? "downloading" : "idle";
        p.bytes_done = s.bytes_done;
        p.bytes_total = s.bytes_total;
        return p;
    }
private:
    std::unique_ptr<MapterhornAcquirer> a_;
};

class Glo30Raw final : public IRawAcquirer {
public:
    explicit Glo30Raw(std::unique_ptr<Glo30Acquirer> a) : a_(std::move(a)) {}
    Result<RawOutcome> acquire(const TileKey& key, std::int64_t now) override {
        auto r = a_->acquire(key, now);
        if (!r) return r.error();
        return to_raw(*r);
    }
    bool frozen() const override { return a_->frozen(); }
    std::string frozen_reason() const override { return a_->frozen_reason(); }
    RawProgress progress() const override {
        const auto s = a_->status();
        RawProgress p;
        p.phase = s.busy ? "downloading" : "idle";
        p.bytes_done = s.bytes_done;
        return p;
    }
private:
    std::unique_ptr<Glo30Acquirer> a_;
};

} // namespace

AcquiringSource make_osm_acquiring_source(AcquisitionStore& store, TileStore& raw, OsmAcquirerConfig config) {
    AcquiringSource s;
    s.source_id = config.source.id;
    s.layer = config.layer;
    s.scope = config.scope;
    s.create = [&store, &raw, config](IFetcher& f, std::int64_t now) -> Result<std::unique_ptr<IRawAcquirer>> {
        auto a = OsmAcquirer::create(f, store, raw, config, now);
        if (!a) return a.error();
        return std::unique_ptr<IRawAcquirer>(std::make_unique<OsmRaw>(std::move(*a)));
    };
    return s;
}

AcquiringSource make_mapterhorn_acquiring_source(AcquisitionStore& store, TileStore& raw, MapterhornConfig config) {
    AcquiringSource s;
    s.source_id = config.source.id;
    s.layer = config.layer;
    s.scope = config.scope;
    s.create = [&store, &raw, config](IFetcher& f, std::int64_t now) -> Result<std::unique_ptr<IRawAcquirer>> {
        auto a = MapterhornAcquirer::create(f, store, raw, config, now);
        if (!a) return a.error();
        return std::unique_ptr<IRawAcquirer>(std::make_unique<MapterhornRaw>(std::move(*a)));
    };
    return s;
}

AcquiringSource make_glo30_acquiring_source(AcquisitionStore& store, TileStore& raw, Glo30Config config) {
    AcquiringSource s;
    s.source_id = config.source.id;
    s.layer = config.layer;
    s.scope = config.scope;
    s.fallback_for = config.source.fallback_for;
    s.create = [&store, &raw, config](IFetcher& f, std::int64_t now) -> Result<std::unique_ptr<IRawAcquirer>> {
        auto a = Glo30Acquirer::create(f, store, raw, config, now);
        if (!a) return a.error();
        return std::unique_ptr<IRawAcquirer>(std::make_unique<Glo30Raw>(std::move(*a)));
    };
    return s;
}

} // namespace g2m
