#include "g2m/server/acquiring_upstream.h"

#include <algorithm>
#include <ctime>

namespace g2m {

struct AcquiringUpstream::SourceState {
    AcquiringSource def;
    std::unique_ptr<IRawAcquirer> acquirer;
    std::uint64_t queued = 0, imported = 0, no_data = 0, failed = 0;
    std::string last_error;
    bool last_failed = false;
    bool starting = false;
    std::string working_on;
};

struct AcquiringUpstream::Impl {
    AcquiringUpstreamConfig cfg;
    mutable std::mutex mu;
    mutable std::condition_variable wake;        // worker: something queued, or stop
    mutable std::condition_variable idle_cv;     // wait_idle
    AcquisitionQueue queue;
    std::vector<InterestPoint> interest;
    IFetcher* fetcher = nullptr;
    std::thread worker;
    bool stop = false, working = false;
    std::vector<SourceState> sources;
    std::map<std::pair<std::size_t, std::uint64_t>, std::int64_t> failed_until;

    explicit Impl(AcquiringUpstreamConfig c) : cfg(std::move(c)), queue(cfg.queue_max) {
        for (const auto& s : cfg.sources) {
            SourceState st;
            st.def = s;
            sources.push_back(std::move(st));
        }
    }

    std::int64_t now() const { return cfg.clock ? cfg.clock() : static_cast<std::int64_t>(std::time(nullptr)); }

    std::size_t find_layer(std::string_view layer) const {
        for (std::size_t i = 0; i < sources.size(); ++i)
            if (sources[i].def.layer == layer) return i;
        return sources.size();
    }
    std::size_t find_source(const std::string& id) const {
        for (std::size_t i = 0; i < sources.size(); ++i)
            if (sources[i].def.source_id == id) return i;
        return sources.size();
    }

    static std::string progress_text(const RawProgress& p) {
        std::string t = p.phase;
        if (!p.detail.empty()) t += " " + p.detail;
        if (p.bytes_total > 0) t += " " + std::to_string(p.bytes_done) + "/" + std::to_string(p.bytes_total) + " bytes";
        if (p.tiles_total > 0) t += " " + std::to_string(p.tiles_done) + "/" + std::to_string(p.tiles_total) + " tiles";
        return t;
    }

    void run() {
        std::unique_lock lock(mu);
        for (;;) {
            wake.wait(lock, [&] { return stop || queue.queued() > 0; });
            if (stop) return;
            const auto item = queue.pop();
            if (!item) continue;
            const std::size_t si = find_source(item->source_id);
            if (si == sources.size()) { queue.done(*item); continue; }
            SourceState& s = sources[si];
            if (s.queued > 0) --s.queued;
            working = true;
            s.working_on = "x " + std::to_string(item->key.x) + " y " + std::to_string(item->key.y);
            IFetcher* f = fetcher;
            IRawAcquirer* acq = s.acquirer.get();
            std::string error;
            std::optional<RawOutcome> outcome;
            if (!acq) {
                s.starting = true;
                lock.unlock();
                auto created = s.def.create(*f, now());
                lock.lock();
                s.starting = false;
                if (created) {
                    s.acquirer = std::move(*created);
                    acq = s.acquirer.get();
                } else {
                    error = created.error().message;
                }
            }
            if (acq) {
                lock.unlock();
                auto r = acq->acquire(item->key, now());
                lock.lock();
                if (r) outcome = *r;
                else error = r.error().message;
            }
            if (outcome) {
                s.last_failed = false;
                if (*outcome == RawOutcome::Imported) ++s.imported;
                else if (*outcome == RawOutcome::NoData) ++s.no_data;
                if (*outcome == RawOutcome::Frozen && acq) s.last_error = acq->frozen_reason();
            } else {
                ++s.failed;
                s.last_failed = true;
                s.last_error = error;
                failed_until[{si, item->key.packed()}] = now() + static_cast<std::int64_t>(cfg.failure_retry_after_s);
            }
            s.working_on.clear();
            queue.done(*item);
            working = false;
            idle_cv.notify_all();
        }
    }
};

AcquiringUpstream::AcquiringUpstream(AcquiringUpstreamConfig config) : impl_(std::make_unique<Impl>(std::move(config))) {}

AcquiringUpstream::~AcquiringUpstream() {
    {
        std::lock_guard lock(impl_->mu);
        impl_->stop = true;
    }
    impl_->wake.notify_all();
    if (impl_->worker.joinable()) impl_->worker.join();
}

UpstreamReply AcquiringUpstream::fetch(const UpstreamContext& ctx, std::string_view layer, const TileKey& key) {
    UpstreamReply reply;   // NotFound
    Impl& im = *impl_;
    if (!im.cfg.enabled || !ctx.fetcher || !im.cfg.store || !im.cfg.raw) return reply;
    const std::size_t si = im.find_layer(layer);
    if (si == im.sources.size() || key.level != 2) return reply;
    const AcquiringSource& def = im.sources[si].def;

    const auto unavailable = [&](std::uint32_t after, std::string message) {
        UpstreamReply r;
        r.kind = UpstreamReply::Kind::Unavailable;
        r.retry_after_s = after;
        r.message = std::move(message);
        return r;
    };

    auto led = im.cfg.store->find_ledger(def.source_id, key.packed());
    if (!led) return unavailable(im.cfg.retry_after_s, "acquisition ledger: " + led.error().message);
    if (*led) {
        if ((*led)->kind == AcquisitionKind::Tombstone) return reply;
        auto tile = im.cfg.raw->get(TileAddress{def.scope, def.layer, key});
        if (!tile) return unavailable(im.cfg.retry_after_s, "raw store: " + tile.error().message);
        if (!tile->has_value()) return unavailable(im.cfg.failure_retry_after_s, "acquired tile is in the ledger but not in the raw store");
        reply.kind = UpstreamReply::Kind::Found;
        reply.header = (*tile)->header;
        reply.body = (*tile)->body;
        return reply;
    }

    if (!def.fallback_for.empty()) {
        auto primary = im.cfg.store->find_ledger(def.fallback_for, key.packed());
        if (!primary) return unavailable(im.cfg.retry_after_s, "acquisition ledger: " + primary.error().message);
        if (*primary) {
            if ((*primary)->kind != AcquisitionKind::Tombstone) return reply;   // the primary serves it: not needed
        } else {
            bool primary_frozen = false;
            {
                std::lock_guard lock(im.mu);
                const std::size_t pi = im.find_source(def.fallback_for);
                primary_frozen = pi < im.sources.size() && im.sources[pi].acquirer && im.sources[pi].acquirer->frozen();
            }
            if (!primary_frozen) {
                auto events = im.cfg.store->source_events(def.fallback_for);
                if (!events) return unavailable(im.cfg.retry_after_s, "acquisition ledger: " + events.error().message);
                for (const auto& e : *events) primary_frozen = primary_frozen || e.kind == "frozen";
            }
            if (!primary_frozen) return unavailable(im.cfg.retry_after_s, "waiting for the " + def.fallback_for + " answer for this key");
        }
    }

    std::lock_guard lock(im.mu);
    SourceState& s = im.sources[si];
    if (s.acquirer && s.acquirer->frozen()) return reply;   // the remote changed: nothing new from this source
    const auto fu = im.failed_until.find({si, key.packed()});
    if (fu != im.failed_until.end()) {
        if (im.now() < fu->second) return unavailable(im.cfg.failure_retry_after_s, "acquisition failed: " + s.last_error);
        im.failed_until.erase(fu);
    }
    im.fetcher = ctx.fetcher;
    const auto pushed = im.queue.push(def.source_id, key, im.interest);
    if (pushed == PushOutcome::Full) return unavailable(im.cfg.failure_retry_after_s, "acquisition queue is full");
    if (pushed == PushOutcome::Queued) ++s.queued;
    if (!im.worker.joinable()) im.worker = std::thread([this] { impl_->run(); });
    im.wake.notify_all();
    std::string text = "acquiring " + def.layer;
    if (s.acquirer) text += ": " + Impl::progress_text(s.acquirer->progress());
    return unavailable(im.cfg.retry_after_s, std::move(text));
}

void AcquiringUpstream::set_interest_points(std::vector<InterestPoint> points) {
    std::lock_guard lock(impl_->mu);
    impl_->interest = std::move(points);
    impl_->queue.reprioritize(impl_->interest);
}

AcquisitionStatus AcquiringUpstream::acquisition_status() const {
    AcquisitionStatus out;
    const Impl& im = *impl_;
    out.enabled = im.cfg.enabled;
    std::lock_guard lock(im.mu);
    for (const auto& s : im.sources) {
        AcquisitionSourceStatus st;
        st.source_id = s.def.source_id;
        st.layer = s.def.layer;
        st.queued = s.queued;
        st.imported = s.imported;
        st.no_data = s.no_data;
        st.failed = s.failed;
        st.last_error = s.last_error;
        if (s.acquirer) {
            const RawProgress p = s.acquirer->progress();
            st.phase = p.phase;
            st.detail = p.detail;
            st.bytes_done = p.bytes_done;
            st.bytes_total = p.bytes_total;
            st.tiles_done = p.tiles_done;
            st.tiles_total = p.tiles_total;
            if (st.last_error.empty()) st.last_error = p.last_error;
            if (s.acquirer->frozen()) {
                st.frozen = true;
                st.phase = "frozen";
                st.last_error = s.acquirer->frozen_reason();
            }
        }
        if (s.starting) st.phase = "starting";
        else if (s.last_failed && st.phase == "idle") st.phase = "failed";
        if (!s.working_on.empty() && st.detail.empty()) st.detail = s.working_on;
        out.sources.push_back(std::move(st));
    }
    std::sort(out.sources.begin(), out.sources.end(), [](const auto& a, const auto& b) { return a.source_id < b.source_id; });
    return out;
}

bool AcquiringUpstream::wait_idle(std::chrono::milliseconds timeout) const {
    std::unique_lock lock(impl_->mu);
    return impl_->idle_cv.wait_for(lock, timeout, [&] { return impl_->queue.queued() == 0 && !impl_->working; });
}

} // namespace g2m
