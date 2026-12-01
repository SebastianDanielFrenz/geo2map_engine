#include "g2m/server/tile_batch.h"

namespace g2m {

BatchState batch_state_of(Status s) {
    switch (s) {
    case Status::Ok: return BatchState::Data;
    case Status::NotModified: return BatchState::NotModified;
    case Status::NotFound: return BatchState::Tombstone;
    case Status::Unavailable: return BatchState::Pending;
    case Status::NotBaked: return BatchState::NotBaked;
    default: return BatchState::Error;
    }
}

Result<std::vector<BatchResult>> run_tile_batch(ITransport& transport, const BatchRequest& request, std::size_t max_keys) {
    if (request.items.empty()) return make_error(ErrorCode::InvalidArgument, "tile batch: no keys");
    if (request.items.size() > max_keys)
        return make_error(ErrorCode::InvalidArgument, "tile batch: " + std::to_string(request.items.size()) +
                                                          " keys exceed the limit of " + std::to_string(max_keys) +
                                                          " (limits.json global.tile_batch_max_keys)");
    std::vector<BatchResult> out;
    out.reserve(request.items.size());
    for (const BatchItem& it : request.items) {
        BatchResult r;
        r.layer = it.layer;
        r.key = it.key;
        const Response resp = transport.send(TileRequest{request.rid, it.layer, it.key, it.if_none_match, request.never_derive});
        if (const auto* t = std::get_if<TileResponse>(&resp)) {
            r.meta = t->meta;
            r.state = batch_state_of(t->meta.status);
            if (r.state == BatchState::Data) r.container = t->container;
        } else {
            r.meta = meta_of(resp);
            r.meta.status = Status::Internal;
            r.meta.message = "tile batch: the transport answered another kind of response";
        }
        out.push_back(std::move(r));
    }
    return out;
}

} // namespace g2m
