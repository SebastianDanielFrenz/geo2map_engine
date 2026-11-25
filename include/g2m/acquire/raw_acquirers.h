// g2m/acquire/raw_acquirers.h - the OSM and Mapterhorn acquirers as AcquiringSource entries of an AcquiringUpstream
// (docs/pipeline/acquisition.md, increment 8). The returned source creates its acquirer lazily on the worker thread, with
// the server's own fetcher, when the first key of that source is queued; nothing is fetched before that.
// `store` and `raw` must outlive the AcquiringUpstream.
#pragma once

#include "g2m/acquire/glo30_acquirer.h"
#include "g2m/acquire/mapterhorn.h"
#include "g2m/acquire/osm_acquirer.h"
#include "g2m/server/acquiring_upstream.h"

namespace g2m {

AcquiringSource make_osm_acquiring_source(AcquisitionStore& store, TileStore& raw, OsmAcquirerConfig config);
AcquiringSource make_mapterhorn_acquiring_source(AcquisitionStore& store, TileStore& raw, MapterhornConfig config);
// The GLO-30 fallback: the returned source carries fallback_for = config.source.fallback_for, so the upstream queues a key
// only where that source has a tombstone (or is frozen).
AcquiringSource make_glo30_acquiring_source(AcquisitionStore& store, TileStore& raw, Glo30Config config);

} // namespace g2m
