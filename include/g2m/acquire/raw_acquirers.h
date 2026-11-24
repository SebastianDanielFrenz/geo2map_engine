// g2m/acquire/raw_acquirers.h - the OSM and Mapterhorn acquirers as AcquiringSource entries of an AcquiringUpstream
// (docs/pipeline/acquisition.md, increment 8). The returned source creates its acquirer lazily on the worker thread, with
// the server's own fetcher, when the first key of that source is queued; nothing is fetched before that.
// `store` and `raw` must outlive the AcquiringUpstream.
#pragma once

#include "g2m/acquire/mapterhorn.h"
#include "g2m/acquire/osm_acquirer.h"
#include "g2m/server/acquiring_upstream.h"

namespace g2m {

AcquiringSource make_osm_acquiring_source(AcquisitionStore& store, TileStore& raw, OsmAcquirerConfig config);
AcquiringSource make_mapterhorn_acquiring_source(AcquisitionStore& store, TileStore& raw, MapterhornConfig config);

} // namespace g2m
