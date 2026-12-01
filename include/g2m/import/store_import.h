// g2m/import/store_import.h - merging the rows of one derived store into another that has the SAME release id
// (g2m_tiler `import-store`; docs/pipeline/terrain.md "Importing a finished bake from another store").
//
// Nothing is re-derived: each row of the source scope is copied as it is (body by content hash, header untouched,
// pin state kept). A row is only taken when
//   - its header rid equals the release id of the scope (a row of another release is an error, never imported),
//   - the body hashes to the header's body hash (checked here again from the bytes, not trusted from the index),
//   - the target scope has no row at that address, or holds the same body (counted as already_equal, re-runnable);
//     an address that holds ANOTHER body is a conflict: listed, never overwritten.
// Everything goes in one SQLite transaction of the target (TileStore::import_rows): an invalid row aborts the whole
// import and leaves the target as it was. dry_run runs every check and writes nothing.
#pragma once

#include "g2m/core/result.h"
#include "g2m/layer/release.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace g2m {
class TileStore;
}

namespace g2m::import {

struct StoreImportOptions {
    ReleaseId rid{};                 // the release both stores hold; the scope is its hex form
    std::vector<std::string> layers; // empty = every layer of the source scope
    bool dry_run = false;
};

struct StoreImportReport {
    std::string rid_hex;
    bool dry_run = false;
    std::uint64_t rows_seen = 0;
    std::uint64_t imported = 0;      // dry run: rows that would be
    std::uint64_t already_equal = 0;
    std::vector<std::string> conflicts; // "layer key": the target holds another body there
    std::map<std::string, std::uint64_t> imported_per_layer;
};

// `source` should be opened read-only. Errors: a row whose header rid differs, a body that fails its hash, a source
// row that cannot be read - the target is unchanged. Conflicts are NOT an error of the call; the caller decides
// (the tiler exits non-zero).
Result<StoreImportReport> import_store(TileStore& source, TileStore& target, const StoreImportOptions& options);

} // namespace g2m::import
