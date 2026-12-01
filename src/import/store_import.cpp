#include "g2m/import/store_import.h"

#include "g2m/core/hash.h"
#include "g2m/server/tile_store.h"

#include <algorithm>
#include <functional>
#include <optional>

namespace g2m::import {

Result<StoreImportReport> import_store(TileStore& source, TileStore& target, const StoreImportOptions& options) {
    StoreImportReport report;
    report.rid_hex = to_hex(options.rid);
    report.dry_run = options.dry_run;
    const std::string scope = report.rid_hex;
    auto index = source.index(scope);
    if (!index) return index.error();

    // Rows to take: not already in the target with the same body (decided from the stored hashes, no body read).
    std::vector<TileAddress> todo;
    for (const TileIndexEntry& e : *index) {
        if (!options.layers.empty() && std::find(options.layers.begin(), options.layers.end(), e.layer) == options.layers.end())
            continue;
        ++report.rows_seen;
        const TileAddress addr{scope, e.layer, e.key};
        auto have = target.peek_hash(addr);
        if (!have) return have.error();
        if (*have) {
            if (**have == e.body_hash) ++report.already_equal;
            else report.conflicts.push_back(e.layer + " " + to_string(e.key));
            continue;
        }
        todo.push_back(addr);
    }

    // Reads and checks one source row.
    const auto read_row = [&](const TileAddress& addr) -> Result<ImportItem> {
        const std::string what = addr.layer + " " + to_string(addr.key);
        auto got = source.get(addr);
        if (!got) return got.error();
        if (!*got) return make_error(ErrorCode::Malformed, "import-store: source row unreadable or failed its integrity check: " + what);
        const StoredTile& t = **got;
        if (t.header.rid != options.rid)
            return make_error(ErrorCode::Malformed, "import-store: source row " + what + " has release id " + to_hex(t.header.rid) +
                                                       ", expected " + report.rid_hex);
        if (content_hash(t.body) != t.header.body_hash)
            return make_error(ErrorCode::Malformed, "import-store: source row " + what + " body does not hash to its header");
        ImportItem item;
        item.addr = addr;
        item.container = t.container();
        item.pinned = t.pinned;
        return item;
    };

    if (options.dry_run) {
        for (const TileAddress& addr : todo) {
            auto row = read_row(addr);
            if (!row) return row.error();
            ++report.imported;
            ++report.imported_per_layer[addr.layer];
        }
        return report;
    }

    std::size_t next_index = 0;
    const auto next = [&]() -> Result<std::optional<ImportItem>> {
        if (next_index >= todo.size()) return std::optional<ImportItem>();
        auto row = read_row(todo[next_index++]);
        if (!row) return row.error();
        return std::optional<ImportItem>(std::move(*row));
    };
    auto result = target.import_rows(next);
    if (!result) return result.error();
    report.imported = result->imported;
    report.already_equal += result->already_equal;
    for (const TileAddress& a : result->conflicts) report.conflicts.push_back(a.layer + " " + to_string(a.key));
    // per-layer counts of what was imported: every todo row not listed as a conflict
    for (const TileAddress& a : todo) {
        if (std::find(result->conflicts.begin(), result->conflicts.end(), a) == result->conflicts.end()) ++report.imported_per_layer[a.layer];
    }
    return report;
}

} // namespace g2m::import
