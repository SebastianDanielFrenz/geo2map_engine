// g2m/server/credits.h - the licence and credit texts behind what a world has served (docs/pipeline/acquisition.md,
// increment 9; plan 5.6). Two parts:
//   - the catalogue data/acquisition/credits.json (format g2m.credits/1): per acquisition source the notice texts, copied
//     verbatim from the cited page;
//   - CreditsService: for a world, the credits of the tiles it has served (all, one layer, or one tile): the distinct
//     source ids from the served ledger joined with the catalogue, plus, for Mapterhorn, the per-source attributions of the
//     attribution.json that was fetched (an origin blob, pinned).
// The JSON it answers ("g2m.credits_result/1") is what the credits screen and the loading screen read, and what the HTTP
// route GET {base}/g2m/v1/credits[/<layer>[/<utm>/<level>/<x>/<y>]] returns.
#pragma once

#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/server/acquisition_store.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace g2m {

inline constexpr const char* kCreditsFormat = "g2m.credits/1";
inline constexpr const char* kCreditsResultFormat = "g2m.credits_result/1";

struct CreditEntry {
    std::string source_id;                 // the acquisition source id the served ledger records ("osm", "glo30", ...)
    std::vector<std::string> layers;       // raw layers of that source
    std::string name;
    std::string licence;
    std::string licence_url;
    std::string licence_statement;         // optional: the licence sentence the source asks to be shown
    std::string notice;                    // the credit text, verbatim
    std::string notice_when_modified;      // optional: the text the licence prescribes for adapted data
    std::string citation;                  // optional (a DOI)
    std::string cited_from;                // where the texts were copied from
    std::string also_stated_at;            // optional
    std::string retrieved;                 // YYYY-MM-DD
    std::string credits_screen_note;       // optional: one line only the credits screen shows (e.g. GLO-30 is a surface model)
    std::string catalogue_url;             // optional: a per-source attribution catalogue (Mapterhorn's attribution.json)
    std::string catalogue_note;
    friend bool operator==(const CreditEntry&, const CreditEntry&) = default;
};

struct CreditsCatalogue {
    std::vector<CreditEntry> entries;      // ascending source id
    const CreditEntry* find(const std::string& source_id) const;
    friend bool operator==(const CreditsCatalogue&, const CreditsCatalogue&) = default;
};

Result<CreditsCatalogue> load_credits(std::span<const std::byte> bytes);

// A query WITH a key is the per-tile credit (loading screens): the short form, exactly source_id, name, notice, licence_url
// per source (Mapterhorn: "(c) Mapterhorn", never its attribution list). A query without a key is the credits screen: the
// full texts, the Mapterhorn attribution list and the credits_screen_note lines.
struct CreditsQuery {
    std::string layer;                     // empty = every served layer
    std::optional<TileKey> key;            // with a layer: only that tile (short form)
};

class ICreditsProvider {
public:
    virtual ~ICreditsProvider() = default;
    // The "g2m.credits_result/1" document for the query.
    virtual Result<std::string> credits_json(const CreditsQuery& query) const = 0;
};

class CreditsService final : public ICreditsProvider {
public:
    // `world` must be sealed; `store` must outlive the service.
    CreditsService(AcquisitionStore& store, std::int64_t world, CreditsCatalogue catalogue)
        : store_(store), world_(world), catalogue_(std::move(catalogue)) {}
    Result<std::string> credits_json(const CreditsQuery& query) const override;

private:
    AcquisitionStore& store_;
    std::int64_t world_;
    CreditsCatalogue catalogue_;
};

} // namespace g2m
