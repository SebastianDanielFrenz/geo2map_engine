#include "g2m/server/acquisition_status.h"

#include <nlohmann/json.hpp>

namespace g2m {

std::string acquisition_status_json(const AcquisitionStatus& status) {
    using json = nlohmann::ordered_json;
    json sources = json::array();
    for (const auto& s : status.sources) {
        json o = json::object();
        o["source_id"] = s.source_id;
        o["layer"] = s.layer;
        o["phase"] = s.phase;
        o["detail"] = s.detail;
        o["queued"] = s.queued;
        o["imported"] = s.imported;
        o["no_data"] = s.no_data;
        o["failed"] = s.failed;
        o["bytes_done"] = s.bytes_done;
        o["bytes_total"] = s.bytes_total;
        o["tiles_done"] = s.tiles_done;
        o["tiles_total"] = s.tiles_total;
        o["frozen"] = s.frozen;
        o["last_error"] = s.last_error;
        sources.push_back(std::move(o));
    }
    json doc = json::object();
    doc["format"] = kAcquisitionStatusFormat;
    doc["enabled"] = status.enabled;
    doc["sources"] = std::move(sources);
    return doc.dump();
}

} // namespace g2m
