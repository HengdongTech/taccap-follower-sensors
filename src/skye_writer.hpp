#pragma once
#include <rclcpp/rclcpp.hpp>
#include <rmw/rmw.h>
#include <array>
#include <algorithm>
#include <cstring>
#include <optional>
#ifdef TACCAP_SKYE_CYCLONE
#include <dds/dds.h>
#endif

namespace fsensors {
// Humble rmw_cyclonedds reports an endpoint GUID in the graph and an opaque
// publication instance handle in MessageInfo. Resolve via the public builtin
// publication topic in the same process/domain, not by guessing a GID prefix.
class SkyeWriterIds {
public:
    using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
    explicit SkyeWriterIds(rclcpp::Node& node) {
        if (std::strcmp(rmw_get_implementation_identifier(), "rmw_cyclonedds_cpp") != 0) return;
#ifdef TACCAP_SKYE_CYCLONE
        dds_entity_t pp = 0;
        const auto domain = node.get_node_base_interface()->get_context()->get_domain_id();
        if (dds_lookup_participant(domain, &pp, 1) < 1 ||
            (publications_ = dds_create_reader(pp, DDS_BUILTIN_TOPIC_DCPSPUBLICATION, nullptr, nullptr)) <= 0)
            throw std::runtime_error("Cannot resolve CycloneDDS publication identities on Apex domain");
#else
        (void)node;
        throw std::runtime_error("Rebuild with CycloneDDS development headers for the Apex domain");
#endif
    }
    ~SkyeWriterIds() {
#ifdef TACCAP_SKYE_CYCLONE
        if (publications_ > 0) dds_delete(publications_);
#endif
    }
    std::optional<Gid> resolve(const Gid& guid) const {
#ifdef TACCAP_SKYE_CYCLONE
        if (publications_ > 0) {
            dds_builtintopic_endpoint_t e{};
            std::copy_n(guid.begin(), sizeof(e.key.v), e.key.v);
            const auto instance = dds_lookup_instance(publications_, &e);
            if (instance == DDS_HANDLE_NIL) return {};
            Gid id{};
            std::memcpy(id.data(), &instance, sizeof(instance));
            return id;
        }
#endif
        return guid;
    }
private:
#ifdef TACCAP_SKYE_CYCLONE
    dds_entity_t publications_ = 0;
#endif
};
} // namespace fsensors
