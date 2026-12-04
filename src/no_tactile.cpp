#include "sources.hpp"
#include <stdexcept>
namespace fsensors {
std::unique_ptr<Source> start_tactile(const std::vector<Rig>&, const Options&) {
    throw std::runtime_error("Built with TACCAP_WITH_TACTILE=OFF; start with tactile:=false");
}
}
