// C++20 checks for the header-only RAII wrapper (scripts/check_headers.sh).
#include <span>
#include <type_traits>

#include "talos.hpp"
#include "talos_msgs.h"

static_assert(sizeof(TalosMsgHeader) == 64, "MsgHeader must stay 64 bytes");
static_assert(sizeof(TalosImage) == 64, "Image metadata block must stay 64 bytes");
static_assert(std::is_move_constructible_v<talos::Sample>);
static_assert(!std::is_copy_constructible_v<talos::Sample>);
static_assert(std::is_move_constructible_v<talos::Publisher>);
static_assert(!std::is_copy_constructible_v<talos::Publisher>);
static_assert(std::is_move_constructible_v<talos::FixedPublisher<TalosMsgHeader>>);
static_assert(std::is_move_constructible_v<talos::FixedSubscriber<TalosMsgHeader>>);
static_assert(static_cast<int32_t>(talos::Qos::Command) == TalosQos_Command);

void talos_cpp_header_probe(talos::Node &node, talos::Sample &sample,
                            talos::FixedSubscriber<TalosDetection2DArray> &detections) {
    std::span<const std::byte> payload = sample.payload();
    (void)payload;
    (void)node.state();
    const TalosImage *meta = sample.meta<TalosImage>();
    (void)meta;
    talos::Sample message = detections.take(0);
    if (message.valid()) {
        const TalosDetection2DArray *array = message.data<TalosDetection2DArray>();
        (void)array;
    }
}
