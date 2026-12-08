// Minimal C++20 node: 1080p Image zero-copy publish (`pub`) or verify (`sub`).
#include <chrono>
#include <cstdint>
#include <iostream>
#include <span>
#include <string>
#include <thread>

#include "talos.hpp"
#include "talos_msgs.h"

constexpr uint32_t kWidth = 1920, kHeight = 1080;
constexpr std::size_t kBytes = std::size_t{kWidth} * kHeight * 3;
constexpr uint64_t kImageHash = 0x95fa0f2b71faca03ull;
constexpr const char* kTopic = "/talos/test/image";

void fill(std::span<std::byte> payload) {
    for (std::size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<std::byte>((i * 31) & 0xff);
    }
}

uint64_t expected(std::size_t size) {
    uint64_t hash = 0xcbf29ce484222325ull;
    for (std::size_t i = 0; i < size; ++i) {
        hash = (hash ^ ((i * 31) & 0xff)) * 0x100000001b3ull;
    }
    return hash;
}

uint64_t actual(std::span<const std::byte> payload) {
    uint64_t hash = 0xcbf29ce484222325ull;
    for (auto byte : payload) {
        hash = (hash ^ static_cast<uint8_t>(byte)) * 0x100000001b3ull;
    }
    return hash;
}

int main(int argc, char** argv) {
    const bool publishing = argc > 1 && std::string(argv[1]) == "pub";
    try {
        talos::Node node(publishing ? "cpp-image-pub" : "cpp-image-sub");
        if (publishing) {
            talos::Publisher out(node, kTopic, "talos.msgs.Image", kImageHash);
            for (uint32_t frame = 0; frame < 30; ++frame) {
                auto sample = out.loan(kBytes);
                auto* meta = reinterpret_cast<TalosImage*>(sample.meta().data());
                *meta = TalosImage{};
                meta->width = kWidth, meta->height = kHeight, meta->stride = kWidth * 3;
                meta->pixel_format = TalosPixelFormat_Bgr8;
                fill(sample.payload());
                out.commit(std::move(sample));
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            std::this_thread::sleep_for(std::chrono::seconds(2));
            std::cout << "cpp-pub ok\n";
            return 0;
        }
        talos::Subscriber in(node, kTopic);
        auto sample = in.take(8000);
        const auto& header = sample.header();
        if (!sample.valid() || header.magic != 0x54414C53u || header.type_hash != kImageHash ||
            sample.payload_size() != kBytes || actual(sample.payload()) != expected(kBytes)) {
            std::cerr << "cpp-sub invalid sample\n";
            return 1;
        }
        std::cout << "cpp-sub ok seq=" << header.seq << " bytes=" << sample.payload_size()
                  << "\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "cpp example failed: " << error.what() << "\n";
        return 1;
    }
}
