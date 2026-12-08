// Header-only C++20 RAII wrapper over the Talos C99 ABI.
//
// All payload access is a `std::span` over iceoryx2 shared memory: nothing is copied.
#pragma once

#include <chrono>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include "talos.h"

namespace talos {

inline void check(int32_t code) {
    if (code != TalosOK) {
        throw std::runtime_error(talos_strerror(code));
    }
}

// Move-only owner of one loaned or received shared-memory sample.
class Sample {
  public:
    Sample() = default;
    explicit Sample(TalosSample* raw) : raw_(raw) {}
    Sample(Sample&& other) noexcept : raw_(std::exchange(other.raw_, nullptr)) {}
    Sample& operator=(Sample&& other) noexcept {
        if (this != &other) {
            reset();
            raw_ = std::exchange(other.raw_, nullptr);
        }
        return *this;
    }
    Sample(const Sample&) = delete;
    Sample& operator=(const Sample&) = delete;
    ~Sample() { reset(); }

    bool valid() const { return raw_ != nullptr; }
    const TalosMsgHeader& header() const { return *talos_sample_header(raw_); }
    std::size_t payload_size() const { return talos_sample_payload_len(raw_); }

    std::span<std::byte> meta() {
        auto* pointer = talos_sample_meta(raw_);
        return pointer == nullptr
                   ? std::span<std::byte>()
                   : std::span<std::byte>(reinterpret_cast<std::byte*>(pointer), 64);
    }

    std::span<std::byte> payload() {
        return {reinterpret_cast<std::byte*>(talos_sample_payload(raw_)), payload_size()};
    }

    std::span<const std::byte> payload() const {
        return {reinterpret_cast<const std::byte*>(talos_sample_payload(
                    const_cast<TalosSample*>(raw_))),
                payload_size()};
    }

    TalosSample* release() { return std::exchange(raw_, nullptr); }

  private:
    void reset() {
        if (raw_ != nullptr) {
            talos_sample_release(raw_);
            raw_ = nullptr;
        }
    }
    TalosSample* raw_ = nullptr;
};

// Move-only Talos node: host for publishers/subscriptions plus the control heartbeat.
class Node {
  public:
    explicit Node(const std::string& name) : raw_(talos_node_create(name.c_str())) {
        if (raw_ == nullptr) {
            throw std::runtime_error("talos_node_create failed");
        }
    }
    Node(Node&& other) noexcept : raw_(std::exchange(other.raw_, nullptr)) {}
    Node& operator=(Node&& other) noexcept {
        if (this != &other) {
            destroy();
            raw_ = std::exchange(other.raw_, nullptr);
        }
        return *this;
    }
    Node(const Node&) = delete;
    Node& operator=(const Node&) = delete;
    ~Node() { destroy(); }

    TalosNode* raw() const { return raw_; }
    int state() const { return talos_node_state(raw_); }
    bool paused() const { return state() == 2; }
    void set_param(const std::string& key, double value) {
        check(talos_node_set_param_f64(raw_, key.c_str(), value));
    }
    double get_param(const std::string& key) const {
        double value = 0.0;
        check(talos_node_get_param_f64(raw_, key.c_str(), &value));
        return value;
    }
    std::string resolve(const std::string& logical) const {
        char buffer[512] = {};
        check(talos_node_resolve_topic(raw_, logical.c_str(), buffer, sizeof(buffer)));
        return buffer;
    }

  private:
    void destroy() {
        if (raw_ != nullptr) {
            talos_node_destroy(raw_);
            raw_ = nullptr;
        }
    }
    TalosNode* raw_ = nullptr;
};

// Move-only dynamic publisher (Track B: `[u8]` payload, 64-byte aligned).
class Publisher {
  public:
    Publisher(const Node& node, const std::string& topic, const std::string& type_name,
              uint64_t type_hash)
        : raw_(talos_pub_create(node.raw(), topic.c_str(), type_name.c_str(), type_hash)) {
        if (raw_ == nullptr) {
            throw std::runtime_error("talos_pub_create failed: " + topic);
        }
    }
    Publisher(Publisher&& other) noexcept : raw_(std::exchange(other.raw_, nullptr)) {}
    Publisher(const Publisher&) = delete;
    Publisher& operator=(const Publisher&) = delete;
    ~Publisher() {
        if (raw_ != nullptr) {
            talos_pub_destroy(raw_);
        }
    }

    Sample loan(uint32_t payload_len) {
        TalosSample* sample = nullptr;
        uint8_t* bytes = nullptr;
        check(talos_pub_loan_bytes(raw_, payload_len, &sample, &bytes));
        return Sample(sample);
    }
    void commit(Sample&& sample) { check(talos_pub_commit(raw_, sample.release())); }

  private:
    TalosPub* raw_ = nullptr;
};

// Move-only subscription over an existing topic.
class Subscriber {
  public:
    Subscriber(const Node& node, const std::string& topic, int retry_ms = 5000) {
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(retry_ms);
        do {
            raw_ = talos_sub_create(node.raw(), topic.c_str());
            if (raw_ != nullptr) {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } while (std::chrono::steady_clock::now() < deadline);
        throw std::runtime_error("talos_sub_create failed: " + topic);
    }
    Subscriber(Subscriber&& other) noexcept : raw_(std::exchange(other.raw_, nullptr)) {}
    Subscriber(const Subscriber&) = delete;
    Subscriber& operator=(const Subscriber&) = delete;
    ~Subscriber() {
        if (raw_ != nullptr) {
            talos_sub_destroy(raw_);
        }
    }

    // Returns an invalid sample on timeout.
    Sample take(uint32_t timeout_ms) {
        TalosSample* sample = nullptr;
        const TalosMsgHeader* header = nullptr;
        const uint8_t* payload = nullptr;
        uint32_t length = 0;
        int32_t code = talos_sub_take(raw_, timeout_ms, &sample, &header, &payload, &length);
        if (code == TalosTIMEOUT) {
            return Sample();
        }
        check(code);
        return Sample(sample);
    }

  private:
    TalosSub* raw_ = nullptr;
};

}  // namespace talos
