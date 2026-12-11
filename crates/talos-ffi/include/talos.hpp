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

// Quality-of-service preset (mirrors `TalosQos`).
enum class Qos : int32_t {
    Sensor = TalosQos_Sensor,
    State = TalosQos_State,
    Command = TalosQos_Command,
};

// Human-readable reason of the last failing FFI call on this thread.
inline std::string last_error() { return std::string(talos_last_error()); }

inline void check(int32_t code) {
    if (code != TalosOK) {
        std::string message = talos_strerror(code);
        const std::string detail = last_error();
        if (!detail.empty()) {
            message += ": " + detail;
        }
        throw std::runtime_error(message);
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

    // 64-byte metadata block; empty for fixed-size messages.
    std::span<std::byte> meta() {
        auto* pointer = talos_sample_meta(raw_);
        return pointer == nullptr
                   ? std::span<std::byte>()
                   : std::span<std::byte>(reinterpret_cast<std::byte*>(pointer), 64);
    }

    std::span<const std::byte> meta() const {
        auto* pointer = talos_sample_meta(const_cast<TalosSample*>(raw_));
        return pointer == nullptr
                   ? std::span<const std::byte>()
                   : std::span<const std::byte>(reinterpret_cast<const std::byte*>(pointer), 64);
    }

    // Typed read-only metadata view (e.g. `sample.meta<TalosImage>()`); `nullptr` when the
    // sample carries no metadata block.
    template <typename T>
    const T* meta() const {
        const auto view = meta();
        if (view.size() < sizeof(T)) {
            return nullptr;
        }
        return reinterpret_cast<const T*>(view.data());
    }

    std::span<std::byte> payload() {
        return {reinterpret_cast<std::byte*>(talos_sample_payload(raw_)), payload_size()};
    }

    std::span<const std::byte> payload() const {
        return {reinterpret_cast<const std::byte*>(talos_sample_payload(
                    const_cast<TalosSample*>(raw_))),
                payload_size()};
    }

    // Typed whole-message view: fixed-size messages map `T` onto the whole chunk, dynamic
    // messages onto the payload region.
    template <typename T>
    T* data() {
        auto view = payload();
        if (view.size() < sizeof(T)) {
            return nullptr;
        }
        return reinterpret_cast<T*>(view.data());
    }

    template <typename T>
    const T* data() const {
        const auto view = payload();
        if (view.size() < sizeof(T)) {
            return nullptr;
        }
        return reinterpret_cast<const T*>(view.data());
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
            throw std::runtime_error("talos_node_create failed: " + last_error());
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
              uint64_t type_hash, Qos qos = Qos::Sensor)
        : raw_(talos_pub_create(node.raw(), topic.c_str(), type_name.c_str(), type_hash,
                                static_cast<TalosQos>(qos))) {
        if (raw_ == nullptr) {
            throw std::runtime_error("talos_pub_create failed: " + topic + ": " + last_error());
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
    void commit_at(Sample&& sample, uint64_t timestamp_ns) {
        check(talos_pub_commit_at(raw_, sample.release(), timestamp_ns));
    }

  private:
    TalosPub* raw_ = nullptr;
};

// Move-only subscription over an existing topic.
class Subscriber {
  public:
    // `retry_ms == 0` never throws on a missing topic; the subscription is retried lazily
    // by `take`, which lets a consumer start before its publisher.
    Subscriber(const Node& node, const std::string& topic, Qos qos = Qos::Sensor,
               int retry_ms = 5000)
        : node_(node.raw()),
          topic_(topic),
          qos_(static_cast<TalosQos>(qos)),
          retry_ms_(retry_ms) {
        open();
        if (raw_ == nullptr && retry_ms_ > 0) {
            throw std::runtime_error("talos_sub_create failed: " + topic + ": " + last_error());
        }
    }
    Subscriber(Subscriber&& other) noexcept
        : raw_(std::exchange(other.raw_, nullptr)),
          node_(other.node_),
          topic_(std::move(other.topic_)),
          qos_(other.qos_),
          retry_ms_(other.retry_ms_) {}
    Subscriber(const Subscriber&) = delete;
    Subscriber& operator=(const Subscriber&) = delete;
    ~Subscriber() {
        if (raw_ != nullptr) {
            talos_sub_destroy(raw_);
        }
    }

    // Returns an invalid sample on timeout.
    Sample take(uint32_t timeout_ms) { return take_event(timeout_ms); }

    // Event-driven receive: `0` polls once, `TALOS_WAIT_FOREVER` blocks.
    Sample take_event(uint64_t timeout_ms = TALOS_WAIT_FOREVER) {
        if (raw_ == nullptr && retry_ms_ == 0) {
            open();
        }
        if (raw_ == nullptr) {
            return Sample();
        }
        TalosSample* sample = nullptr;
        const int32_t code = talos_sub_take_timeout(raw_, timeout_ms, &sample);
        if (code == TalosTIMEOUT) {
            return Sample();
        }
        check(code);
        return Sample(sample);
    }

  private:
    void open() {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(retry_ms_ > 0 ? retry_ms_ : 0);
        do {
            raw_ = talos_sub_create(node_, topic_.c_str(), qos_);
            if (raw_ != nullptr) {
                return;
            }
            if (retry_ms_ <= 0) {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } while (std::chrono::steady_clock::now() < deadline);
    }

    TalosSub* raw_ = nullptr;
    TalosNode* node_ = nullptr;
    std::string topic_;
    TalosQos qos_ = TalosQos_Sensor;
    int retry_ms_ = 5000;
};

// Move-only fixed-size (Track A) publisher. One loan is exactly one `T`, byte-compatible
// with `talos::Publisher`-style `Wire<T>` topics and with Rust `Publisher<T>`.
template <typename T>
class FixedPublisher {
  public:
    FixedPublisher(const Node& node, const std::string& topic, const std::string& type_name,
                   uint64_t type_hash, Qos qos = Qos::Sensor)
        : raw_(talos_pub_create_fixed(node.raw(), topic.c_str(), type_name.c_str(), type_hash,
                                      static_cast<uint32_t>(sizeof(T)),
                                      static_cast<TalosQos>(qos))) {
        if (raw_ == nullptr) {
            throw std::runtime_error("talos_pub_create_fixed failed: " + topic + ": " +
                                     last_error());
        }
    }
    FixedPublisher(FixedPublisher&& other) noexcept : raw_(std::exchange(other.raw_, nullptr)) {}
    FixedPublisher(const FixedPublisher&) = delete;
    FixedPublisher& operator=(const FixedPublisher&) = delete;
    ~FixedPublisher() {
        if (raw_ != nullptr) {
            talos_pub_destroy(raw_);
        }
    }

    // Loans one whole message; write it through `sample.data<T>()`.
    Sample loan() {
        TalosSample* sample = nullptr;
        uint8_t* bytes = nullptr;
        check(talos_pub_loan_fixed(raw_, &sample, &bytes));
        return Sample(sample);
    }
    void commit(Sample&& sample) { check(talos_pub_commit(raw_, sample.release())); }
    void commit_at(Sample&& sample, uint64_t timestamp_ns) {
        check(talos_pub_commit_at(raw_, sample.release(), timestamp_ns));
    }

  private:
    TalosPub* raw_ = nullptr;
};

// Move-only fixed-size subscriber with event-driven receives.
template <typename T>
class FixedSubscriber {
  public:
    FixedSubscriber(const Node& node, const std::string& topic, Qos qos = Qos::Sensor,
                    int retry_ms = 5000)
        : node_(node.raw()),
          topic_(topic),
          qos_(static_cast<TalosQos>(qos)),
          retry_ms_(retry_ms) {
        open();
        if (raw_ == nullptr && retry_ms_ > 0) {
            throw std::runtime_error("talos_sub_create_fixed failed: " + topic + ": " +
                                     last_error());
        }
    }
    FixedSubscriber(FixedSubscriber&& other) noexcept
        : raw_(std::exchange(other.raw_, nullptr)),
          node_(other.node_),
          topic_(std::move(other.topic_)),
          qos_(other.qos_),
          retry_ms_(other.retry_ms_) {}
    FixedSubscriber(const FixedSubscriber&) = delete;
    FixedSubscriber& operator=(const FixedSubscriber&) = delete;
    ~FixedSubscriber() {
        if (raw_ != nullptr) {
            talos_sub_destroy(raw_);
        }
    }

    // Returns an invalid sample on timeout.
    Sample take(uint64_t timeout_ms = TALOS_WAIT_FOREVER) {
        if (raw_ == nullptr && retry_ms_ == 0) {
            open();
        }
        if (raw_ == nullptr) {
            return Sample();
        }
        TalosSample* sample = nullptr;
        const int32_t code = talos_sub_take_timeout(raw_, timeout_ms, &sample);
        if (code == TalosTIMEOUT) {
            return Sample();
        }
        check(code);
        return Sample(sample);
    }

  private:
    void open() {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(retry_ms_ > 0 ? retry_ms_ : 0);
        do {
            raw_ = talos_sub_create_fixed(node_, topic_.c_str(), static_cast<uint32_t>(sizeof(T)),
                                          qos_);
            if (raw_ != nullptr) {
                return;
            }
            if (retry_ms_ <= 0) {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } while (std::chrono::steady_clock::now() < deadline);
    }

    TalosSub* raw_ = nullptr;
    TalosNode* node_ = nullptr;
    std::string topic_;
    TalosQos qos_ = TalosQos_Sensor;
    int retry_ms_ = 5000;
};

// Convenience factories mirroring the constructor signatures.
template <typename T>
FixedPublisher<T> create_fixed_publisher(const Node& node, const std::string& topic,
                                         const std::string& type_name, uint64_t type_hash,
                                         Qos qos = Qos::Sensor) {
    return FixedPublisher<T>(node, topic, type_name, type_hash, qos);
}

template <typename T>
FixedSubscriber<T> create_fixed_subscriber(const Node& node, const std::string& topic,
                                           Qos qos = Qos::Sensor, int retry_ms = 5000) {
    return FixedSubscriber<T>(node, topic, qos, retry_ms);
}

}  // namespace talos
