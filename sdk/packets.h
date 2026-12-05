#pragma once

#include <stream/stream_delegate.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <thread>
#include <unistd.h>

class Packets : public ins_camera::StreamDelegate {
public:
    explicit Packets(int output) : output_(output), writer_(&Packets::write_packets, this) {}
    ~Packets() { finish(); close(output_); }

    void finish() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            finished_ = true;
        }
        ready_.notify_one();
        if (writer_.joinable()) writer_.join();
    }

    const char* failure() const { return failure_.load(); }

    void OnVideoData(const uint8_t* data, size_t size, int64_t timestamp, uint8_t, int stream) override {
        if (stream != 0 || size == 0 || failure()) return;
        timespec now{};
        clock_gettime(CLOCK_MONOTONIC, &now);
        std::lock_guard<std::mutex> lock(mutex_);
        if (finished_) return;
        if (pending_.size() == 8 || size > 8 * 1024 * 1024) {
            fail("video writer queue limit reached");
            return;
        }
        pending_.push_back({timestamp, now.tv_sec * INT64_C(1000000000) + now.tv_nsec,
                            {data, data + size}});
        ready_.notify_one();
    }
    void OnAudioData(const uint8_t*, size_t, int64_t) override {}
    void OnGyroData(const std::vector<ins_camera::GyroData>&) override {}
    void OnExposureData(const ins_camera::ExposureData&) override {}
private:
    struct Packet {
        int64_t timestamp;
        int64_t arrival;
        std::vector<uint8_t> data;
    };

    int output_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<Packet> pending_;
    bool finished_ = false;
    std::atomic<const char*> failure_{nullptr};
    std::thread writer_;

    void fail(const char* reason) {
        const char* previous = nullptr;
        failure_.compare_exchange_strong(previous, reason);
        ready_.notify_one();
    }

    bool send_bytes(const void* contents, size_t size) {
        const auto* next = static_cast<const uint8_t*>(contents);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (size && !failure() && std::chrono::steady_clock::now() < deadline) {
            const auto count = write(output_, next, size);
            if (count > 0) {
                next += count;
                size -= count;
            } else if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                pollfd poll_pipe{output_, POLLOUT, 0};
                poll(&poll_pipe, 1, 50);
            } else if (count >= 0 || errno != EINTR) {
                return false;
            }
        }
        return size == 0;
    }

    void write_packets() {
        while (true) {
            std::unique_lock<std::mutex> lock(mutex_);
            ready_.wait(lock, [&] { return failure() || finished_ || !pending_.empty(); });
            if (failure() || pending_.empty()) return;
            auto packet = std::move(pending_.front());
            pending_.pop_front();
            lock.unlock();
            const int64_t header[] = {static_cast<int64_t>(packet.data.size()),
                                     packet.timestamp, packet.arrival};
            if (!send_bytes(header, sizeof(header)) ||
                !send_bytes(packet.data.data(), packet.data.size())) {
                fail("video writer pipe closed or stalled");
                return;
            }
        }
    }
};
