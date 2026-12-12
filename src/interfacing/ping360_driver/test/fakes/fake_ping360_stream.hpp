#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include "ping360_driver/fake_ping360.hpp"
#include "ping360_driver/ping360_messages.hpp"
#include "ping360_driver/ping_protocol.hpp"

namespace ping360_driver::test
{

struct SimulatedPing360
{
  std::atomic<bool> answers{true};
  std::atomic<bool> refuses_pings{false};
  std::atomic<bool> sends_stale_reply_first{false};
  std::atomic<uint8_t> device_type{kPing360DeviceType};
  std::atomic<bool> closed{false};

  std::vector<uint8_t> last_transducer;
  std::atomic<int> transducer_count{0};
};

/// A ByteStream that answers like a Ping360, with echoes from FakePing360's tank.
class FakePing360Stream : public ByteStream
{
public:
  explicit FakePing360Stream(std::shared_ptr<SimulatedPing360> device)
  : device_(std::move(device))
  {}

  ~FakePing360Stream() override
  {
    device_->closed = true;
  }

  void write(const std::vector<uint8_t> & data) override
  {
    for (const uint8_t byte : data) {
      if (auto message = parser_.feed(byte)) {
        handle(*message);
      }
    }
  }

  std::size_t read(uint8_t * data, std::size_t size, std::chrono::milliseconds timeout) override
  {
    std::size_t count = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      while (count < size && !replies_.empty()) {
        data[count++] = replies_.front();
        replies_.pop_front();
      }
    }
    if (count == 0) {
      std::this_thread::sleep_for(std::min(timeout, std::chrono::milliseconds(1)));
    }
    return count;
  }

private:
  void handle(const PingMessage & message)
  {
    if (!device_->answers) {
      return;
    }
    if (message.id == ping_id::kGeneralRequest && read_le(message.payload, 0, 2) == ping_id::kDeviceInformation) {
      // device_type, device_revision, firmware major, minor, patch, reserved
      send(ping_id::kDeviceInformation, {device_->device_type, 1, 3, 3, 0, 0});
    } else if (message.id == ping_id::kTransducer) {
      device_->last_transducer = message.payload;
      ++device_->transducer_count;
      answer_transducer(message.payload);
    }
  }

  void answer_transducer(const std::vector<uint8_t> & transducer)
  {
    if (device_->refuses_pings) {
      std::vector<uint8_t> nack;
      append_le(nack, ping_id::kTransducer, 2);
      const char reason[] = "busy";
      nack.insert(nack.end(), reason, reason + sizeof(reason));  // NUL-terminated, as the device may send it
      send(ping_id::kNack, nack);
      return;
    }

    // Read the request field by field, as the device would: the docs' transducer layout
    Ping360Settings settings;
    settings.gain_setting = static_cast<uint8_t>(read_le(transducer, 1, 1));
    settings.angle_grad = static_cast<uint16_t>(read_le(transducer, 2, 2));
    settings.transmit_duration_us = static_cast<uint16_t>(read_le(transducer, 4, 2));
    settings.sample_period_ticks = static_cast<uint16_t>(read_le(transducer, 6, 2));
    settings.transmit_frequency_khz = static_cast<uint16_t>(read_le(transducer, 8, 2));
    settings.number_of_samples = static_cast<uint16_t>(read_le(transducer, 10, 2));
    const bool transmit = read_le(transducer, 12, 1) == 1;

    if (device_->sends_stale_reply_first) {
      device_->sends_stale_reply_first = false;
      Ping360Settings stale = settings;
      stale.angle_grad = static_cast<uint16_t>((settings.angle_grad + 200) % kGradiansPerTurn);
      send_device_data(stale, std::vector<uint8_t>(settings.number_of_samples, 99));
    }

    // With transmit 0 the head only turns, and the reply has no data
    const auto data = transmit ? tank_.ping(settings)->intensities : std::vector<uint8_t>{};
    send_device_data(settings, data);
  }

  void send_device_data(const Ping360Settings & settings, const std::vector<uint8_t> & data)
  {
    std::vector<uint8_t> payload;
    append_le(payload, kPing360Mode, 1);
    append_le(payload, settings.gain_setting, 1);
    append_le(payload, settings.angle_grad, 2);
    append_le(payload, settings.transmit_duration_us, 2);
    append_le(payload, settings.sample_period_ticks, 2);
    append_le(payload, settings.transmit_frequency_khz, 2);
    append_le(payload, settings.number_of_samples, 2);
    append_le(payload, static_cast<uint32_t>(data.size()), 2);
    payload.insert(payload.end(), data.begin(), data.end());
    send(ping_id::kDeviceData, payload);
  }

  void send(uint16_t id, const std::vector<uint8_t> & payload)
  {
    const auto frame = encode_ping_message(id, payload);
    std::lock_guard<std::mutex> lock(mutex_);
    replies_.insert(replies_.end(), frame.begin(), frame.end());
  }

  std::shared_ptr<SimulatedPing360> device_;
  FakePing360 tank_;
  PingParser parser_;
  std::mutex mutex_;
  std::deque<uint8_t> replies_;
};

}  // namespace ping360_driver::test
