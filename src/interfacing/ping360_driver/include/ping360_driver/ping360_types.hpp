#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace ping360_driver
{

constexpr uint16_t kGradiansPerTurn = 400;  // head turns in gradians, 400 to a full circle
constexpr double kSampleTickSeconds = 25e-9;  // sample period is counted in ticks of 25ns
constexpr uint16_t kMaxSamples = 1200;  // most samples one ping can return
constexpr uint16_t kMinSamples = 200;
constexpr uint16_t kMinSamplePeriodTicks = 80;  // 2 microseconds
constexpr uint16_t kMaxSamplePeriodTicks = 40000;  // 1 millisecond
constexpr uint16_t kMaxTransmitDurationUs = 1000;  // 1 millisecond
constexpr uint16_t kMinTransmitFrequencyKhz = 500;
constexpr uint16_t kMaxTransmitFrequencyKhz = 1000;

struct Ping360Settings
{
  uint16_t angle_grad{0};
  uint8_t gain_setting{0};
  uint16_t sample_period_ticks{0};
  uint16_t number_of_samples{0};
  uint16_t transmit_frequency_khz{750};
  uint16_t transmit_duration_us{0};  // how long the sound pulse lasts, 1 to 1000 microseconds
};

struct Ping360Ping
{
  Ping360Settings settings;
  std::vector<uint8_t> intensities;
};

class PingSource
{
public:
  virtual ~PingSource() = default;

  virtual std::optional<Ping360Ping> ping(const Ping360Settings & settings) = 0;
};

}  // namespace ping360_driver
