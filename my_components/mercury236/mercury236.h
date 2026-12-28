#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "esphome/components/sensor/sensor.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"

namespace esphome::mercury236 {

class Mercury236 : public PollingComponent, public uart::UARTDevice {
 public:
  void set_address(uint8_t address) { address_ = address; }
  void set_password(const std::array<uint8_t, 6> &password) { password_ = password; }
  void set_response_timeout(uint32_t timeout) { timeout_ = timeout; }
  void set_auto_baud(bool enabled) { auto_baud_ = enabled; }
  void set_sensor(size_t index, sensor::Sensor *sensor) { sensors_[index] = sensor; }

  void dump_config() override;
  void update() override;
  void loop() override;

 protected:
  enum class Stage : uint8_t { IDLE, PROBE, OPEN, READ };
  void next_request_();
  void send_(const uint8_t *command, size_t length);
  void receive_();
  void finish_frame_();
  void finish_poll_();
  void fail_request_();
  void next_baud_();
  void publish_(const uint8_t *data);
  void invalidate_();

  std::array<sensor::Sensor *, 20> sensors_{};
  std::array<uint8_t, 6> password_{};
  std::array<uint8_t, 19> rx_{};
  uint32_t timeout_{450};
  uint32_t default_baud_{0};
  uint32_t sent_at_{0};
  uint32_t last_byte_at_{0};
  uint32_t gap_{35};
  uint8_t address_{34};
  uint8_t rx_size_{0};
  uint8_t expected_{0};
  uint8_t read_index_{0};
  uint8_t baud_index_{0};
  uint8_t attempt_{0};
  bool auto_baud_{false};
  bool baud_found_{false};
  bool waiting_{false};
  bool overflow_{false};
  bool poll_error_{false};
  Stage stage_{Stage::IDLE};
};

}  // namespace esphome::mercury236
