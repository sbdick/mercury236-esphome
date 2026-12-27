#include "mercury236.h"

#include <algorithm>
#include <cmath>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::mercury236 {
namespace {

constexpr char TAG[] = "mercury236";
constexpr uint32_t BAUD_RATES[] = {9600, 4800, 2400, 1200, 600, 300};

struct Reading {
  uint8_t command;
  uint8_t parameter;
  uint8_t selector;
  uint8_t first_sensor;
  uint8_t count;
  uint8_t width;
  uint16_t divisor;
};

constexpr Reading READINGS[] = {
    {0x05, 0x00, 0, 0, 1, 4, 1000},  // A+, from reset
    {0x05, 0x00, 1, 1, 1, 4, 1000},
    {0x05, 0x00, 2, 2, 1, 4, 1000},
    {0x05, 0x00, 3, 3, 1, 4, 1000},
    {0x05, 0x00, 4, 4, 1, 4, 1000},
    {0x08, 0x11, 0x11, 5, 1, 3, 100},  // Voltage L1
    {0x08, 0x11, 0x12, 6, 1, 3, 100},  // Voltage L2
    {0x08, 0x11, 0x13, 7, 1, 3, 100},  // Voltage L3
    {0x08, 0x11, 0x21, 8, 1, 3, 1000},  // Current L1
    {0x08, 0x11, 0x22, 9, 1, 3, 1000},  // Current L2
    {0x08, 0x11, 0x23, 10, 1, 3, 1000},  // Current L3
    {0x08, 0x16, 0x00, 11, 4, 3, 100},  // Active power: total and phases
    {0x08, 0x11, 0x40, 15, 1, 3, 100},  // Frequency
    {0x08, 0x16, 0x30, 16, 4, 3, 1000}, // PF: total and phases
};

uint16_t crc16(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++)
      crc = (crc >> 1) ^ ((crc & 1) ? 0xA001 : 0);
  }
  return crc;
}

// Four-byte values travel as high word first, low byte first in each word.
uint32_t decode_word_pair(const uint8_t *bytes) {
  return uint32_t(bytes[1]) << 24 | uint32_t(bytes[0]) << 16 |
         uint32_t(bytes[3]) << 8 | uint32_t(bytes[2]);
}

uint32_t decode_short_value(const uint8_t *bytes) {
  return uint32_t(bytes[0] & 0x3F) << 16 | uint32_t(bytes[2]) << 8 | uint32_t(bytes[1]);
}

}  // namespace

void Mercury236::setup() {
  boot_ms_ = millis();
  if (profile_ != 0) {
    phases_ = profile_ == 1 ? 1 : 3;
    if (!auto_sensors_) {
      this->finalize_entities_();
      return;
    }
  }
  // Start detection before the API can list entities, even with a long poll interval.
  this->update();
}

bool Mercury236::can_proceed() {
  // Energy registers are the first five reads. Keep API discovery bounded
  // even when a meter is offline, or ignores individual tariff requests.
  const bool ready = phases_ && (!auto_sensors_ || read_index_ >= 5);
  const uint32_t limit = phases_ ? 12000 : 5000;
  if (!entities_ready_ && (ready || millis() - boot_ms_ >= limit))
    this->finalize_entities_();
  return entities_ready_;
}

void Mercury236::finalize_entities_() {
  if (entities_ready_)
    return;
  entities_ready_ = true;

  if (!phases_)
    ESP_LOGW(TAG, "Phase detection timed out; restart after restoring communication for full discovery");
  // Only filter before API setup. Never unhide entities marked internal by the user.
  for (size_t i = 0; i < sensors_.size(); ++i) {
    const bool three_only = i == 6 || i == 7 || i == 9 || i == 10 ||
                            (i >= 12 && i <= 14) || i >= 17;
    const bool absent_energy = auto_sensors_ && i < 5 && !(energy_mask_ & (1u << i));
    if (sensors_[i] && ((three_only && phases_ != 3) || absent_energy)) {
      sensors_[i]->set_internal(true);
      sensors_[i] = nullptr;
    }
  }
}

void Mercury236::dump_config() {
  ESP_LOGCONFIG(TAG, "Mercury 236: address %u (0x%02X), timeout %u ms, auto baud %s",
                unsigned(address_), unsigned(address_), unsigned(timeout_), auto_baud_ ? "on" : "off");
  LOG_UPDATE_INTERVAL(this);
}

void Mercury236::update() {
  if (stage_ != Stage::IDLE)
    return;

  if (default_baud_ == 0)
    default_baud_ = this->parent_->get_baud_rate();

  started_ = millis();
  offset_ = 0;
  legacy_id_ = false;
  if (profile_ != 0)
    phases_ = profile_ == 1 ? 1 : 3;
  poll_error_ = false;
  read_index_ = 0;
  attempt_ = 0;
  baud_index_ = 0;
  stage_ = auto_baud_ && !baud_found_ ? Stage::PROBE : Stage::OPEN;
}

void Mercury236::loop() {
  if (stage_ == Stage::IDLE)
    return;
  if (waiting_) {
    this->receive_();
    return;
  }
  if (millis() - last_byte_at_ >= gap_)
    this->next_request_();
}

void Mercury236::next_request_() {
  if (stage_ == Stage::PROBE) {
    const uint8_t command[] = {0x00};
    expected_ = 4;
    this->send_(command, sizeof(command));
    return;
  }
  if (stage_ == Stage::OPEN) {
    uint8_t command[] = {0x01, 0x01, 0, 0, 0, 0, 0, 0};
    std::copy(password_.begin(), password_.end(), command + 2);
    expected_ = 4;
    this->send_(command, sizeof(command));
    return;
  }

  if (stage_ == Stage::IDENTIFY) {
    const uint8_t query[] = {0x08, 0x12, 0x00};
    expected_ = legacy_id_ ? 9 : 15;
    this->send_(query, legacy_id_ ? 2 : 3);
    return;
  }
  while (read_index_ < sizeof(READINGS) / sizeof(READINGS[0])) {
    if (this->select_reading_()) {
      const auto &r = READINGS[read_index_];
      const uint8_t command[] = {r.command, parameter_, selector_};
      expected_ = 3 + (r.command == 0x05 ? 16 : count_ * r.width);
      this->send_(command, sizeof(command));
      return;
    }
    this->advance_();
  }
  this->finish_poll_();
}

bool Mercury236::select_reading_() {
  const auto &r = READINGS[read_index_];
  first_ = r.first_sensor;
  count_ = r.count;
  parameter_ = r.parameter;
  selector_ = r.selector;
  if (r.count == 4) {
    const bool split = r.selector == 0 ? split_power_ : split_factor_;
    if (phases_ == 1 || profile_ == 4 || split) {
      parameter_ = 0x11;
      count_ = 1;
      first_ += offset_;
      selector_ += offset_;
    }
  }
  // In single-phase meters selector 22 is neutral current, never L2.
  if (phases_ == 1 && (first_ == 6 || first_ == 7 || first_ == 9 || first_ == 10))
    return false;
  const auto first = sensors_.begin() + first_;
  return std::any_of(first, first + count_, [](auto *s) { return s != nullptr; });
}

void Mercury236::advance_() {
  attempt_ = 0;
  const auto &r = READINGS[read_index_];
  if (phases_ == 3 && count_ == 1 && ++offset_ < r.count)
    return;
  offset_ = 0;
  read_index_++;
}

void Mercury236::diagnostic_(size_t i, float value) {
  if (diagnostics_[i] != nullptr)
    diagnostics_[i]->publish_state(value);
}

void Mercury236::identify_failed_() {
  if (!legacy_id_) {
    legacy_id_ = true;
    return;
  }
  ESP_LOGW(TAG, "Cannot identify phases; select an explicit profile");
  poll_error_ = true;
  this->invalidate_();
  this->finish_poll_();
}

void Mercury236::send_(const uint8_t *command, size_t length) {
  const uint32_t baud = this->parent_->get_baud_rate();
  // Allow at least five character times, plus margin for UART buffering.
  gap_ = std::max<uint32_t>(35, (50000 + baud - 1) / baud);
  for (size_t i = 0; i < 256; i++) {
    uint8_t discarded;
    if (!this->available() || !this->read_byte(&discarded))
      break;
  }

  uint8_t frame[11] = {address_};
  std::copy_n(command, length, frame + 1);
  const uint16_t crc = crc16(frame, length + 1);
  frame[length + 1] = crc & 0xFF;
  frame[length + 2] = crc >> 8;

  rx_size_ = 0;
  overflow_ = false;
  sent_at_ = last_byte_at_ = millis();
  this->write_array(frame, length + 3);
  waiting_ = true;
}

void Mercury236::receive_() {
  for (size_t i = 0; i < 64; i++) {
    uint8_t byte;
    if (!this->available() || !this->read_byte(&byte))
      break;
    last_byte_at_ = millis();
    if (rx_size_ < rx_.size())
      rx_[rx_size_++] = byte;
    else
      overflow_ = true;
  }
  const uint32_t now = millis();
  if (rx_size_ && now - last_byte_at_ >= gap_) {
    this->finish_frame_();
    return;
  }

  // Include transmission time at slow baud rates and time to receive the frame.
  const uint32_t baud = this->parent_->get_baud_rate();
  const uint32_t wire_ms = ((11 + expected_) * 10000u + baud - 1) / baud;
  if (now - sent_at_ >= timeout_ + wire_ms + gap_) {
    ESP_LOGD(TAG, "Response timeout (%u baud, %u bytes)", unsigned(baud), unsigned(rx_size_));
    waiting_ = false;
    last_byte_at_ = now;
    this->fail_request_();
  }
}

void Mercury236::finish_frame_() {
  waiting_ = false;
  const bool short_id = stage_ == Stage::IDENTIFY && legacy_id_ && rx_size_ == 11;
  const bool valid_length = !overflow_ && (rx_size_ == expected_ || rx_size_ == 4 || short_id);
  if (!valid_length || rx_[0] != address_ || crc16(rx_.data(), rx_size_) != 0) {
    ESP_LOGD(TAG, "Invalid response (length, address or CRC), selector step %u", unsigned(read_index_));
    this->fail_request_();
    return;
  }

  if (stage_ == Stage::IDENTIFY) {
    if (rx_size_ == 4) {
      this->identify_failed_();
      return;
    }
    // INCOTEX fig. 6.21: second payload byte, bit 4. Fig. 6.24: code in wire order.
    phases_ = (rx_[2] & 0x10) ? 1 : 3;
    if (!legacy_id_) {
      const uint16_t code = (uint16_t(rx_[7]) << 8) | rx_[8];
      ESP_LOGI(TAG, "Variant %04X, phases %u", unsigned(code), unsigned(phases_));
      this->diagnostic_(4, code);
      for (const auto &model : models_)
        if (model.code == code)
          this->diagnostic_(5, model.number);
    }
    stage_ = Stage::READ;
    return;
  }

  if (rx_size_ == 4) {
    const uint8_t status = rx_[1] & 0x0F;
    if (stage_ == Stage::PROBE) {
      if (status != 0) {
        this->next_baud_();
        return;
      }
      ESP_LOGI(TAG, "Link responds at %u baud", unsigned(this->parent_->get_baud_rate()));
      stage_ = Stage::OPEN;
      return;
    }

    if (stage_ == Stage::OPEN && status == 0) {
      baud_found_ = true;
      stage_ = phases_ == 0 ? Stage::IDENTIFY : Stage::READ;
      return;
    }

    if (stage_ == Stage::READ && auto_sensors_ && !entities_ready_ &&
        read_index_ < 5 && status == 1) {
      // A rejected optional register does not invalidate the other measurements.
      this->advance_();
      return;
    }
    if (stage_ == Stage::READ && status == 1 && parameter_ == 0x16) {
      // Only a valid rejection of a group request enables a per-value retry.
      (selector_ == 0 ? split_power_ : split_factor_) = true;
      attempt_ = 0;
      ESP_LOGI(TAG, "Using individual reads for selector %02X", unsigned(selector_));
      return;
    }
    ESP_LOGW(TAG, "Meter status 0x%02X during %s (step %u)", unsigned(rx_[1]),
             stage_ == Stage::OPEN ? "level 1 login" : "read", unsigned(read_index_));
    poll_error_ = true;
    if (stage_ == Stage::OPEN || status == 0x05) {
      // Retry the login at the next poll; a meter status already confirms the baud.
      baud_found_ = true;
      this->invalidate_();
      this->finish_poll_();
    } else {
      this->publish_(nullptr);
      this->advance_();
    }
    return;
  }

  this->publish_(rx_.data() + 1);
  this->advance_();
}

void Mercury236::fail_request_() {
  if (stage_ == Stage::IDENTIFY) {
    this->identify_failed_();
    return;
  }
  if (stage_ == Stage::PROBE) {
    this->next_baud_();
    return;
  }
  if (stage_ == Stage::OPEN) {
    baud_found_ = false;
    if (auto_baud_ && this->parent_->get_baud_rate() != default_baud_) {
      this->parent_->set_baud_rate(default_baud_);
      this->parent_->load_settings(false);
    }
    poll_error_ = true;
    this->invalidate_();
    this->finish_poll_();
    return;
  }
  if (attempt_++ == 0)
    return;

  poll_error_ = true;
  this->publish_(nullptr);
  this->advance_();
}

void Mercury236::next_baud_() {
  while (baud_index_ < sizeof(BAUD_RATES) / sizeof(BAUD_RATES[0])) {
    const uint32_t baud = BAUD_RATES[baud_index_++];
    if (baud == default_baud_)
      continue;
    this->parent_->set_baud_rate(baud);
    this->parent_->load_settings(false);
    last_byte_at_ = millis();
    return;
  }
  this->parent_->set_baud_rate(default_baud_);
  this->parent_->load_settings(false);
  poll_error_ = true;
  this->invalidate_();
  this->finish_poll_();
}

void Mercury236::publish_(const uint8_t *data) {
  const auto &reading = READINGS[read_index_];
  for (uint8_t i = 0; i < count_; i++) {
    auto *sensor = sensors_[first_ + i];
    if (sensor == nullptr)
      continue;

    float value = NAN;
    if (data != nullptr) {
      const uint8_t *bytes = data + i * reading.width;
      const uint32_t raw = reading.width == 4 ? decode_word_pair(bytes) : decode_short_value(bytes);
      if (reading.command == 0x05) {
        if (raw != UINT32_MAX) {
          if (!entities_ready_ && auto_sensors_)
            energy_mask_ |= 1u << first_;
          value = float(raw) / reading.divisor;
        }
      } else {
        value = float(raw) / reading.divisor;
        if (reading.selector == 0x00 && (bytes[0] & 0x80))
          value = -value;
      }
    }
    sensor->publish_state(value);
  }
}

void Mercury236::invalidate_() {
  for (auto *sensor : sensors_) {
    if (sensor != nullptr)
      sensor->publish_state(NAN);
  }
}

void Mercury236::finish_poll_(bool log_address) {
  waiting_ = false;
  stage_ = Stage::IDLE;
  if (poll_error_)
    errors_++;
  this->diagnostic_(0, poll_error_ ? 0 : 1);
  this->diagnostic_(1, errors_);
  this->diagnostic_(2, millis() - started_);
  this->diagnostic_(3, phases_ ? float(phases_) : NAN);
  if (poll_error_) {
    this->status_set_warning();
    if (log_address)
      ESP_LOGW(TAG, "Incomplete poll at address %u (%u baud)",
               unsigned(address_), unsigned(this->parent_->get_baud_rate()));
  } else {
    this->status_clear_warning();
  }
}

}  // namespace esphome::mercury236
