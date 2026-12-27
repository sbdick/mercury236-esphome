#include "auto_meter.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::mercury236 {
namespace {
constexpr char AUTO_TAG[] = "mercury.auto";
}

void AutoMeter::setup() {
  default_baud_ = parent_->get_baud_rate();
  phases_ = profile_ == 1 ? 1 : (profile_ ? 3 : 0);
  uint32_t key = 0x4d330000u ^ (address_ << 8) ^ client_ ^ default_baud_;
  for (auto byte : server_) key = key * 16777619u ^ byte;
  preference_ = global_preferences->make_preference<uint32_t>(key);
  preference_.load(&cached_);
  boot_ms_ = millis();
  update();
}

void AutoMeter::update() {
  if (mode_ == Mode::MERCURY) return Mercury236::update();
  if (mode_ == Mode::DLMS) return Spodes::update();
  if (stage_ != Stage::IDLE || step_ != Step::IDLE) return;
  tried_mercury_ = tried_dlms_ = false;
  started_ = millis();
  probe_();
}

void AutoMeter::probe_() {
  waiting_ = false;
  stage_ = Stage::IDLE;
  step_ = Step::IDLE;
  if (tried_mercury_ && tried_dlms_) {
    poll_error_ = true;
    invalidate_();
    finish_poll_(false);
    ESP_LOGW(AUTO_TAG, "No response on either protocol; retrying next poll");
    return;
  }
  if (!tried_dlms_ && (tried_mercury_ || (cached_ & 1u))) {
    tried_dlms_ = true;
    Spodes::update();
    return;
  }
  tried_mercury_ = true;
  Mercury236::update();
  stage_ = Stage::PROBE;  // Link test without a password, even at fixed baud.
  last_byte_at_ = millis();
  const auto saved = cached_ >> 1;
  if (auto_baud_ && saved != default_baud_ &&
      (saved == 9600 || saved == 4800 || saved == 2400 ||
       saved == 1200 || saved == 600 || saved == 300)) {
    parent_->set_baud_rate(saved);
    parent_->load_settings(false);
  }
}

void AutoMeter::next_baud_() {
  // Mercury's baud search normally finalizes the poll on exhaustion.
  // During discovery we still have the other protocol to try.
  if (mode_ != Mode::SEARCH) return Mercury236::next_baud_();
  if (auto_baud_) {
    static constexpr uint32_t rates[] = {9600,4800,2400,1200,600,300};
    while (baud_index_ <= sizeof(rates)/sizeof(rates[0])) {
      const auto baud = baud_index_ == 0 ? default_baud_ : rates[baud_index_-1];
      ++baud_index_;
      if (baud == parent_->get_baud_rate() || baud == (cached_ >> 1) ||
          (baud_index_ > 1 && baud == default_baud_)) continue;
      parent_->set_baud_rate(baud);
      parent_->load_settings(false);
      last_byte_at_ = millis();
      return;
    }
    parent_->set_baud_rate(default_baud_);
    parent_->load_settings(false);
  }
  probe_();
}

void AutoMeter::fail_link_() {
  if (mode_ == Mode::SEARCH && step_ == Step::CONNECT) return probe_();
  Spodes::fail_link_();
}

void AutoMeter::select_(Mode mode) {
  mode_ = mode;
  boot_ms_ = millis();
  ESP_LOGI(AUTO_TAG, "Detected %s at %u baud",
           mode == Mode::DLMS ? "DLMS" : "Mercury", unsigned(parent_->get_baud_rate()));
  if (mode == Mode::DLMS) {
    for (size_t i = 4; i < diagnostics_.size(); ++i)
      if (diagnostics_[i]) diagnostics_[i]->set_internal(true);
  }
}

void AutoMeter::loop() {
  if (step_ != Step::IDLE) {
    Spodes::loop();
    if (mode_ == Mode::SEARCH && step_ == Step::ASSOCIATE) select_(Mode::DLMS);
  } else if (stage_ != Stage::IDLE) {
    Mercury236::loop();
    if (mode_ == Mode::SEARCH && stage_ == Stage::OPEN) select_(Mode::MERCURY);
  } else return;
  if (mode_ != Mode::SEARCH && stage_ == Stage::IDLE && step_ == Step::IDLE &&
      !poll_error_ && phases_) {
    const uint32_t value = (parent_->get_baud_rate() << 1) | (mode_ == Mode::DLMS);
    if (cached_ != value && preference_.save(&value)) cached_ = value;
  }
}

bool AutoMeter::can_proceed() {
  if (mode_ == Mode::MERCURY) return Mercury236::can_proceed();
  if (mode_ == Mode::DLMS) return Spodes::can_proceed();
  // Keep the API available even if the meter is unplugged at boot.
  if (millis() - boot_ms_ >= 12000) entities_ready_ = true;
  return entities_ready_;
}

void AutoMeter::dump_config() {
  ESP_LOGCONFIG(AUTO_TAG, "Automatic Mercury / Direct HDLC detection");
}
}  // namespace esphome::mercury236
