#pragma once
#include "spodes.h"
#include "esphome/core/preferences.h"

namespace esphome::mercury236 {

class AutoMeter : public Spodes {
 public:
  void setup() override;
  void loop() override;
  void update() override;
  bool can_proceed() override;
  void dump_config() override;

 protected:
  enum class Mode { SEARCH, MERCURY, DLMS };
  Mode mode_{Mode::SEARCH};
  ESPPreferenceObject preference_;
  uint32_t cached_{0};
  bool tried_mercury_{false}, tried_dlms_{false};
  void probe_();
  void select_(Mode mode);
  void next_baud_() override;
  void fail_link_() override;
};
}  // namespace esphome::mercury236
