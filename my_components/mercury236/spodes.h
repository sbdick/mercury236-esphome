#pragma once

#include "mercury236.h"
#include <string>

namespace esphome::mercury236 {

// Direct HDLC, logical-name referencing, unsegmented GET normal, class 3.
class Spodes : public Mercury236 {
 public:
  using Buffer = std::vector<uint8_t>;
  void set_link(unsigned logical, unsigned physical, unsigned width, const std::string &password);
  void setup() override;
  void loop() override;
  void update() override;
  bool can_proceed() override;
  void dump_config() override;

 protected:
  enum class Step { IDLE, CONNECT, ASSOCIATE, SCALE, VALUE, CLOSE };
  Step step_{Step::IDLE};
  Buffer server_, frame_, password_bytes_;
  uint8_t client_{0x21}, ns_{0}, nr_{0}, reg_{0};
  uint32_t last_io_{0}, received_mask_{0}, absent_{0};
  bool single_alias_{false}, scanning_{false}, linked_{false};
  std::array<float,20> factor_{};
  void transmit_();
  void receive_packet_();
  void handle_data_(const uint8_t *p, size_t n);
  void next_();
  virtual void fail_link_();
  void complete_();
  void expose_();
  bool single_() const;
};

}  // namespace esphome::mercury236
