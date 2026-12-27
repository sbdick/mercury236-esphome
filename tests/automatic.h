#pragma once
namespace esphome {
static uint32_t stored, writes;
struct ESPPreferenceObject {
  bool load(uint32_t *p) { *p = stored; return stored != 0; }
  bool save(const uint32_t *p) { stored = *p; ++writes; return true; }
};
struct Preferences {
  template<typename T> ESPPreferenceObject make_preference(uint32_t) { return {}; }
} preferences;
auto global_preferences = &preferences;
}
#include "auto_meter.cpp"

struct Automatic : AutoMeter {
  esphome::sensor::Sensor sensor, ok;
  Automatic(bool scan=false) {
    set_link(1,34,2,"");
    set_sensor(0,&sensor);
    set_diagnostic(0,&ok);
    set_auto_baud(scan);
    setup();
  }
  void send() {
    now+=100;
    tx.clear();
    loop();
    assert(!tx.empty());
  }
  void timeout() { now+=3000; loop(); }
  void feed(Bytes b) {
    rx.assign(b.begin(),b.end());
    loop();
    if (b.front()==126) return;
    now+=50;
    loop();
  }
  void mercury(Bytes data) {
    data.insert(data.begin(),34);
    uint16_t crc=crc16(data.data(),data.size());
    data.push_back(crc & 255);
    data.push_back(crc >> 8);
    feed(data);
  }
  void run_mercury() {
    send();
    assert(tx.size()==4 && tx[1]==0);
    mercury({0});
    assert(mode_==Mode::MERCURY);
    send(); assert(tx[1]==1); mercury({0});
    send(); assert(tx[1]==8); mercury({0,16,0,0,0,0,0,0,0,0,0,0});
    send(); assert(tx[1]==5); mercury(Bytes(16));
    now+=50; loop();
    assert(phases_==1 && ok.value==1 && can_proceed());
  }
  void read_dlms() {
    // Use real association response, then simulate voltage probes and A+.
    send();
    feed(unhex("7ea03821024530b1d6e6e7006129a109060760857405080101a203020100a305a103020100be10040e0800065f1f0400000010ffff00074bd07e"));
    for (int i=0; i<8; ++i) {
      send();
      assert(reg_==(i<2?6:i<4?7:i<6?5:0));
      Bytes packet{126,160,0,0x21,2,0x45,uint8_t(16|(((ns_+1)&7)<<5)|(nr_<<1))};
      Bytes body = i%2 ? Bytes{0xc4,1,0xc1,0,6,0,0,8,252}
                       : Bytes{0xc4,1,0xc1,0,2,2,15,0,22,UNITS[reg_]};
      packet[2]=uint8_t(13+body.size());
      append_fcs(packet);
      packet.insert(packet.end(),{0xe6,0xe7,0});
      packet.insert(packet.end(),body.begin(),body.end());
      append_fcs(packet);
      packet.push_back(126);
      feed(packet);
    }
    send(); feed(unhex("7ea00821024573ff727e"));
    assert(ok.value==1 && phases_==3 && std::abs(sensor.value-2.3f)<0.001f);
  }
  void check_dlms() {
    send();
    assert(tx==unhex("7ea0080245219329b77e"));
    feed(unhex("7ea00821024573ff727e"));
    assert(mode_==Mode::DLMS && step_==Step::ASSOCIATE && errors_==0);
  }
};
static void test_auto() {
  using namespace esphome;
  Automatic first;
  first.send(); assert(first.tx[1]==0);
  first.timeout();
  first.check_dlms();
  assert(!stored); // UA alone must not update preferences.
  first.read_dlms();
  assert(stored==((9600<<1)|1) && writes==1);
  writes=0;
  Automatic cached;
  cached.check_dlms();
  Automatic changed;
  changed.send(); assert(changed.tx.front()==126);
  changed.timeout();
  changed.run_mercury();
  assert(stored==(9600<<1) && writes==1);
  Automatic repeat;
  repeat.run_mercury();
  assert(writes==1);
  Automatic offline;
  offline.send(); offline.timeout(); offline.send(); offline.timeout();
  assert(offline.ok.value==0 && writes==1);
  offline.update(); offline.run_mercury();
  Automatic slow(true);
  slow.send(); slow.timeout();
  assert(slow.baud==4800);
  slow.run_mercury();
  assert(stored==(4800<<1));
  Automatic restart(true);
  assert(restart.baud==4800);
  restart.run_mercury();
  puts("Automatic detection tests passed");
}
