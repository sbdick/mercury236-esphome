#include <cassert>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>
#include <cstdio>
#define ESP_LOGCONFIG(...)
#define ESP_LOGW(...)
#define ESP_LOGI(...)
#define ESP_LOGD(...)
#define LOG_UPDATE_INTERVAL(...)
uint32_t now = 100;
uint32_t millis() { return now; }
using Bytes = std::vector<uint8_t>;
namespace esphome {
struct PollingComponent {
  virtual void setup() {}
  virtual bool can_proceed() { return true; }
  virtual void update() = 0;
  virtual void loop() = 0;
  virtual void dump_config() = 0;
  void status_set_warning() {}
  void status_clear_warning() {}
};
namespace sensor {
struct Sensor {
  bool hidden = false;
  void set_internal(bool state) { hidden = state; }
  float value = NAN;
  void publish_state(float x) { value = x; }
};
}
namespace uart {
struct UARTDevice {
  UARTDevice *parent_ = this;
  Bytes tx;
  std::deque<uint8_t> rx;
  unsigned baud = 9600;
  unsigned get_baud_rate() { return baud; }
  void set_baud_rate(unsigned b) { baud = b; }
  void load_settings(bool) {}
  bool available() { return !rx.empty(); }
  bool read_byte(uint8_t *b) { *b = rx.front(); rx.pop_front(); return true; }
  void write_array(uint8_t *p, size_t n) { tx.assign(p, p+n); }
};
}
}
#include "mercury236.cpp"
using namespace esphome::mercury236;
struct Meter : Mercury236 {
  esphome::sensor::Sensor s[20], d[6];
  Meter(int profile, bool all = true, bool boot = false) {
    if (profile >= 0) set_profile(profile);
    if (all) for (int i=0; i<20; ++i) set_sensor(i, s+i);
    for (int i=0; i<6; ++i) set_diagnostic(i, d+i);
    if (boot) {
      set_auto_sensors(true);
      setup();
      assert(!can_proceed());
      return;
    }
    update();
    respond({1,1,0,0,0,0,0,0}, {0});
  }
  void respond(Bytes cmd, Bytes data, bool bad=false) {
    now += 50;
    loop();
    assert(tx.size()==cmd.size()+3 && tx.front()==34 && crc16(tx.data(),tx.size())==0);
    assert(std::equal(cmd.begin(),cmd.end(),tx.begin()+1));
    tx.clear();
    data.insert(data.begin(),34);
    auto crc = crc16(data.data(), data.size());
    data.push_back((crc & 255) ^ bad);
    data.push_back(crc>>8);
    rx.assign(data.begin(),data.end());
    loop();
    now += 50;
    loop();
  }
  void finish(bool good=true) {
    now+=50;
    loop();
    assert(tx.empty() && stage_==Stage::IDLE);
    assert(d[0].value==good && d[1].value==!good && d[2].value>0);
  }
  void individual(int selector) { respond({8,17,uint8_t(selector)}, {0,100,0}); }
};
#include "dlms.h"
#include "automatic.h"
int main() {
  test_dlms(); test_auto();
  for (int phases : {1,3}) {
    Meter boot(-1,true,true);  // no explicit profile
    boot.respond({1,1,0,0,0,0,0,0},{0});
    assert(!boot.can_proceed());
    boot.respond({8,18,0},{0,uint8_t(phases==1 ? 16 : 0),0,0,0,0,0,0,0,0,0,0});
    for (int i=0; i<5; ++i) {
      assert(!boot.can_proceed());
      boot.respond({5,0,uint8_t(i)}, Bytes(16));
    }
    assert(boot.can_proceed());
    int exposed = 0;
    for (auto &v : boot.s) exposed += !v.hidden;
    assert(exposed == (phases==1 ? 10 : 20));
    if (phases==1) {
      for (int key : {17,33,0,64,48}) boot.individual(key);
      boot.finish();
    }
  }
  for (int profile : {1,3,4}) {
    Meter tariffs(profile,true,true);
    tariffs.respond({1,1,0,0,0,0,0,0},{0});
    Bytes total(16);
    total[2]=0xe8; total[3]=3;
    tariffs.respond({5,0,0},total);
    tariffs.respond({5,0,1},Bytes(16));  // valid zero
    tariffs.respond({5,0,2},{1});        // explicitly rejected
    tariffs.respond({5,0,3},Bytes(16,255));
    tariffs.respond({5,0,4},total);      // later register still works
    assert(tariffs.can_proceed());
    assert(tariffs.s[0].value==1 && tariffs.s[1].value==0 && !tariffs.s[1].hidden);
    assert(tariffs.s[2].hidden && tariffs.s[3].hidden && !tariffs.s[4].hidden);
    if (profile==1) {
      for (int key : {17,33,0,64,48}) tariffs.individual(key);
      tariffs.finish();
      tariffs.update();
      tariffs.respond({1,1,0,0,0,0,0,0},{0});
      for (int i : {0,1,4}) tariffs.respond({5,0,uint8_t(i)},total);
      for (int key : {17,33,0,64,48}) tariffs.individual(key);
      tariffs.finish();
    }
  }
  Meter noisy(1,true,true);
  noisy.respond({1,1,0,0,0,0,0,0},{0});
  for (int attempt=0;attempt<2;attempt++) {
    now+=50;
    noisy.loop();
    assert(noisy.tx.size()==6 && noisy.tx[1]==5 && noisy.tx[3]==0);
    noisy.tx.clear();
    now+=700;
    noisy.loop();
  }
  for (int attempt=0;attempt<2;attempt++) noisy.respond({5,0,1},Bytes(16),true);
  for (int i=2;i<5;i++) noisy.respond({5,0,uint8_t(i)},Bytes(16));
  assert(noisy.can_proceed() && noisy.s[0].hidden && noisy.s[1].hidden && !noisy.s[2].hidden);
  for (int key : {17,33,0,64,48}) noisy.individual(key);
  noisy.finish(false);

  Meter none(1,true,true);
  none.respond({1,1,0,0,0,0,0,0},{0});
  for (int i=0;i<5;i++) none.respond({5,0,uint8_t(i)},{1});
  assert(none.can_proceed());
  for (int i=0;i<5;i++) assert(none.s[i].hidden);
  for (int key : {17,33,0,64,48}) none.individual(key);
  none.finish();

  Meter missing(-1,true,true);
  now += 5001;
  assert(missing.can_proceed() && missing.s[6].hidden && !missing.s[5].hidden);
  missing.respond({1,1,0,0,0,0,0,0},{0});
  missing.respond({8,18,0},Bytes(12));
  assert(missing.can_proceed() && missing.s[6].hidden);
  missing.individual(17);
  missing.individual(33);
  missing.respond({8,22,0},Bytes(12));
  missing.individual(64);
  missing.respond({8,22,48},Bytes(12));
  missing.finish();
  assert(missing.d[3].value == 3 && missing.s[6].hidden);

  Meter original(3);
  for (int i=0; i<5; ++i) original.respond({5,0,uint8_t(i)}, Bytes(16));
  for (int i : {17,18,19,33,34,35}) original.individual(i);
  original.respond({8,22,0}, Bytes(12));
  original.individual(64);
  original.respond({8,22,48}, Bytes(12));
  original.finish();
  for (auto &v: original.s) assert(std::isfinite(v.value));

  for (int profile : {0,1}) {
    Meter single(profile,false);
    for (int i : {5,8,11,15,16}) single.set_sensor(i,single.s+i);
    if (!profile) {
      single.add_model(0xABCD,999);
      single.respond({8,18,0},{0,16,0,0,0,0,0xab,0xcd,0,0,0,0});
      assert(single.d[4].value==0xabcd && single.d[5].value==999);
    }
    single.respond({8,17,17},{0,0xd8,0x59});
    single.respond({8,17,33},{0,0xe8,3});
    for (int i : {0,64,48}) single.individual(i);
    single.finish();
    assert(single.d[3].value==1 && single.s[5].value==230 && single.s[8].value==1);
  }
  Meter split(0,false);
  split.set_sensor(13,split.s+13);
  split.respond({8,18,0},{1});
  split.respond({8,18},Bytes(6));
  split.respond({8,22,0},{1});
  split.respond({8,17,2},{128,100,0});
  split.finish();
  assert(split.s[13].value==-1 && split.d[3].value==3);
  Meter individual(4,false);
  for (int i=16;i<20;i++) individual.set_sensor(i,individual.s+i);
  for (int i=48;i<52;i++) individual.individual(i);
  individual.finish();
  Meter failure(0);
  failure.respond({8,18,0},Bytes(12),true);
  failure.respond({8,18},{1});
  failure.finish(false);
  assert(std::isnan(failure.d[3].value));
  Meter corrupt(3,false);
  corrupt.set_sensor(11,corrupt.s+11);
  for (int i=0;i<2;i++) corrupt.respond({8,22,0},Bytes(12),true);
  corrupt.finish(false);
  assert(std::isnan(corrupt.s[11].value));
  puts("UART simulation passed");
}
