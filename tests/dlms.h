#pragma once
#include "spodes.cpp"

// Independent wire fixtures: Gurux.DLMS Python 1.0.214, LN GET, PDU 512.
// Client 16 or 32, server logical 1 / physical 34. "Sample" is test data.
static Bytes unhex(const char *s) {
  Bytes b;
  while (*s) {
    unsigned v;
    assert(sscanf(s,"%2x",&v)==1);
    b.push_back(v);
    s+=2;
  }
  return b;
}

struct Simulator : Spodes {
  esphome::sensor::Sensor s[20], d[4];
  Simulator(bool low=false,int width=2,int profile=0) {
    set_profile(profile);
    set_auto_sensors(true);
    for (int i=0;i<20;i++) set_sensor(i,s+i);
    for (int i=0;i<4;i++) set_diagnostic(i,d+i);
    set_link(1, width==2?34:10034, width,low?"Sample":"");
    setup();
  }
  void send() {
    now+=40; tx.clear(); loop();
    assert(!tx.empty() && tx.front()==126 && tx.back()==126);
  }
  void feed(Bytes in) {
    for (auto b:in) {
      rx.push_back(b);
      loop();
    }
  }
  Bytes response(Bytes apdu) {
    Bytes out={126,160,0,client_};
    out.insert(out.end(),server_.begin(),server_.end());
    out.push_back(apdu.empty()?0x73:uint8_t(16|(((ns_+1)&7)<<5)|(nr_<<1)));
    out[2]=out.size()+1+(apdu.empty()?0:apdu.size()+5);
    if (!apdu.empty()) {
      append_fcs(out);
      out.insert(out.end(),{0xe6,0xe7,0});
      out.insert(out.end(),apdu.begin(),apdu.end());
    }
    append_fcs(out);
    out.push_back(126);
    return out;
  }
  void start(bool reject=false) {
    send();
    feed(response({}));
    send();
    auto a=unhex("6129a109060760857405080101a203020100a305a103020100be10040e0800065f1f0400000010ffff0007");
    if (reject) a[17]=1;
    feed(response(a));
    assert(step_==(reject?Step::CLOSE:Step::SCALE));
  }
  void stop() {
    assert(step_==Step::CLOSE);
    send();
    assert(tx[3+server_.size()+1]==0x53);
    feed(response({}));
    assert(step_==Step::IDLE);
  }
  void run(bool single,bool first) {
    if (first) start();
    else {
      update();
      send(); feed(response({})); send();
      feed(response(unhex("6129a109060760857405080101a203020100a305a103020100be10040e0800065f1f0400000010ffff0007")));
    }
    int requests=0;
    while (step_!=Step::CLOSE) {
      assert(++requests<60);
      send();
      size_t a=10+server_.size();
      assert(tx[a]==0xc0 && tx[a+1]==1 && tx[a+4]==3 && tx[a+10]==255);
      uint8_t c=tx[a+7], attr=tx[a+11];
      if (single && (c==52 || c==72 || c==32 || (tx[a+8]==8 && tx[a+9]>2))) {
        assert(first);
        feed(response({0xc4,1,0xc1,1,4}));
        continue;
      }
      if (single && reg_==5) assert(c==12);
      if (single && reg_==8) assert(c==11);
      if (attr==3) {
        assert(first);
        feed(response({0xc4,1,0xc1,0,2,2,15,uint8_t(reg_==5?255:0),22,uint8_t(reg_==16?56:UNITS[reg_])}));
      } else {
        assert(attr==2);
        if (reg_>=16) feed(response({0xc4,1,0xc1,0,17,uint8_t(reg_==16?95:1)}));
        else feed(response({0xc4,1,0xc1,0,6,0,0,8,252}));
      }
    }
    stop();
    assert(can_proceed() && d[0].value==1 && d[3].value==(single?1:3));
    assert(s[5].value==230 && std::abs(s[0].value-2.3f)<0.001f);
    assert(std::abs(s[16].value-0.95f)<0.0001f);
    int exposed=0;
    for (auto &x:s) if (!x.hidden) { exposed++; assert(std::isfinite(x.value)); }
    assert(exposed==(single?8:20));
  }
};

static void test_dlms() {
  double decoded;
  for (auto sample : {Bytes{15,255}, Bytes{16,255,255}, Bytes{5,255,255,255,255},
                      Bytes{23,191,128,0,0}, Bytes{24,191,240,0,0,0,0,0,0}}) {
    assert(number(sample.data(),sample.size(),decoded) && decoded==-1);
    assert(!number(sample.data(),sample.size()-1,decoded));
  }
  Simulator v;
  v.send();
  assert(v.tx==unhex("7ea0080245219329b77e"));
  v.feed(unhex("7ea00821024573ff727e"));
  v.send();
  assert(v.tx==unhex("7ea02c024521103b4ce6e600601da109060760857405080101be10040e01000000065f1f0400000010020051b57e"));
  v.feed(unhex("7ea03821024530b1d6e6e7006129a109060760857405080101a203020100a305a103020100be10040e0800065f1f0400000010ffff00074bd07e"));
  v.send();
  assert(v.tx==unhex("7ea01a0245213262a1e6e600c001c100030100340700ff030041c87e"));
  v.feed(unhex("7ea01721024552c89ce6e700c401c10002020fff1623f4f87e"));
  v.send();
  assert(v.tx[v.tx.size()-5]==2);
  auto bad=v.response({0xc4,1,0xc1,0,18,8,252});
  bad[bad.size()-2]^=1;
  v.feed(bad);
  now+=2000; v.loop(); v.stop();
  assert(v.d[0].value==0 && std::isnan(v.s[6].value));

  Simulator low(true);
  low.send(); low.feed(low.response({})); low.send();
  assert(low.tx==unhex("7ea0430245411021e2e6e6006034a1090607608574050801018a0207808b0760857405080201ac08800653616d706c65be10040e01000000065f1f040000001002008d317e"));
  Simulator rejected(true);
  rejected.start(true); rejected.stop();
  assert(rejected.d[0].value==0);
  for (bool single : {false,true}) {
    Simulator sim(false,single?4:2);
    sim.run(single,true);
    sim.run(single,false);
  }
  Simulator manual_single(false,2,1), manual_three(true,2,3);
  manual_single.run(true,true);
  manual_three.run(false,true);
  puts("DLMS HDLC tests passed");
}
