#include "spodes.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace esphome::mercury236 {
namespace {
using Packet = Spodes::Buffer;
constexpr char DL_TAG[] = "mercury.dlms";
// C field of 1-0:C.D.E*255; slots match sensor.py. Units: Wh, V, A, W, Hz, none.
constexpr uint8_t CODES[] = {1,1,1,1,1,32,52,72,31,51,71,1,21,41,61,14,13,33,53,73};
constexpr uint8_t UNITS[] = {30,30,30,30,30,35,35,35,33,33,33,27,27,27,27,44,255,255,255,255};
constexpr uint8_t ORDER[] = {6,7,5,8,9,10,11,12,13,14,15,16,17,18,19,0,1,2,3,4};
constexpr uint32_t PHASE_ONLY = (3u<<6) | (3u<<9) | (7u<<12) | (7u<<17);

uint16_t hdlc_fcs(const uint8_t *p, size_t n) {
  uint16_t f = 0xffff;
  while (n--) {
    f ^= *p++;
    for (unsigned j=0; j<8; ++j)
      f = (f >> 1) ^ ((f & 1) ? 0x8408 : 0);
  }
  return uint16_t(~f);
}

void append_fcs(Packet &out) {
  uint16_t f = hdlc_fcs(out.data()+1, out.size()-1);
  out.push_back(uint8_t(f));
  out.push_back(uint8_t(f>>8));
}

bool good_fcs(const uint8_t *p, size_t n) {
  return n>=2 && hdlc_fcs(p,n-2)==(p[n-2] | unsigned(p[n-1])<<8);
}

Packet association(const Packet &password) {
  Packet a{0x60,0,0xa1,9,6,7,0x60,0x85,0x74,5,8,1,1};
  if (!password.empty()) {
    uint8_t n = password.size();
    a.insert(a.end(), {0x8a,2,7,0x80,0x8b,7,0x60,0x85,0x74,5,8,2,1,0xac,uint8_t(n+2),0x80,n});
    a.insert(a.end(),password.begin(),password.end());
  }
  // Request GET only, max receive PDU 512. No SET, ACTION or ciphering.
  a.insert(a.end(),{0xbe,16,4,14,1,0,0,0,6,0x5f,0x1f,4,0,0,0,0x10,2,0});
  a[1] = a.size()-2;
  return a;
}

bool accepted(const uint8_t *p, size_t n) {
  if (n<2 || p[0]!=0x61 || size_t(p[1])+2!=n) return false;
  bool ok=false, ln=false, get=false;
  constexpr uint8_t context[]={6,7,0x60,0x85,0x74,5,8,1,1};
  for (size_t i=2;i<n;) {
    if (n-i<2) return false;
    const auto tag=p[i++], len=p[i++];
    if (len>n-i) return false;
    const auto *v=p+i;
    if (tag==0xa1) ln=len==sizeof(context) && !memcmp(v,context,len);
    if (tag==0xa2) ok=len==3 && v[0]==2 && v[1]==1 && v[2]==0;
    if (tag==0xbe && len==16 && v[0]==4 && v[1]==14 && v[2]==8 && v[3]==0 &&
        v[4]==6 && v[5]==0x5f && v[6]==0x1f && v[7]==4 && (v[11]&0x10) &&
        v[14]==0 && v[15]==7) get=true;
    i+=len;
  }
  return ln && ok && get;
}

bool number(const uint8_t *p,size_t n,double &out) {
  if (!n) return false;
  unsigned width;
  switch (p[0]) {
    case 15: case 17: width=1; break;
    case 16: case 18: width=2; break;
    case 5: case 6: case 23: width=4; break;
    case 20: case 21: case 24: width=8; break;
    default: return false;
  }
  if (n!=width+1) return false;
  uint64_t bits=0;
  for (unsigned i=1;i<n;i++) bits=(bits<<8)|p[i];
  if (*p==23) {
    uint32_t raw=bits;
    float f;
    memcpy(&f,&raw,4);
    out=f;
  } else if (*p==24) {
    memcpy(&out,&bits,8);
  } else {
    bool sign=*p==5 || *p==15 || *p==16 || *p==20;
    if (sign && (p[1]&128)) {
      if (width<8) bits|=(~uint64_t(0))<<(width*8);
      out=-double(~bits+1);
    } else out=double(bits);
  }
  return std::isfinite(out);
}
}  // namespace

void Spodes::set_link(unsigned logical,unsigned physical,unsigned width,const std::string &password) {
  client_=password.empty()?0x21:0x41;
  password_bytes_.assign(password.begin(),password.end());
  server_.clear();
  auto part=[this](unsigned v,bool last) { server_.push_back(uint8_t(((v&127)<<1)|last)); };
  if (width==4) part(logical>>7,false);
  part(logical,false);
  if (width==4) part(physical>>7,false);
  part(physical,true);
}

void Spodes::dump_config() {
  ESP_LOGCONFIG(DL_TAG,"SPODES Direct HDLC, client %u, LN GET only",unsigned(client_>>1));
  LOG_UPDATE_INTERVAL(this);
}

void Spodes::setup() {
  boot_ms_=millis();
  phases_=profile_==1?1:(profile_?3:0);
  frame_.reserve(520);
  update();
}

bool Spodes::can_proceed() {
  if (!entities_ready_ && millis()-boot_ms_>=12000) expose_();
  return entities_ready_;
}

bool Spodes::single_() const { return phases_==1; }

void Spodes::expose_() {
  if (entities_ready_) return;
  entities_ready_=true;
  // A link failure is not evidence that a meter lacks a register.
  for (size_t i=0;i<sensors_.size();i++) {
    if (sensors_[i] && ((single_() && (PHASE_ONLY & (1u<<i))) ||
        (auto_sensors_ && (absent_ & (1u<<i))))) {
      sensors_[i]->set_internal(true);
      sensors_[i]=nullptr;
    }
  }
}

void Spodes::update() {
  if (step_!=Step::IDLE || server_.empty()) return;
  step_=Step::CONNECT;
  started_=last_io_=millis();
  waiting_=linked_=poll_error_=false;
  received_mask_=absent_=0;
  ns_=nr_=read_index_=0;
  if (profile_==1) single_alias_=true;
  scanning_=!phases_;
  frame_.clear();
}

void Spodes::next_() {
  while (read_index_<sizeof(ORDER)) {
    reg_=ORDER[read_index_];
    // Probe L2/L3 and L1 even for a hand-picked subset when detecting phases.
    const bool probe=scanning_ && read_index_<3;
    if ((probe || sensors_[reg_]) && !(single_() && (PHASE_ONLY & (1u<<reg_)))) {
      step_=factor_[reg_]==0?Step::SCALE:Step::VALUE;
      return;
    }
    ++read_index_;
  }
  step_=Step::CLOSE;
}

void Spodes::transmit_() {
  Packet payload;
  uint8_t control=0x93;
  if (step_==Step::CLOSE) control=0x53;
  else if (step_!=Step::CONNECT) {
    control=0x10 | (nr_<<5) | (ns_<<1);
    payload={0xe6,0xe6,0};
    if (step_==Step::ASSOCIATE) {
      auto a=association(password_bytes_);
      payload.insert(payload.end(),a.begin(),a.end());
    } else {
      uint8_t c=CODES[reg_];
      if (single_alias_ && (reg_==5 || reg_==8)) c=reg_==5?12:11;
      payload.insert(payload.end(),{0xc0,1,0xc1,0,3,1,0,c,uint8_t(reg_<5?8:7),
                                    uint8_t(reg_<5?reg_:0),255,uint8_t(step_==Step::SCALE?3:2),0});
    }
  }
  Packet out{0x7e,0xa0,0};
  out.insert(out.end(),server_.begin(),server_.end());
  out.push_back(client_);
  out.push_back(control);
  out[2]=out.size()-1+2+(payload.empty()?0:2+payload.size());
  if (!payload.empty()) {
    append_fcs(out);
    out.insert(out.end(),payload.begin(),payload.end());
  }
  append_fcs(out);
  out.push_back(0x7e);
  frame_.clear();
  write_array(out.data(),out.size());
  sent_at_=millis();
  waiting_=true;
}

void Spodes::loop() {
  if (step_==Step::IDLE) return;
  if (!waiting_) {
    if (millis()-last_io_>=35) transmit_();
    return;
  }
  for (int i=0;i<256 && available();i++) {
    uint8_t b;
    if (!read_byte(&b)) break;
    if (frame_.empty() && b!=0x7e) continue;
    if (frame_.size()==1 && b==0x7e) continue;
    frame_.push_back(b);
    if (frame_.size()<3) continue;
    const unsigned size=((frame_[1]&7)<<8)|frame_[2];
    if ((frame_[1]&0xf0)!=0xa0 || size<7 || size>516) {
      frame_.clear();
      continue;
    }
    if (frame_.size()==size+2) {
      if (b==0x7e) receive_packet_();
      frame_.clear();
      if (!waiting_) return;
    }
  }
  if (millis()-sent_at_ >= timeout_+((520u*10000u)/parent_->get_baud_rate())) fail_link_();
}

void Spodes::receive_packet_() {
  const uint8_t *p=frame_.data()+1;
  size_t n=frame_.size()-2, h=4+server_.size();
  if (n<h+2 || p[2]!=client_ || !std::equal(server_.begin(),server_.end(),p+3) ||
      !good_fcs(p,n)) return;
  uint8_t control=p[h-1];
  last_io_=millis();
  if (p[0]&8) { fail_link_(); return; }
  if (n!=h+2 && (n<h+5 || !good_fcs(p,h+2))) return;
  if (step_==Step::CLOSE) {
    if ((control & 0xef)==0x63 || (control & 0xef)==0x0f) complete_();
    return;
  }
  if (step_==Step::CONNECT) {
    if ((control & 0xef)!=0x63) { fail_link_(); return; }
    linked_=true;
    waiting_=false;
    step_=Step::ASSOCIATE;
    return;
  }
  if ((control&1) || (control>>5)!=((ns_+1)&7) || ((control>>1)&7)!=nr_ ||
      n<h+7 || p[h+2]!=0xe6 || p[h+3]!=0xe7 || p[h+4]!=0) return;
  ns_=(ns_+1)&7;
  nr_=(nr_+1)&7;
  waiting_=false;
  handle_data_(p+h+5,n-h-7);
}

void Spodes::handle_data_(const uint8_t *p,size_t n) {
  if (step_==Step::ASSOCIATE) {
    if (!accepted(p,n)) { fail_link_(); return; }
    next_();
    return;
  }
  if (n<5 || p[0]!=0xc4 || p[1]!=1 || p[2]!=0xc1 || p[3]>1) { fail_link_(); return; }
  const bool missing=p[3]==1 && (p[4]==4 || p[4]==3 || p[4]==9);
  // One-phase LN maps can use 12/11 rather than 32/31.
  if (missing && p[4]==4 && reg_==5 && !phases_ && !single_alias_ &&
      (absent_ & 0xc0)==0xc0) {
    single_alias_=true;
    factor_[reg_]=0;
    step_=Step::SCALE;
    return;
  }
  double value=0;
  bool valid=false;
  if (!p[3] && step_==Step::SCALE && n==10 && p[4]==2 && p[5]==2 && p[6]==15 && p[8]==22) {
    int exponent=int8_t(p[7]);
    if (exponent>=-12 && exponent<=12 &&
        (p[9]==UNITS[reg_] || (reg_>=16 && (p[9]==0 || p[9]==56)))) {
      const double divisor = reg_<5 ? 1000.0 : (p[9]==56 ? 100.0 : 1.0);
      factor_[reg_]=std::pow(10.0,exponent)/divisor;
      step_=Step::VALUE;
      return;
    }
  } else if (!p[3] && step_==Step::VALUE && number(p+4,n-4,value)) {
    value*=factor_[reg_];
    valid=std::isfinite(float(value)) && !(reg_<5 && value<0) &&
          (reg_<16 || std::abs(value)<=1.0001);
  }
  if (valid) {
    received_mask_|=1u<<reg_;
    if (sensors_[reg_]) sensors_[reg_]->publish_state(float(value));
  } else {
    if (missing && p[4]==4) absent_|=1u<<reg_;
    if (!missing || p[4]!=4 || !auto_sensors_ || entities_ready_) poll_error_=true;
    ESP_LOGD(DL_TAG,"Register slot %u, attribute %u unavailable, result %u",
             unsigned(reg_),step_==Step::SCALE?3:2,unsigned(p[3]?p[4]:0));
  }
  if (scanning_ && reg_==5) {
    if (received_mask_ & 0xc0) phases_=3;
    else if (valid && single_alias_ && (absent_ & 0xc0)==0xc0) phases_=1;
    scanning_=false;
  }
  ++read_index_;
  next_();
}

void Spodes::fail_link_() {
  ESP_LOGW(DL_TAG,"Incomplete DLMS exchange, stage %u",unsigned(step_));
  poll_error_=true;
  waiting_=false;
  last_io_=millis();
  if (linked_ && step_!=Step::CLOSE) step_=Step::CLOSE;
  else complete_();
}

void Spodes::complete_() {
  if (!received_mask_ || !phases_) poll_error_=true;
  if (poll_error_) ESP_LOGW(DL_TAG,"Incomplete DLMS poll, check OBIS access and units");
  if (!entities_ready_ && received_mask_) expose_();
  for (size_t i=0;i<sensors_.size();++i)
    if (sensors_[i] && !(received_mask_ & (1u<<i))) sensors_[i]->publish_state(NAN);
  step_=Step::IDLE;
  finish_poll_(false);
}
}  // namespace esphome::mercury236
