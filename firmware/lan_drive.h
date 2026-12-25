#pragma once
// PAWRIG P1: ASCII UART receiver, no USB/Wi-Fi/heap, never queues motion.
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

namespace lan_drive {
enum class Motion : char { Stop='S', Forward='F', Back='B', Left='L', Right='R' };

struct Wheels { int a, b; }; // -1 / 0 / +1 are motor-terminal polarities.
inline Wheels wheels(Motion m, bool a_is_left=true, bool invert_a=false, bool invert_b=false) {
  int l=0,r=0;
  switch(m) {
    case Motion::Forward: l=1;r=1;break;
    case Motion::Back:    l=-1;r=-1;break;
    case Motion::Left:    l=-1;r=1;break;
    case Motion::Right:   l=1;r=-1;break;
    default: break;
  }
  return {(a_is_left?l:r)*(invert_a?-1:1), (a_is_left?r:l)*(invert_b?-1:1)};
}
inline bool hex8(const char *s) {
  for(int i=0;i<8;i++) if(!((s[i]>='0' && s[i]<='9') || (s[i]>='A' && s[i]<='F'))) return false;
  return true;
}
inline bool seqnum(const char *p, size_t n, uint32_t &v) {
  if(!n || n>10 || *p=='0') return false;
  v=0;
  for(size_t i=0;i<n;i++) {
    if(p[i]<'0'||p[i]>'9') return false;
    uint32_t digit=static_cast<uint32_t>(p[i]-'0');
    if(v>(2147483647u-digit)/10u) return false;
    v=v*10u+digit;
  }
  return true;
}

// Port supplies apply(Motion), uint32_t randomWord(), bool reply(const char*).
// reply is a non-blocking write of a *complete* newline-terminated response.
template<class Port> class Receiver {
 public:
  static constexpr uint32_t ttl=400, coastMs=100, lineMs=100;
  explicit Receiver(Port &port) : port_(port) {}
  // The long wait applies only when all motion is off, the handshake is
  // invalid, and there is no partial frame with its own timeout to service.
  bool dormant() const {
    return !active_ && motion_ == Motion::Stop && !n_ && !cr_;
  }
  void reset(uint32_t now) {
    port_.apply(Motion::Stop); motion_=Motion::Stop; coastAt_=now;
    active_=neutral_=false; seq_=0; n_=0; discard_=cr_=false;
  }
  void invalidate(uint32_t now) {
    stop(now); active_=neutral_=false; seq_=0;
  }
  void tick(uint32_t now) {
    if(active_ && now-last_ >=ttl) invalidate(now);
    if((n_||cr_) && now-first_>=lineMs) bad(now);
  }
  void byte(uint8_t c,uint32_t now) {
    tick(now); // deadline wins even when serial data is continuously available.
    if(discard_) { if(c=='\n') discard_=false; return; }
    if(c=='\n') {
      if(n_) { line_[n_]='\0'; parse(now); }
      n_=0;cr_=false;return;
    }
    if(cr_) { bad(now);return; } // CR is only legal immediately before LF.
    if(!n_) first_=now;
    if(c=='\r') { cr_=true;return; }
    if(c<32||c>126||n_>=sizeof(line_)-1) { bad(now);return; }
    line_[n_++]=static_cast<char>(c);
  }
 private:
  Port &port_;
  char line_[64]={}, token_[9]={};
  size_t n_=0;
  uint32_t last_=0,seq_=0,first_=0,coastAt_=0;
  Motion motion_=Motion::Stop;
  bool active_=false, neutral_=false, discard_=false, cr_=false;

  void bad(uint32_t now) { invalidate(now); n_=0;cr_=false;discard_=true; }
  void stop(uint32_t now) {
    if(motion_!=Motion::Stop) {
      port_.apply(Motion::Stop); motion_=Motion::Stop; coastAt_=now;
    }
  }
  void respond(const char *s,uint32_t now) { if(!port_.reply(s)) invalidate(now); }
  void parse(uint32_t now) {
    if(!strcmp(line_,"P1 STOP")) {
      invalidate(now);respond("P1 STOPPED\n",now);return;
    }
    if(n_==17 && !memcmp(line_,"P1 HELLO ",9) && hex8(line_+9)) {
      invalidate(now);
      char fresh[9];
      snprintf(fresh,sizeof(fresh),"%08lX",static_cast<unsigned long>(port_.randomWord()));
      if(!memcmp(fresh,token_,8)) return; // require another HELLO on collision
      memcpy(token_,fresh,9);
      active_=true; last_=now;
      char msg[32]; snprintf(msg,sizeof(msg),"P1 READY %.8s %s\n",line_+9,token_);
      respond(msg,now); return;
    }
    uint32_t seq;
    if(!active_ || n_<17 || memcmp(line_,"P1 C ",5) || memcmp(line_+5,token_,8)
       || line_[13]!=' ' || line_[n_-2]!=' ' || !seqnum(line_+14,n_-16,seq)) {
      invalidate(now);return;
    }
    char c=line_[n_-1];
    if(!strchr("SFBLR",c)) { invalidate(now);return; }
    if(c=='S') stop(now); // STOP is acted on before acknowledgement/sequence checks.
    if(seq<=seq_) { invalidate(now);return; } // stale frame cannot continue motion
    if(!neutral_ && c!='S') { invalidate(now);return; }
    if(c=='S') neutral_=true;
    seq_=seq;last_=now;
    Motion want=static_cast<Motion>(c);
    if(want!=Motion::Stop && want!=motion_) {
      if(motion_!=Motion::Stop) stop(now); // no queued reversal
      else if(now-coastAt_ >= coastMs) { port_.apply(want);motion_=want; }
    }
    char msg[40]; snprintf(msg,sizeof(msg),"P1 ACK %s %lu\n",token_,static_cast<unsigned long>(seq));
    respond(msg,now);
  }
};
} // namespace lan_drive
