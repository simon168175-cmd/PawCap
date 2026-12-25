#include "../firmware/lan_drive.h"
#include <cassert>
#include <string>
#include <vector>
#include <utility>
using namespace lan_drive;
struct FakePort {
  uint32_t id=0xC0010000;
  Motion move=Motion::Stop;
  bool writable=true;
  std::string out;
  std::vector<Motion> changes;
  void apply(Motion m){move=m;changes.push_back(m);}
  uint32_t randomWord(){return ++id;}
  bool reply(const char *msg){out=msg;return writable;}
};
struct Fixture {
  FakePort io;
  Receiver<FakePort> rx{io};
  uint32_t now;
  std::string tok;
  explicit Fixture(uint32_t t=0):now(t){rx.reset(now);}
  void wait(uint32_t d){now+=d;rx.tick(now);}
  void chars(std::string s){for(unsigned char c:s)rx.byte(c,now);}
  void line(const std::string &s){chars(s+"\n");}
  void cmd(unsigned seq,char dir){line("P1 C "+tok+" "+std::to_string(seq)+" "+dir);}
  void hello(){line("P1 HELLO 1234ABCD"); assert(io.out.find("P1 READY 1234ABCD ")==0);
    tok=io.out.substr(18,8);assert(io.out=="P1 READY 1234ABCD "+tok+"\n");}
  void arm(){hello();cmd(1,'S');assert(io.out=="P1 ACK "+tok+" 1\n");}
  void running(){wait(120);arm();cmd(2,'F');assert(io.move==Motion::Forward);}
};

int main(){
  // PM1 may use its blocking wait only when unlinked/stopped and no partial
  // packet exists. UART input wakes the owner without losing the first HELLO.
  {Fixture f; assert(f.rx.dormant());f.chars("P");assert(!f.rx.dormant());
   f.chars("1 HELLO 1234ABCD\n");assert(!f.rx.dormant());f.wait(400);assert(f.rx.dormant());
   f.arm();assert(!f.rx.dormant());f.cmd(2,'F');assert(!f.rx.dormant());
   f.line("P1 STOP");assert(f.rx.dormant());f.chars("\r");assert(!f.rx.dormant());
   f.chars("\n");assert(f.rx.dormant());}
  for (auto args: {std::pair<Motion,std::pair<int,int>>{Motion::Stop,{0,0}},
        {Motion::Forward,{1,1}}, {Motion::Back,{-1,-1}}, {Motion::Left,{-1,1}}, {Motion::Right,{1,-1}}}) {
    auto w=wheels(args.first);assert(w.a==args.second.first && w.b==args.second.second);
    auto v=wheels(args.first,false,true,false);assert(v.a==-w.b && v.b==w.a);
  }
  {Fixture f; f.wait(200);f.line("serial ready");f.line("F");f.line("P1 C C0010001 2 F");
   assert(f.io.move==Motion::Stop && f.io.out.empty());f.hello();f.cmd(1,'F');
   f.cmd(2,'S');f.cmd(3,'F');assert(f.io.move==Motion::Stop);}
  for (auto dir: std::string("FBLR")) {
    Fixture f;f.wait(500);f.arm();f.cmd(2,dir);assert(f.io.move==static_cast<Motion>(dir));
    f.wait(399);assert(f.io.move==static_cast<Motion>(dir));f.wait(1);assert(f.io.move==Motion::Stop);
    f.cmd(3,dir);assert(f.io.move==Motion::Stop);
  }
  {Fixture f;f.running();f.wait(200);f.cmd(3,'F');f.wait(399);assert(f.io.move==Motion::Forward);
   f.cmd(4,'S');assert(f.io.move==Motion::Stop);f.cmd(3,'F');assert(f.io.move==Motion::Stop);
   f.wait(120);f.cmd(5,'F');assert(f.io.move==Motion::Stop);}
  {Fixture f;f.running();f.cmd(3,'B');assert(f.io.move==Motion::Stop);f.wait(99);f.cmd(4,'B');
   assert(f.io.move==Motion::Stop);f.wait(1);assert(f.io.move==Motion::Stop);
   f.cmd(5,'B');assert(f.io.move==Motion::Back);
   f.wait(120);f.cmd(6,'S');f.cmd(7,'L');assert(f.io.move==Motion::Stop);
   f.wait(100);f.cmd(8,'L');assert(f.io.move==Motion::Left);}
  {Fixture f;f.running();auto old=f.tok;f.hello();assert(old!=f.tok && f.io.move==Motion::Stop);
   f.cmd(1,'S');f.wait(120);f.line("P1 C "+old+" 11 R");assert(f.io.move==Motion::Stop);}
  {Fixture f;f.running();f.io.out.clear();f.line("P1 STOP");assert(f.io.move==Motion::Stop);
   assert(f.io.out=="P1 STOPPED\n");f.wait(120);f.cmd(3,'F');assert(f.io.move==Motion::Stop);}
  {Fixture f(0xFFFFFF60);f.running();f.wait(399);assert(f.io.move==Motion::Forward);
   f.wait(1);assert(f.io.move==Motion::Stop);}
  {Fixture f;f.wait(150);f.arm();f.wait(400);f.cmd(2,'F');assert(f.io.move==Motion::Stop);}
  {Fixture f;f.running();f.chars("P1 C "+f.tok+" 3 F");f.wait(100);assert(f.io.move==Motion::Stop);
   f.chars("\n");f.cmd(4,'F');assert(f.io.move==Motion::Stop);}
  {Fixture f;f.running(); f.io.writable=false;f.cmd(3,'F');assert(f.io.move==Motion::Stop);}
  {Fixture f;f.running(); f.line("P1 C "+f.tok+" 2147483647 S"); f.line("P1 C "+f.tok+" 2147483648 F");
   f.wait(120);f.cmd(1,'F');assert(f.io.move==Motion::Stop);}
  for (const auto &s:std::vector<std::string>{
      "B","serial ready","1","P1 C C0010001 02 F","P1 C C0010001 -3 F",
      "P1 C C0010001 2147483648 F","P1 C C0010001 0000000000002 F",
      "P1 C C0010001 3 F ","P1 C C0010001 3 F\rgarbage","P1 C C0010001 3 FF",
      std::string("P1 C C0010001 3 F\0",18),std::string(120,'X')+"P1 STOP"}) {
    Fixture f; f.running();f.line(s);assert(f.io.move==Motion::Stop);
    f.wait(120);f.cmd(4,'F');assert(f.io.move==Motion::Stop);
  }
  {Fixture f;f.running();f.chars("P1 C "+f.tok+" 3 S\r\n");assert(f.io.move==Motion::Stop);}
  puts("PASS: cold start; nonce+neutral; four directions/mapping; parsing, stop, replay, TTL, rollover, reversal and no queued start.");
}
