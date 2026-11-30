#include "control_engine.h"
#include <cstdio>
#include <cstring>
#include <initializer_list>

struct Bus : ws::ControlBus {
  uint32_t now=1000; unsigned reads=0,writes=0; uint32_t requestSession=0,requestAt=0;
  uint32_t nowMs() const override{return now;}
  uint8_t writeCoil(uint16_t,bool,uint16_t) override{++writes;return 0;}
  uint8_t readCoils(uint16_t,uint16_t,uint16_t& bits,uint16_t) override{++reads;bits=0;return 0;}
  uint8_t writeSettings(const uint16_t*,uint16_t) override{++writes;return 0;}
  uint8_t readSettings(uint16_t*,uint16_t) override{++reads;return 0;}
  void useRequest(uint32_t session,uint32_t at){requestSession=session;requestAt=at;}
};
// Red-stage adapter exercises old behavior before the bus-availability API exists.
template<class T> auto tick(T& e,const ws::Context& c,bool available,int)->decltype(e.tick(c,available),void()){e.tick(c,available);}
template<class T> void tick(T& e,const ws::Context& c,bool,long){e.tick(c);}
int main(){
 unsigned failures=0;
 auto check=[&](bool pass,const char* message){if(!pass){++failures;std::printf("FAIL %s\n",message);}};
 for(auto kind:{ws::Kind::Start,ws::Kind::Stop,ws::Kind::Settings}){
  Bus b;ws::ControlEngine e(b);ws::Context c{b.now,7,true,true,false};
  ws::Request r{kind,7,b.now,{1,2,3,4,5}};
  check(e.submit(r,c)==ws::Admission::Accepted,"fresh request admitted");
  tick(e,c,false,0);check(b.reads==0&&b.writes==0,"occupied telemetry UART must not run a control transaction");
  b.now+=500;c.nowMs=b.now;tick(e,c,false,0);
  ws::Result result{};check(e.pollResult(result)&&!result.ok&&!std::strcmp(result.stage,"expired"),"waiting request expires at original500ms lease");
  tick(e,c,true,0);check(b.reads==0&&b.writes==0,"expired request is never replayed on recovered UART");
 }
 Bus b;ws::ControlEngine e(b);ws::Context c{b.now,9,true,true,false};
 ws::Request r{ws::Kind::Start,9,b.now,{}};e.submit(r,c);
 tick(e,c,false,0);b.now+=100;c.nowMs=b.now;tick(e,c,true,0);tick(e,c,true,0);
 check(b.writes==1,"unexpired queued Start proceeds once UART available");
 check(b.requestSession==9&&b.requestAt==1000,"original command lease reaches UART boundary");
 std::printf("control wait: %u failures\n",failures);return failures?1:0;
}
