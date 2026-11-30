#include "bounded_modbus.h"
#include <vector>
#include <cstdio>
#include <cstring>

struct Snapshot {
  bool present=false;
  unsigned code=0,fn=0,addr=0,arg=0,rx=0,buffered=0,tx=0;
  uint32_t atMs=0,elapsedMs=0,sinceRxMs=0;
  const char* phase="";
};
// This fallback permits an executable red test against the original interface.
template<class Master> auto snapshot(const Master& master,int) -> decltype(master.firstFault(),Snapshot()) {
  Snapshot s;const auto* f=master.firstFault();if(!f)return s;
  s.present=true;s.code=f->code;s.fn=f->fn;s.addr=f->addr;s.arg=f->arg;
  s.rx=f->rx;s.buffered=f->buffered;s.tx=f->tx;s.atMs=f->atMs;
  s.elapsedMs=f->elapsedMs;s.sinceRxMs=f->sinceRxMs;s.phase=f->phase;return s;
}
template<class Master> Snapshot snapshot(const Master&,long) {return {};}
static std::vector<uint8_t> frame(std::vector<uint8_t> p) {
  uint16_t c=0xffff;for(auto b:p){c^=b;for(int i=0;i<8;++i)c=(c&1)?(c>>1)^0xa001:c>>1;}
  p.push_back(c&255);p.push_back(c>>8);return p;
}
struct Wire:ws::RtuIo {
  uint32_t us=0,writtenUs=0,pauseMs=0,gapUs=0,msOffset=0;size_t pos=0,writes=0;
  bool paused=false,cancel=false,partial=false,noise=false;
  std::vector<uint8_t> reply,request;
  uint32_t nowMs()const override{return msOffset+us/1000;}
  int available()override {
    if(noise)return 1;if(!writes)return 0;size_t n=pos;
    while(n<reply.size()&&writtenUs+1000+n*287+(n?gapUs:0)<=us)++n;
    return int(n-pos);
  }
  int read()override{if(noise)return 0x7f;return available()?reply[pos++]:-1;}
  size_t write(const uint8_t* b,size_t n)override {
    if(cancel)return ws::kRtuWriteCancelled;
    ++writes;writtenUs=us;request.assign(b,b+n);return partial?3:n;
  }
  void waitOneMs()override {
    if(pos==1&&pauseMs&&!paused){us+=pauseMs*1000;paused=true;}else us+=1000;
  }
  void next(std::vector<uint8_t> bytes){reply=bytes;pos=0;writes=0;paused=false;}
};
static unsigned checks=0,failed=0;
static void check(bool condition,const char* name){++checks;if(!condition){++failed;std::printf("FAIL: %s\n",name);}}
static bool phase(const Snapshot& s,const char* p){return s.present&&!std::strcmp(s.phase,p);}
int main(){
  {Wire w;ws::RtuMaster m(w);check(!snapshot(m,0).present,"no snapshot before fault");
   w.reply=frame({1,1,1,0});check(m.readCoils(16384,1)==0,"healthy read unchanged");
   check(!snapshot(m,0).present,"healthy read does not create snapshot");}
  {Wire w;ws::RtuMaster m(w);check(m.readHoldingRegisters(0x7008,2)==0xe2,"timeout code unchanged");
   const auto f=snapshot(m,0);check(phase(f,"receive")&&f.code==0xe2&&f.rx==0&&f.buffered==0,"no-response timeout captured");
   check(f.fn==3&&f.addr==0x7008&&f.arg==2&&f.tx==8&&f.elapsedMs==75&&f.atMs==75,"request and timeout timing captured");
   check(f.sinceRxMs==0,"no consumed byte has zero sinceRxMs");
   check(m.readHoldingRegisters(0,6)==0xe8&&w.writes==1,"latched read does not transmit");
   w.next(frame({1,5,0x40,0,0,0}));check(m.writeSingleCoil(16384,0)==0,"exact OFF cleanup remains available");
   auto after=snapshot(m,0);check(after.present&&after.code==f.code&&after.addr==f.addr&&after.atMs==f.atMs,"successful cleanup and E8 preserve first fault");
   w.next({});check(m.writeSingleCoil(16385,0)==0xe2,"failed cleanup unchanged");
   after=snapshot(m,0);check(after.present&&after.addr==f.addr&&after.atMs==f.atMs,"failed cleanup preserves first fault");}
  {Wire w;w.reply=frame({1,1,1,0});w.pauseMs=3;ws::RtuMaster m(w);
   check(m.readCoils(16384,1)==0,"scheduler pause must not reject a valid buffered frame");
   check(!snapshot(m,0).present,"task scheduling pause is not a measured wire fault");}
  {Wire w;w.reply=frame({1,1,1,0});w.gapUs=2000;ws::RtuMaster m(w);
   check(m.readCoils(16384,1)==0,"valid CRC frame within budget is accepted without wire timestamps");
   check(!snapshot(m,0).present,"task polling cannot establish an electrical inter-character gap");}
  {Wire w;w.reply=frame({1,3,2,0,42});w.reply.back()^=1;ws::RtuMaster m(w);
   check(m.readHoldingRegisters(5,1)==0xe3,"CRC error unchanged");const auto f=snapshot(m,0);
   check(phase(f,"crc")&&f.rx==7&&f.tx==8,"CRC failure phase captured");}
  {Wire w;w.partial=true;ws::RtuMaster m(w);check(m.writeSingleCoil(16384,1)==0xe7,"partial write unchanged");
   const auto f=snapshot(m,0);check(phase(f,"write")&&f.tx==3&&f.arg==0xff00&&f.rx==0,"partial write records actual bytes and coil value");}
  {Wire w;w.noise=true;ws::RtuMaster m(w);check(m.readCoils(16384,1)==0xe2,"noise drain bounded");
   const auto f=snapshot(m,0);check(phase(f,"drain")&&f.tx==0&&f.rx==0&&f.elapsedMs==75,"drain timeout distinguished from no reply");}
  {Wire w;w.cancel=true;ws::RtuMaster m(w);check(m.writeSingleCoil(16384,1)==ws::kWriteCancelledBeforeTransmission,"authorization cancellation unchanged");
   check(!snapshot(m,0).present&&m.readSynchronized()&&w.writes==0,"unsent cancellation is not transport fault");}
  {Wire w;w.reply=frame({1,0x83,2});ws::RtuMaster m(w);check(m.readHoldingRegisters(0,1)==2,"valid PLC exception unchanged");
   check(!snapshot(m,0).present&&m.readSynchronized(),"ordinary PLC exception does not invent transport latch");}
  {Wire w;w.reply=frame({1,0x83,ws::kWriteCancelledBeforeTransmission});ws::RtuMaster m(w);
   check(m.readHoldingRegisters(0,1)==0xe1,"reserved on-wire exception stays rejected");
   check(phase(snapshot(m,0),"exception"),"invalid exception initiating fault retained");}
  {Wire w;w.reply=frame({2,1,1,0});ws::RtuMaster m(w);check(m.readCoils(16384,1)==0xe0,"wrong slave unchanged");
   const auto f=snapshot(m,0);check(phase(f,"slave")&&f.rx==1,"slave mismatch distinguished");}
  {Wire w;w.reply=frame({1,2,1,0});ws::RtuMaster m(w);check(m.readCoils(16384,1)==0xe1,"wrong function unchanged");
   const auto f=snapshot(m,0);check(phase(f,"function")&&f.rx==2,"function mismatch distinguished");}
  {Wire w;w.reply=frame({1,1,2,0,0});ws::RtuMaster m(w);check(m.readCoils(16384,1)==0xe4,"wrong length unchanged");
   const auto f=snapshot(m,0);check(phase(f,"length")&&f.rx==3,"byte count mismatch distinguished");}
  {Wire w;w.reply=frame({1,5,0x40,1,0xff,0});ws::RtuMaster m(w);check(m.writeSingleCoil(16384,1)==0xe5,"wrong echo unchanged");
   const auto f=snapshot(m,0);check(phase(f,"echo")&&f.rx==8&&f.arg==0xff00,"wrong echo retains requested coil value");}
  {Wire w;w.reply=frame({1,1,1,0});w.reply.push_back(0xff);ws::RtuMaster m(w);check(m.readCoils(16384,1)==0xe4,"trailing byte unchanged");
   const auto f=snapshot(m,0);check(phase(f,"trailing")&&f.rx==6&&f.buffered==1,"trailing byte distinguished from gap");}
  {Wire w;ws::RtuMaster m(w);check(m.readCoils(16384,1,4)==0xe6,"invalid transaction timeout unchanged");
   const auto f=snapshot(m,0);check(phase(f,"request")&&f.tx==0&&w.writes==0,"invalid request has no transmission");}
  {Wire w;w.msOffset=0xfffffff0u;ws::RtuMaster m(w);check(m.readCoils(16384,1)==0xe2,"rollover timeout unchanged");
   const auto f=snapshot(m,0);check(f.present&&f.elapsedMs==75&&f.atMs==59,"snapshot timing handles millis rollover");
   ws::RtuMaster rebooted(w);check(!snapshot(rebooted,0).present,"new instance represents clean boot snapshot");}
  std::printf("RTU first fault: %u checks, %u failures\n",checks,failed);return failed?1:0;
}
