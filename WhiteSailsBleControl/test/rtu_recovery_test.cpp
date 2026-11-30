#include "bounded_modbus.h"
#include <vector>
#include <cstdio>

// Fallbacks allow behavioral RED execution against the pre-recovery interface.
template<class T> auto begin(T& m,uint8_t fn,uint16_t a,uint16_t n,int)->decltype(m.beginRead(fn,a,n,2000)){return m.beginRead(fn,a,n,2000);}
template<class T> uint8_t begin(T&,uint8_t,uint16_t,uint16_t,long){return 0xe8;}
template<class T> auto poll(T& m,uint8_t& r,int)->decltype(m.pollRead(r)){return m.pollRead(r);}
template<class T> bool poll(T&,uint8_t&,long){return false;}
template<class T> auto service(T& m,int)->decltype(m.serviceRecovery(),void()){m.serviceRecovery();}
template<class T> void service(T&,long){}
template<class T> auto recovering(const T& m,int)->decltype(m.recovering()){return m.recovering();}
template<class T> bool recovering(const T&,long){return false;}
template<class T> auto pending(const T& m,int)->decltype(m.readPending()){return m.readPending();}
template<class T> bool pending(const T&,long){return false;}
template<class T> auto cancel(T& m,int)->decltype(m.cancelRead()){return m.cancelRead();}
template<class T> bool cancel(T&,long){return false;}
template<class T> auto state(const T& m,int)->decltype(m.linkState()){return m.linkState();}
template<class T> unsigned state(const T&,long){return 99;}
template<class T> auto discarded(const T& m,int)->decltype(m.discardedBytes()){return m.discardedBytes();}
template<class T> unsigned discarded(const T&,long){return 0;}
template<class T> auto recoveries(const T& m,int)->decltype(m.recoveryCount()){return m.recoveryCount();}
template<class T> unsigned recoveries(const T&,long){return 0;}
template<class T> auto lastError(const T& m,int)->decltype(m.lastError()){return m.lastError();}
template<class T> unsigned lastError(const T&,long){return 0;}
static unsigned checks=0,failures=0;
static void check(bool ok,const char* label){++checks;if(!ok){++failures;std::printf("FAIL: %s\n",label);}}
static std::vector<uint8_t> frame(std::vector<uint8_t> p){uint16_t c=0xffff;for(auto b:p){c^=b;for(int i=0;i<8;++i)c=(c&1)?(c>>1)^0xa001:c>>1;}p.push_back(c&255);p.push_back(c>>8);return p;}
struct Wire:ws::RtuIo {
  uint32_t now=0,arrival=0,writeDelay=0,readDelay=0;unsigned writes=0,waits=0,reads=0;size_t pos=0;
  bool isReady=true,noise=false,partial=false;
  std::vector<uint8_t> reply,request;
  bool ready()const{return isReady;}
  uint32_t nowMs()const override{return now;}
  int available()override{return noise?1:(writes&&uint32_t(now-arrival)<0x80000000u?int(reply.size()-pos):0);}
  int read()override{++reads;if(noise){now+=readDelay;return 0x77;}if(!available())return -1;now+=readDelay;return reply[pos++];}
  size_t write(const uint8_t* p,size_t n)override{++writes;request.assign(p,p+n);now+=writeDelay;return partial?3:n;}
  void waitOneMs()override{++now;++waits;}
};
static bool run(Wire& w,ws::RtuMaster& m,uint32_t ms,uint8_t& result){for(uint32_t i=0;i<=ms;++i){if(poll(m,result,0))return true;++w.now;}return false;}
static void idle(Wire& w,ws::RtuMaster& m,uint32_t ms){for(uint32_t i=0;i<ms;++i){++w.now;service(m,0);}}
int main(){
  for(unsigned arrival:{90u,300u,1500u}){Wire w;w.arrival=arrival;w.reply=frame({1,3,4,0,42,0,43});ws::RtuMaster m(w);
    check(begin(m,3,0,2,0)==0,"async read accepted");check(pending(m,0),"async lease visible");uint8_t result=0xff;
    check(run(w,m,2010,result)&&result==0,"late valid reply within telemetry budget succeeds");
    check(w.waits==0&&w.writes==1,"async pump never sleeps or retries");check(m.getResponseBuffer(0)==42&&m.getResponseBuffer(1)==43,"async exact values decoded");
    check(!pending(m,0)&&state(m,0)==0,"async completion releases lease");check(!poll(m,result,0),"completion delivered once");}
  {Wire w;ws::RtuMaster m(w);check(begin(m,3,0,2,0)==0,"silent async accepted");uint8_t r=0;
    check(run(w,m,2010,r)&&r==0xe2&&w.now==2000,"whole async exchange deadline is 2000ms");
    check(recovering(m,0)&&state(m,0)==2&&!m.readSynchronized(),"timeout enters observable recovery");
    const ws::RtuFirstFault first=m.firstFault()?*m.firstFault():ws::RtuFirstFault{};check(recoveries(m,0)==1,"one recovery episode counted");
    w.arrival=w.now+10;w.reply=frame({1,3,4,0,99,0,98});w.pos=0;
    check(begin(m,3,44,2,0)==0xe8&&w.writes==1,"same-shaped different-address read blocked in quarantine");
    idle(w,m,1999);check(recovering(m,0),"no recovery before 2000ms after fault");
    idle(w,m,1);check(!recovering(m,0)&&m.readSynchronized(),"read gate reopens after horizon and quiet");
    check(discarded(m,0)==9&&w.pos==9,"late same-shaped reply drained, never reused");
    check(m.firstFault()&&m.firstFault()->atMs==first.atMs&&m.firstFault()->code==first.code,"recovery preserves immutable first fault");
    w.reply=frame({1,3,4,0,7,0,8});w.pos=0;w.arrival=w.now+10;
    check(begin(m,3,44,2,0)==0&&run(w,m,100,r)&&r==0&&m.getResponseBuffer(0)==7,"fresh read recovers with fresh data only");
    check(lastError(m,0)==0xe2,"latest RTU failure remains visible after successful recovery");}
  {Wire w;ws::RtuMaster m(w);check(m.readCoils(16384,1)==0xe2,"synchronous timeout retained");
    idle(w,m,1950);w.noise=true;const unsigned oldReads=w.reads;service(m,0);
    check(w.reads-oldReads<=64,"recovery drain work bounded to64 bytes per tick");idle(w,m,100);check(recovering(m,0),"continuous noise prevents recovery");
    w.noise=false;idle(w,m,99);check(recovering(m,0),"100ms quiet interval required");idle(w,m,1);check(!recovering(m,0),"quiet recovery resumes ordinary reads");}
  {Wire w;ws::RtuMaster m(w);check(begin(m,3,0,2,0)==0&&cancel(m,0),"unsent telemetry cancellable");
    check(!recovering(m,0)&&w.writes==0,"unsent cancel cannot taint UART correlation");
    uint8_t r=0;check(begin(m,3,0,2,0)==0,"second async accepted");for(int i=0;i<6;++i){poll(m,r,0);++w.now;}
    check(w.writes==1&&cancel(m,0)&&recovering(m,0),"transmitted cancel enters quarantine");
    check(!pending(m,0)&&!poll(m,r,0),"cancel does not leak stale completion");}
  {Wire w;ws::RtuMaster m(w);check(begin(m,3,0,2,0)==0,"exclusive pending read accepted");
    check(m.writeSingleCoil(16384,1)==0xe8&&w.writes==0,"mutation cannot steal pending read lease");
    check(m.readCoils(16384,1)==0xe8&&w.writes==0,"sync read cannot steal async lease");}
  {Wire w;w.isReady=false;ws::RtuMaster m(w);check(m.readCoils(16384,1)==0xe7&&w.writes==0,"unready UART fails before write");
    check(state(m,0)==3&&m.firstFault()&&m.firstFault()->tx==0,"unready diagnostics truthful");}
  {Wire w;w.partial=true;ws::RtuMaster m(w);check(m.writeSingleCoil(16384,1)==0xe7&&w.writes==1,"partial ON fails without retry");
    check(m.firstFault()&&m.firstFault()->tx==3&&recovering(m,0),"partial acceptance recorded and quarantined");}
  {Wire w;w.now=0xfffffff0u;ws::RtuMaster m(w);check(m.readCoils(16384,1)==0xe2,"rollover timeout preserved");
    idle(w,m,2000);check(!recovering(m,0),"recovery horizon handles clock rollover");}
  {Wire w;ws::RtuMaster m(w);m.readCoils(16384,1);w.reply=frame({1,5,0x40,0,0,0});w.pos=0;w.arrival=w.now+5;
    check(m.writeSingleCoil(16384,0)==0,"exact echo OFF remains available during quarantine");
    check(recovering(m,0),"successful OFF does not certify read recovery");}
  {Wire w;w.writeDelay=80;w.reply=frame({1,1,1,0});ws::RtuMaster m(w);
    check(m.readCoils(16384,1)==0xe2,"driver delay cannot turn over-budget transaction into success");
    check(w.pos==0,"expired write budget does not consume or certify response");}
  {Wire w;ws::RtuMaster m(w);m.readCoils(16384,1);idle(w,m,1950);
    w.arrival=w.now;w.reply=frame({1,1,1,0});w.pos=0;service(m,0);
    idle(w,m,50);check(recovering(m,0),"late bytes near horizon postpone recovery until100ms quiet");
    idle(w,m,50);check(!recovering(m,0),"near-boundary stale frame fully drained before reopening");}
  {Wire w;ws::RtuMaster m(w);m.readCoils(16384,1);idle(w,m,1999);++w.now;
    w.arrival=w.now;w.reply=frame({1,1,1,0});w.pos=0;w.readDelay=1;service(m,0);
    check(recovering(m,0),"clock tick during drain cannot wrap elapsed quiet into premature recovery");
    idle(w,m,99);check(recovering(m,0),"drain completion restarts entire100ms quiet interval");
    idle(w,m,1);check(!recovering(m,0),"drain with moving clock recovers after true quiet interval");}
  {Wire w;ws::RtuMaster m(w);check(begin(m,4,0,1,0)==0xe6&&!pending(m,0)&&w.writes==0,"unsupported async function rejected without lease");
    check(begin(m,3,65535,2,0)==0xe6&&!pending(m,0)&&w.writes==0,"async address overflow rejected");}
  {Wire w;w.reply=frame({1,3,4,0,1,0,2});w.reply.back()^=1;w.arrival=90;ws::RtuMaster m(w);uint8_t r=0;
    check(begin(m,3,0,2,0)==0&&run(w,m,200,r)&&r==0xe3,"late async bad CRC remains rejected");
    check(m.getResponseBuffer(0)==0&&recovering(m,0),"corrupt async frame cannot publish data");}
  std::printf("RTU recovery: %u checks, %u failures\n",checks,failures);return failures?1:0;
}
