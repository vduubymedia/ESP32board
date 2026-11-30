#include "bounded_modbus.h"
#include <vector>
#include <cstdio>
#include <cstdlib>
#include <cstring>

static int checks=0;
static void check(bool ok,const char* what) { ++checks; if(!ok) { std::fprintf(stderr,"FAIL: %s\n",what); std::exit(1); } }
static uint16_t crc(const std::vector<uint8_t>& p) {
  uint16_t c=0xffff;
  for(size_t i=0;i<p.size();++i) { c^=p[i]; for(int b=0;b<8;++b)c=(c&1)?(c>>1)^0xa001:c>>1; }
  return c;
}
static std::vector<uint8_t> frame(std::vector<uint8_t> p) { uint16_t c=crc(p); p.push_back(c&255); p.push_back(c>>8); return p; }
struct Fake : ws::RtuIo {
  uint32_t now=0,delay=0,writtenAt=0,perByteDelay=0; size_t pos=0; bool wrote=false,noise=false,shortWrite=false,cancelWrite=false;
  std::vector<uint8_t> reply,request;
  uint32_t nowMs() const override { return now; }
  int available() override { return noise?1:(wrote && uint32_t(now-writtenAt)>=delay+pos*perByteDelay && pos<reply.size()); }
  int read() override { if(noise)return 0x7f; return available()?reply[pos++]:-1; }
  size_t write(const uint8_t* b,size_t n) override { if(cancelWrite)return size_t(-1);request.assign(b,b+n); wrote=true;writtenAt=now;return shortWrite?0:n; }
  void waitOneMs() override { ++now; }
};
int main() {
  { Fake f; f.reply=frame({1,5,0x40,0,0xff,0}); ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16384,1)==0,"valid ON echo accepted");
    check(f.request==frame({1,5,0x40,0,0xff,0}),"Boolean ON encodes FF00 at C1 offset"); }
  { Fake f; f.reply=frame({1,5,0x40,1,0,0});ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16385,0)==0,"valid OFF echo accepted"); }
  { Fake f;f.reply=frame({1,5,0x40,1,0xff,0});ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16384,1)!=0,"wrong coil echo denied"); }
  { Fake f;f.reply=frame({1,5,0x40,0,0xff,0});ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16384,0)!=0,"stale ON echo cannot confirm OFF"); }
  { Fake f;f.reply=frame({1,5,0x40,0,0xff,0});f.reply.back()^=1;ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16384,1)!=0,"bad CRC denied"); }
  { Fake f;f.reply=frame({2,5,0x40,0,0xff,0});ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16384,1)!=0,"wrong slave denied"); }
  { Fake f;f.reply=frame({1,6,0x40,0,0xff,0});ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16384,1)!=0,"wrong function denied"); }
  { Fake f;f.reply=frame({1,0x85,2});ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16384,1)==2,"CRC-validated exception returned"); }
  { Fake f;f.reply=frame({1,0x85,2});f.reply.back()^=1;ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16384,1)!=2,"bad exception CRC is not trusted"); }
  { Fake f;ws::RtuMaster m(f);m.begin(1);check(m.writeSingleCoil(16384,1,75)!=0,"lost ON response fails");
    check(f.now<=75,"deadline includes quiet gap and RX");check(f.request.size()==8,"lost response does not retry ON"); }
  { Fake f;f.now=0xfffffff0u;ws::RtuMaster m(f);m.begin(1);check(m.writeSingleCoil(16384,0,75)!=0,"rollover timeout fails");
    check(uint32_t(f.now-0xfffffff0u)<=75,"deadline handles rollover"); }
  { Fake f;f.noise=true;ws::RtuMaster m(f);m.begin(1);check(m.writeSingleCoil(16384,1,75)!=0,"continuous RX noise refused");check(!f.wrote,"no command on noisy bus");check(f.now<=75,"noise drain bounded"); }
  { Fake f;f.shortWrite=true;ws::RtuMaster m(f);m.begin(1);check(m.writeSingleCoil(16384,1)!=0,"short serial write fails"); }
  { Fake f;f.reply=frame({1,1,2,0x01,0x04});ws::RtuMaster m(f);m.begin(1);check(m.readCoils(16384,15)==0,"coil block read");check(m.getResponseBuffer(0)==0x401,"coil bytes little endian"); }
  { Fake f;f.reply=frame({1,2,1,6});ws::RtuMaster m(f);m.begin(1);check(m.readDiscreteInputs(0,3)==0,"discrete read");check(m.getResponseBuffer(0)==6,"X bit mask"); }
  { Fake f;f.reply=frame({1,3,4,0x01,0x02,0x03,0x04});ws::RtuMaster m(f);m.begin(1);check(m.readHoldingRegisters(0,2)==0,"register read");check(m.getResponseBuffer(0)==0x102&&m.getResponseBuffer(1)==0x304,"register bytes big endian"); }
  { Fake f;f.reply=frame({1,3,2,0,1});ws::RtuMaster m(f);m.begin(1);check(m.readHoldingRegisters(0,2)!=0,"short valid-CRC register reply denied");check(m.getResponseBuffer(0)==0,"failed reply does not populate buffer"); }
  { Fake f;f.reply=frame({1,3,255,0,1});ws::RtuMaster m(f);m.begin(1);check(m.readHoldingRegisters(0,2)!=0,"oversized byte count denied"); }
  { Fake f;f.reply=frame({1,16,0,0,0,5});ws::RtuMaster m(f);m.begin(1);for(int i=0;i<5;++i)m.setTransmitBuffer(i,uint16_t(i+1));
    check(m.writeMultipleRegisters(0,5)==0,"FC16 settings echo accepted");
    check(f.request==frame({1,16,0,0,0,5,10,0,1,0,2,0,3,0,4,0,5}),"five settings one contiguous request"); }
  { Fake f;f.reply=frame({1,16,0,1,0,5});ws::RtuMaster m(f);m.begin(1);check(m.writeMultipleRegisters(0,5)!=0,"wrong settings address denied"); }
  { Fake f;f.reply=frame({1,16,0,0,0,4});ws::RtuMaster m(f);m.begin(1);check(m.writeMultipleRegisters(0,5)!=0,"wrong settings quantity denied"); }
  { Fake f;ws::RtuMaster m(f);m.begin(1);check(m.readHoldingRegisters(0,0)!=0,"zero count denied");check(m.readHoldingRegisters(0,17)!=0,"oversized count denied");check(!f.wrote,"invalid requests do not reach bus"); }
  { Fake f;ws::RtuMaster m(f);m.begin(1);check(m.readCoils(16384,1,75)!=0,"first coil read timeout");
    f.reply=frame({1,1,1,0});f.pos=0;f.wrote=false;
    check(m.readCoils(16393,1,75)!=0,"late prior FC1 zero cannot certify unrelated C10");check(!f.wrote,"ambiguous channel does not issue more reads"); }
  { Fake f;ws::RtuMaster m(f);m.begin(1);check(m.readCoils(16384,1,75)!=0,"timeout taints read correlation");
    f.reply=frame({1,5,0x40,0,0,0});f.pos=0;f.wrote=false;
    check(m.writeSingleCoil(16384,0)==0,"exact-echo OFF cleanup allowed after desync"); }
  { Fake f;f.reply=frame({1,1,1,0});f.reply.push_back(0xff);ws::RtuMaster m(f);m.begin(1);
    check(m.readCoils(16384,1)!=0,"valid prefix with extra immediate bytes rejected"); }
  { Fake f;f.reply=frame({1,1,1,0});f.perByteDelay=5;ws::RtuMaster m(f);m.begin(1);
    check(m.readCoils(16384,1)==0,"CRC-valid frame within budget accepted without wire timestamps"); }
  { Fake f;f.reply=frame({1,1,1,0});f.perByteDelay=20;ws::RtuMaster m(f);m.begin(1);
    check(m.readCoils(16384,1)!=0,"partial frame cannot exceed complete exchange deadline"); }
  { Fake f;f.cancelWrite=true;ws::RtuMaster m(f);m.begin(1);
    check(m.writeSingleCoil(16384,1)!=0,"revoked session cancels before UART write");
    check(f.request.empty(),"cancelled authorization sent no bytes");
    check(m.readSynchronized(),"pretransmit authorization abort does not poison read correlation");
    f.cancelWrite=false;f.reply=frame({1,1,1,0});
    check(m.readCoils(16384,1)==0,"monitoring continues after deliberate zero-byte cancellation"); }
  std::printf("PASS: %d RTU checks\n",checks);return 0;
}
