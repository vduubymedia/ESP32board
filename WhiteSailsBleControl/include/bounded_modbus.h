#pragma once
#include "control_bus_status.h"
#include <stddef.h>
#include <stdint.h>

namespace ws {
// Only a proved zero-byte authorization cancellation may return this sentinel.
static constexpr size_t kRtuWriteCancelled = size_t(-1);
struct RtuIo {
  virtual ~RtuIo() {}
  virtual bool ready() const { return true; }
  virtual uint32_t nowMs() const = 0;
  virtual int available() = 0;
  virtual int read() = 0;
  virtual size_t write(const uint8_t* bytes, size_t length) = 0;
  virtual void waitOneMs() = 0;
};
// Immutable first failure. Times describe software consumption, not wire arrival.
struct RtuFirstFault {
  uint8_t code,fn;
  const char* phase;
  uint16_t addr,arg,rx,buffered,tx;
  uint32_t atMs,elapsedMs,sinceRxMs;
};

class RtuMaster {
 public:
  explicit RtuMaster(RtuIo& io) : io_(io) {}
  void begin(uint8_t slave) { slave_=slave; }
  bool readSynchronized() const { return !recovering_&&io_.ready(); }
  const RtuFirstFault* firstFault() const { return firstFault_.code?&firstFault_:nullptr; }
  bool readPending() const { return async_; }
  bool recovering() const { return recovering_; }
  uint32_t recoveryCount() const { return recoveryCount_; }
  uint32_t discardedBytes() const { return discarded_; }
  uint8_t lastError() const { return lastError_; }
  // 0 ready, 1 transaction/completion pending, 2 quarantine, 3 UART unavailable.
  uint8_t linkState() const { return !io_.ready()?3:recovering_?2:(async_||phase_!=Phase::Idle)?1:0; }

  // Recovery relies on a documented finite late-reply horizon. RTU cannot
  // identify arbitrarily late same-shaped responses. This never transmits.
  void serviceRecovery() {
    if(!recovering_||phase_!=Phase::Idle)return;
    if(!io_.ready()){quietSince_=io_.nowMs();return;}
    unsigned count=0;
    while(count<64&&io_.available()>0) {
      if(io_.read()<0)break;
      ++count;if(discarded_!=UINT32_MAX)++discarded_;
      quietSince_=io_.nowMs();
    }
    if(io_.available()>0){quietSince_=io_.nowMs();return;}
    const uint32_t now=io_.nowMs();
    if(uint32_t(now-failedAt_)>=2000&&uint32_t(now-quietSince_)>=100)recovering_=false;
  }

  // A single shared UART lease. Completion is delivered once; response storage
  // stays valid until the next transaction. No waiting in either async call.
  uint8_t beginRead(uint8_t fn,uint16_t a,uint16_t n,uint16_t timeout=2000) {
    if(async_||phase_!=Phase::Idle)return 0xE8;
    serviceRecovery();if(recovering_)return 0xE8;
    const uint8_t error=prepareRead(fn,a,n,timeout,2000);
    if(!error)async_=true;
    return error;
  }
  bool pollRead(uint8_t& result) {
    if(!async_){serviceRecovery();return false;}
    step();if(!done_)return false;
    result=result_;done_=false;async_=false;return true;
  }
  bool cancelRead() {
    if(!async_)return false;
    if(phase_!=Phase::Idle&&written_)enterRecovery(0xE8);
    phase_=Phase::Idle;async_=false;done_=false;return true;
  }
  uint8_t readCoils(uint16_t a,uint16_t n,uint16_t timeout=75) { return readBlock(1,a,n,timeout); }
  uint8_t readDiscreteInputs(uint16_t a,uint16_t n,uint16_t timeout=75) { return readBlock(2,a,n,timeout); }
  uint8_t readHoldingRegisters(uint16_t a,uint16_t n,uint16_t timeout=75) { return readBlock(3,a,n,timeout); }
  uint8_t writeSingleCoil(uint16_t address,uint8_t on,uint16_t timeout=75) {
    if(on>1)return 0xE6;
    if(async_||phase_!=Phase::Idle)return 0xE8;
    serviceRecovery();if(on&&recovering_)return 0xE8;
    const uint8_t request[8]={slave_,5,uint8_t(address>>8),uint8_t(address),uint8_t(on?255:0),0,0,0};
    const uint8_t error=start(request,6,8,0,timeout,200);return error?error:runSync();
  }
  uint8_t writeMultipleRegisters(uint16_t address,uint16_t count,uint16_t timeout=75) {
    if(count==0||count>16||uint32_t(address)+count>65536u)return 0xE6;
    if(async_||phase_!=Phase::Idle)return 0xE8;
    serviceRecovery();if(recovering_)return 0xE8;
    uint8_t request[41]={slave_,16,uint8_t(address>>8),uint8_t(address),uint8_t(count>>8),uint8_t(count),uint8_t(count*2)};
    for(uint16_t i=0;i<count;++i){request[7+i*2]=uint8_t(tx_[i]>>8);request[8+i*2]=uint8_t(tx_[i]);}
    const uint8_t error=start(request,size_t(7+count*2),8,0,timeout,200);return error?error:runSync();
  }
  uint16_t getResponseBuffer(uint8_t i) const { return i<16?rx_[i]:0; }
  void setTransmitBuffer(uint8_t i,uint16_t value) { if(i<16)tx_[i]=value; }

 private:
  enum class Phase : uint8_t { Idle, Drain, Receive, Trailing };
  RtuIo& io_;
  uint8_t slave_=1;
  uint16_t rx_[16]{},tx_[16]{};
  RtuFirstFault firstFault_{};
  Phase phase_=Phase::Idle;
  bool async_=false,done_=false,recovering_=false;
  uint8_t result_=0,lastError_=0,request_[41]{},response_[37]{},dataBytes_=0;
  size_t payload_=0,expected_=0,received_=0,written_=0;
  uint16_t timeout_=75;
  uint32_t started_=0,lastByte_=0,drainQuiet_=0,failedAt_=0,quietSince_=0,recoveryCount_=0,discarded_=0;

  void enterRecovery(uint8_t error) {
    lastError_=error;
    if(!recovering_&&recoveryCount_<65535)++recoveryCount_;
    recovering_=true;failedAt_=io_.nowMs();quietSince_=failedAt_;
  }
  void finish(uint8_t code,const char* phase,bool taint=true) {
    const uint32_t now=io_.nowMs();
    if(code>=0xE0&&!firstFault_.code) {
      const int buffered=io_.ready()?io_.available():0;
      firstFault_={code,request_[1],phase,
        uint16_t((uint16_t(request_[2])<<8)|request_[3]),uint16_t((uint16_t(request_[4])<<8)|request_[5]),
        uint16_t(received_),uint16_t(buffered<0?0:buffered>65535?65535:buffered),
        uint16_t(written_>65535?65535:written_),now,uint32_t(now-started_),received_?uint32_t(now-lastByte_):0};
    }
    if(taint&&code>=0xE0)enterRecovery(code);
    else if(code&&code!=kWriteCancelledBeforeTransmission)lastError_=code;
    if(recovering_)quietSince_=now;
    result_=code;phase_=Phase::Idle;done_=true;
  }
  static uint16_t crc(const uint8_t* bytes,size_t length) {
    uint16_t value=0xFFFF;
    for(size_t i=0;i<length;++i){value^=bytes[i];for(uint8_t b=0;b<8;++b)value=(value&1)?uint16_t((value>>1)^0xA001):uint16_t(value>>1);}
    return value;
  }
  uint8_t prepareRead(uint8_t fn,uint16_t a,uint16_t n,uint16_t timeout,uint16_t maximum) {
    if(fn<1||fn>3||n==0||n>16||uint32_t(a)+n>65536u)return 0xE6;
    const uint8_t bytes=fn==3?uint8_t(n*2):uint8_t((n+7)/8);
    const uint8_t request[8]={slave_,fn,uint8_t(a>>8),uint8_t(a),uint8_t(n>>8),uint8_t(n),0,0};
    return start(request,6,size_t(bytes+5),bytes,timeout,maximum);
  }
  uint8_t start(const uint8_t* request,size_t payload,size_t expected,uint8_t dataBytes,uint16_t timeout,uint16_t maximum) {
    started_=io_.nowMs();lastByte_=started_;drainQuiet_=started_;
    done_=false;received_=0;written_=0;payload_=payload;expected_=expected;dataBytes_=dataBytes;timeout_=timeout;
    for(unsigned i=0;i<16;++i)rx_[i]=0;
    for(size_t i=0;i<payload;++i)request_[i]=request[i];
    if(slave_==0||slave_>247||timeout<5||timeout>maximum){finish(0xE6,"request",false);done_=false;return 0xE6;}
    if(!io_.ready()){finish(0xE7,"uart_unavailable");done_=false;return 0xE7;}
    const uint16_t c=crc(request_,payload);request_[payload]=uint8_t(c);request_[payload+1]=uint8_t(c>>8);
    phase_=Phase::Drain;return 0;
  }
  uint8_t readBlock(uint8_t fn,uint16_t a,uint16_t n,uint16_t timeout) {
    if(async_||phase_!=Phase::Idle)return 0xE8;
    serviceRecovery();if(recovering_)return 0xE8;
    const uint8_t error=prepareRead(fn,a,n,timeout,200);return error?error:runSync();
  }
  uint8_t runSync() {
    while(!done_){step();if(!done_)io_.waitOneMs();}
    done_=false;return result_;
  }
  void step() {
    if(phase_==Phase::Idle)return;
    if(!io_.ready()){finish(0xE7,"uart_unavailable");return;}
    if(uint32_t(io_.nowMs()-started_)>=timeout_){finish(0xE2,phase_==Phase::Drain?"drain":phase_==Phase::Trailing?"trailing":"receive");return;}
    if(phase_==Phase::Drain) {
      unsigned consumed=0;
      while(consumed<64&&io_.available()>0){if(io_.read()<0)break;++consumed;drainQuiet_=io_.nowMs();}
      if(io_.available()>0||uint32_t(io_.nowMs()-drainQuiet_)<4)return;
      written_=io_.write(request_,payload_+2);
      if(written_==kRtuWriteCancelled){written_=0;finish(kWriteCancelledBeforeTransmission,"cancelled",false);return;}
      if(written_!=payload_+2){finish(0xE7,"write");return;}
      phase_=Phase::Receive;lastByte_=io_.nowMs();
      if(uint32_t(io_.nowMs()-started_)>=timeout_){finish(0xE2,"receive");return;}
    }
    if(phase_==Phase::Receive) {
      // Scheduling gaps are not wire timestamps. Consume buffered bytes while
      // retaining the total deadline, length, CRC and exact echo requirements.
      unsigned consumed=0;
      while(consumed<64&&received_<expected_&&io_.available()>0) {
        const int next=io_.read();if(next<0)break;
        if(received_>=sizeof(response_)){finish(0xE4,"length");return;}
        response_[received_++]=uint8_t(next);++consumed;lastByte_=io_.nowMs();
        if(received_==1&&response_[0]!=slave_){finish(0xE0,"slave");return;}
        if(received_==2) {
          if((response_[1]&0x7F)!=request_[1]){finish(0xE1,"function");return;}
          if(response_[1]&0x80)expected_=5;
        }
        if(received_==3&&!(response_[1]&0x80)&&dataBytes_&&response_[2]!=dataBytes_){finish(0xE4,"length");return;}
      }
      if(received_==expected_)phase_=Phase::Trailing;
    }
    if(phase_!=Phase::Trailing)return;
    if(io_.available()>0){finish(0xE4,"trailing");return;}
    if(uint32_t(io_.nowMs()-lastByte_)<4)return;
    const uint16_t c=crc(response_,received_-2);
    if(response_[received_-2]!=uint8_t(c)||response_[received_-1]!=uint8_t(c>>8)){finish(0xE3,"crc");return;}
    if(response_[1]&0x80) {
      const uint8_t exception=response_[2];finish(exception&&exception!=kWriteCancelledBeforeTransmission?exception:0xE1,"exception");return;
    }
    if(request_[1]==5||request_[1]==16) {
      for(unsigned i=0;i<6;++i)if(response_[i]!=request_[i]){finish(0xE5,"echo");return;}
    } else if(request_[1]==3) {
      for(uint8_t i=0;i<dataBytes_/2;++i)rx_[i]=uint16_t((uint16_t(response_[3+i*2])<<8)|response_[4+i*2]);
    } else {
      rx_[0]=response_[3];if(dataBytes_==2)rx_[0]|=uint16_t(response_[4])<<8;
    }
    finish(0,"ok",false);
  }
};
}
