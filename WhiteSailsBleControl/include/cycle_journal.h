#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace ws {
enum class HistoryKind : uint8_t { Boot = 1, Begin, Sample, End, Gap };
struct HistoryRow {
  HistoryKind kind;
  uint8_t flags;
  uint32_t boot, cycle;
  uint64_t time;
  uint16_t settings[5];
  uint16_t pressure;
  uint32_t pumps;
};
struct HistoryStore {
  virtual ~HistoryStore() {}
  virtual uint32_t size() const = 0;
  virtual bool read(uint32_t offset, void* bytes, size_t count) = 0;
  virtual bool write(uint32_t offset, const void* bytes, size_t count) = 0;
};
class CycleJournal {
 public:
  explicit CycleJournal(HistoryStore& store) : store_(store) {}
  bool mount(const uint8_t* device, uint64_t epoch) {
    if (store_.size()<96 || (store_.size()-64)%32) return fail("partition_geometry");
    capacity_=(store_.size()-64)/32;
    uint8_t header[64]{};
    if (!store_.read(0,header,sizeof(header))) return fail("header_read");
    if (blank(header,sizeof(header))) {
      uint8_t bytes[256];
      for(uint32_t at=64;at<store_.size();) {
        const size_t count=store_.size()-at<sizeof(bytes)?store_.size()-at:sizeof(bytes);
        if(!store_.read(at,bytes,count))return fail("partition_read");
        if(!blank(bytes,count))return fail("unknown_data");
        at+=static_cast<uint32_t>(count);
      }
      if(!epoch)return fail("invalid_epoch");
      memset(header,0,sizeof(header));memcpy(header,"WSCYCLE1",8);
      put(header+8,1,4);put(header+12,32,4);put(header+16,epoch,8);
      memcpy(header+24,device,6);put(header+32,store_.size(),4);
      put(header+60,crc(header,60),4);
      if(!store_.write(0,header,32)||!store_.write(32,header+32,28)||!store_.write(60,header+60,4))return fail("header_write");
      uint8_t verify[64];
      if(!store_.read(0,verify,64)||memcmp(header,verify,64))return fail("header_verify");
    }
    if(memcmp(header,"WSCYCLE1",8)||get(header+8,4)!=1||get(header+12,4)!=32||
       get(header+32,4)!=store_.size()||get(header+60,4)!=crc(header,60)||
       memcmp(header+24,device,6)||!get(header+16,8))return fail("unknown_header");
    epoch_=get(header+16,8);
    uint8_t bytes[32];
    for(uint32_t n=0;n<capacity_;++n) {
      if(!store_.read(64+n*32,bytes,32))return fail("row_read");
      if(!blank(bytes,32)) {
        next_=n+1;
        HistoryRow row{};
        if(!decode(n,bytes,row)){fault_=true;reason_="damaged_row";}
      }
    }
    ready_=true;return true;
  }
  bool append(const HistoryRow& row) {
    if(!ready_||writeFailed_||full())return false;
    uint8_t bytes[32]{};
    bytes[0]=static_cast<uint8_t>(row.kind);bytes[1]=row.flags;
    put(bytes+2,row.boot,4);put(bytes+6,row.cycle,4);put(bytes+10,row.time,8);
    if(row.kind==HistoryKind::Begin)for(unsigned i=0;i<5;++i)put(bytes+18+i*2,row.settings[i],2);
    else {put(bytes+18,row.pressure,2);put(bytes+20,row.pumps,4);}
    put(bytes+28,crc(bytes,28),4);
    HistoryRow checked{};
    if(!decode(next_,bytes,checked))return fail("invalid_row");
    const uint32_t slot=next_;
    uint8_t existing[32];
    if(!store_.read(64+slot*32,existing,32)||!blank(existing,32)) {
      ready_=false;writeFailed_=true;return fail("occupied_slot");
    }
    if(!store_.write(64+slot*32,bytes,28)||!store_.write(64+slot*32+28,bytes+28,4)) {
      if(!store_.read(64+slot*32,existing,32))ready_=false;
      else if(!blank(existing,32))++next_;
      writeFailed_=true;return fail("row_write");
    }
    uint8_t verified[32];
    if(!store_.read(64+slot*32,verified,32)) {
      ready_=false;writeFailed_=true;return fail("row_verify");
    }
    if(!blank(verified,32))++next_;
    if(memcmp(bytes,verified,32)) {
      writeFailed_=true;return fail("row_verify");
    }
    return true;
  }
  bool read(uint32_t slot, HistoryRow& row) {
    uint8_t bytes[32];
    if(!ready_||slot>=next_)return false;
    if(!store_.read(64+slot*32,bytes,32)){ready_=false;return fail("row_read");}
    if(!decode(slot,bytes,row))return fail("damaged_row");
    return true;
  }
  bool ready() const { return ready_; }
  bool fault() const { return fault_; }
  bool full() const { return next_>=capacity_; }
  uint32_t next() const { return next_; }
  uint32_t capacity() const { return capacity_; }
  uint64_t epoch() const { return epoch_; }
  const char* reason() const { return reason_; }
 private:
  static bool blank(const uint8_t* bytes,size_t n) {
    for(size_t i=0;i<n;++i)if(bytes[i]!=255)return false;
    return true;
  }
  static uint64_t get(const uint8_t* bytes,unsigned count) {
    uint64_t value=0;for(unsigned i=0;i<count;++i)value|=uint64_t(bytes[i])<<(i*8);return value;
  }
  static void put(uint8_t* bytes,uint64_t value,unsigned count) {
    for(unsigned i=0;i<count;++i)bytes[i]=static_cast<uint8_t>(value>>(i*8));
  }
  static uint32_t crc(const uint8_t* bytes,size_t count) {
    uint32_t value=0xffffffffu;
    for(size_t i=0;i<count;++i){value^=bytes[i];for(unsigned b=0;b<8;++b)value=(value>>1)^((value&1)?0xedb88320u:0);}
    return ~value;
  }
  static bool decode(uint32_t slot,const uint8_t* bytes,HistoryRow& row) {
    if(bytes[0]<1||bytes[0]>5||get(bytes+28,4)!=crc(bytes,28)||get(bytes+10,8)>9007199254740991ULL)return false;
    row={};row.kind=static_cast<HistoryKind>(bytes[0]);row.flags=bytes[1];
    row.boot=static_cast<uint32_t>(get(bytes+2,4));row.cycle=static_cast<uint32_t>(get(bytes+6,4));row.time=get(bytes+10,8);
    if(row.kind==HistoryKind::Begin) {
      if(!slot||row.cycle!=slot)return false;
      for(unsigned i=0;i<5;++i)row.settings[i]=static_cast<uint16_t>(get(bytes+18+i*2,2));
    }else {row.pressure=static_cast<uint16_t>(get(bytes+18,2));row.pumps=static_cast<uint32_t>(get(bytes+20,4));}
    if((row.kind==HistoryKind::Sample||row.kind==HistoryKind::End)&&(!row.cycle||row.cycle>=slot))return false;
    return true;
  }
  bool fail(const char* reason){fault_=true;reason_=reason;return false;}
  HistoryStore& store_;
  uint32_t next_=0,capacity_=0;
  uint64_t epoch_=0;
  bool ready_=false,fault_=false,writeFailed_=false;
  const char* reason_="ok";
};
struct CycleObservation {
  uint64_t time;
  bool healthy, cycleOn, cycleOver;
  uint16_t settings[5];
  uint16_t pressure;
  uint32_t pumps;
};
class CycleCapture {
 public:
  explicit CycleCapture(CycleJournal& journal):journal_(journal) {}
  uint32_t boot() const {return boot_;}
  bool bootCommitted() const {
    HistoryRow row{};
    return journal_.read(bootSlot_,row)&&row.kind==HistoryKind::Boot&&row.boot==boot_;
  }
  void startBoot(uint32_t boot) {
    boot_=boot;
    if(!journal_.ready())return;
    HistoryRow row{},last{};uint32_t previous=0,maxBoot=0;bool collision=!boot;
    for(uint32_t i=0;i<journal_.next();++i) {
      if(!journal_.read(i,row)) {
        if(!journal_.ready()){writeFailed_=true;return;}
        continue;
      }
      if(row.kind==HistoryKind::Boot){if(row.boot==boot)collision=true;if(row.boot>maxBoot)maxBoot=row.boot;}
      if(row.kind==HistoryKind::Begin){previous=i;last=row;}
      if(previous&&row.cycle==previous) {
        if(row.kind==HistoryKind::Sample||row.kind==HistoryKind::End)last=row;
        else {last.time=row.time;last.flags|=row.flags;}
      }
      if(row.kind==HistoryKind::End&&row.cycle==previous)previous=0;
    }
    if(collision){if(maxBoot==UINT32_MAX){writeFailed_=true;return;}boot_=maxBoot+1;}
    if(previous){last.kind=HistoryKind::End;last.cycle=previous;last.flags=static_cast<uint8_t>((last.flags&14)|4);enqueue(last);}
    bootSlot_=journal_.next()+count_;
    enqueue({HistoryKind::Boot,0,boot_,0,0,{},0,0});
  }
  void observe(const CycleObservation& value) {
    latest_=value;
    if(!journal_.ready()||writeFailed_)return;
    if(!value.healthy) {
      if(recording_&&!inGap_) {flags_|=2;queueRow(HistoryKind::Gap,value,2);}
      inGap_=true;return;
    }
    if(lossPending_)flushLoss();
    if(recording_) {
      const bool completed=value.cycleOver&&!lastOver_;
      if(completed||!value.cycleOn) {
        queueRow(HistoryKind::End,value,flags_|(completed?1:0));
        recording_=false;latched_=true;
      } else if(value.time-lastSample_>=1000) {
        queueRow(HistoryKind::Sample,value,flags_);lastSample_=value.time;
      }
    } else {
      if(!value.cycleOn)latched_=false;
      if(value.cycleOn&&value.cycleOver)latched_=true;
      if(value.cycleOn&&!latched_&&!terminalPending_) {
        const uint32_t slot=journal_.next()+count_;
        HistoryRow begin{HistoryKind::Begin,static_cast<uint8_t>((!observed_||inGap_)?1:0),boot_,slot,value.time,{},0,0};
        memcpy(begin.settings,value.settings,sizeof(begin.settings));
        if(slot&&enqueue(begin)) {
          cycle_=slot;recording_=true;flags_=inGap_?2:0;lastSample_=value.time;
          queueRow(HistoryKind::Sample,value,flags_);
        }else latched_=true;
      }
    }
    observed_=true;lastOver_=value.cycleOver;inGap_=false;
  }
  void flush(bool controlBusy) {
    if(controlBusy||!count_||writeFailed_)return;
    if(!journal_.append(queue_[head_])) {writeFailed_=true;loss_=true;return;}
    head_=(head_+1)%queueSize;--count_;
    if(terminalPending_&&enqueue(terminal_))terminalPending_=false;
    if(lossPending_)flushLoss();
  }
  bool active(uint32_t& cycle) const {
    if(!recording_||cycle_>=journal_.next())return false;
    cycle=cycle_;return true;
  }
  bool fault() const { return loss_||writeFailed_||journal_.fault()||journal_.full(); }
  size_t pending() const { return count_; }
 private:
  bool enqueue(const HistoryRow& row) {
    const bool sampleRoom=row.kind!=HistoryKind::Sample||count_<queueSize-2;
    if(!sampleRoom||count_==queueSize||journal_.next()+count_>=journal_.capacity()) {
      loss_=true;lossPending_=true;flags_|=8;return false;
    }
    queue_[(head_+count_)%queueSize]=row;++count_;return true;
  }
  void queueRow(HistoryKind kind,const CycleObservation& value,uint8_t flags) {
    const HistoryRow row{kind,flags,boot_,cycle_,value.time,{},value.pressure,value.pumps};
    if(!enqueue(row)&&kind==HistoryKind::End){terminal_=row;terminal_.flags|=8;terminalPending_=true;}
  }
  void flushLoss() {
    if(count_<queueSize&&journal_.next()+count_<journal_.capacity()) {
      const HistoryRow row{HistoryKind::Gap,8,boot_,recording_?cycle_:0,latest_.time,{},0,0};
      lossPending_=false;enqueue(row);
    }
  }
  enum : unsigned {queueSize=32};
  CycleJournal& journal_;
  HistoryRow queue_[queueSize]{};
  HistoryRow terminal_{};
  CycleObservation latest_{};
  unsigned head_=0,count_=0;
  uint32_t boot_=0,cycle_=0,bootSlot_=UINT32_MAX;
  uint64_t lastSample_=0;
  uint8_t flags_=0;
  bool recording_=false,observed_=false,lastOver_=false,latched_=false,inGap_=false;
  bool loss_=false,lossPending_=false,writeFailed_=false;
  bool terminalPending_=false;
};
}
