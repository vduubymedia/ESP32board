#include "cycle_journal.h"
#include <cstdio>
#include <vector>
#include <cstring>
namespace {
using namespace ws;
struct Store : HistoryStore {
  std::vector<uint8_t> bytes;
  size_t failAfter = size_t(-1);
  unsigned writes = 0;
  uint32_t failReadAt=UINT32_MAX;
  explicit Store(unsigned slots = 100) : bytes(64 + slots * 32, 255) {}
  uint32_t size() const override { return static_cast<uint32_t>(bytes.size()); }
  bool read(uint32_t at, void* out, size_t n) override {
    if(at==failReadAt){failReadAt=UINT32_MAX;return false;}
    if (at + n > bytes.size()) return false;
    memcpy(out, bytes.data() + at, n); return true;
  }
  bool write(uint32_t at, const void* in, size_t n) override {
    ++writes;
    if (at + n > bytes.size()) return false;
    const size_t take = n < failAfter ? n : failAfter;
    for (size_t i = 0; i < take; ++i) bytes[at + i] &= static_cast<const uint8_t*>(in)[i];
    if (failAfter != size_t(-1)) failAfter -= take;
    return take == n;
  }
};
const uint8_t device[] = {0xac, 0x27, 0x6e, 0x7f, 0x72, 0};
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d %s\n",__func__,__LINE__,#x); return false; } } while(false)
CycleObservation observation(uint64_t t, bool on, bool over = false) {
  return {t, true, on, over, {5,65,12,300,600}, 42, 9};
}
void drain(CycleCapture& c) { for(unsigned i=0;i<40;++i)c.flush(false); }
bool blankHeaderIsBoundToDeviceAndEpoch() {
  Store s; CycleJournal j(s); CHECK(j.mount(device,0x123456789abcdef0ULL));
  CHECK(j.ready() && j.epoch()==0x123456789abcdef0ULL && j.capacity()==100);
  CycleJournal again(s); CHECK(again.mount(device,77)); CHECK(again.epoch()==j.epoch());
  uint8_t other[6]{}; CycleJournal wrong(s); const auto before=s.bytes;
  CHECK(!wrong.mount(other,12)); CHECK(s.bytes==before);
  return true;
}
bool nonblankOrTornHeaderIsNeverInitialized() {
  Store unknown; unknown.bytes.back()=0; CycleJournal u(unknown);
  CHECK(!u.mount(device,1) && unknown.writes==0);
  Store torn; torn.failAfter=5; CycleJournal t(torn); CHECK(!t.mount(device,1));
  const auto before=torn.bytes; torn.failAfter=size_t(-1); CycleJournal retry(torn);
  CHECK(!retry.mount(device,2) && torn.bytes==before);
  return true;
}
bool tornRowConsumesItsSlotAndNeverRewrites() {
  Store s; CycleJournal j(s); CHECK(j.mount(device,1));
  HistoryRow boot{HistoryKind::Boot,0,17,0,0,{},0,0}; CHECK(j.append(boot));
  s.failAfter=10; HistoryRow begin{HistoryKind::Begin,0,17,1,1000,{1,2,3,4,5},0,0};
  CHECK(!j.append(begin)); const auto torn=s.bytes; s.failAfter=size_t(-1);
  CycleJournal retry(s); CHECK(retry.mount(device,99)); CHECK(retry.next()==2 && retry.fault());
  CHECK(retry.append(boot)); CHECK(retry.next()==3);
  CHECK(memcmp(s.bytes.data()+96,torn.data()+96,32)==0);
  HistoryRow out{}; CHECK(!retry.read(1,out) && retry.read(2,out)); return true;
}
bool offlineCycleHasOneIdentityAndLatchedCompletion() {
  Store s; CycleJournal j(s); CHECK(j.mount(device,1)); CycleCapture c(j); c.startBoot(17); drain(c);
  c.observe(observation(0,false)); c.observe(observation(1000,true));
  CHECK(j.next()==1); uint32_t id=0; CHECK(!c.active(id));
  drain(c); CHECK(c.active(id) && id==1);
  c.observe(observation(1500,true)); c.observe(observation(2000,true));
  c.observe(observation(2200,true,true)); drain(c);
  c.observe(observation(2500,true,true)); c.observe(observation(4000,true,true)); drain(c);
  unsigned begins=0,ends=0; HistoryRow row{};
  for(uint32_t n=0;n<j.next();++n)if(j.read(n,row)) {
    if(row.kind==HistoryKind::Begin)++begins;
    if(row.kind==HistoryKind::End){++ends;CHECK(row.cycle==1 && (row.flags&1));}
  }
  CHECK(begins==1 && ends==1 && !c.active(id));
  c.observe(observation(5000,false,false));c.observe(observation(6000,true,false));drain(c);
  CHECK(c.active(id) && id>1);return true;
}
bool busyGateAndLossRemainVisible() {
  Store s(100);CycleJournal j(s);CHECK(j.mount(device,1));CycleCapture c(j);c.startBoot(9);
  c.observe(observation(1000,true));const auto before=s.writes;c.flush(true);CHECK(s.writes==before);
  for(unsigned i=2;i<80;++i)c.observe(observation(i*1000,true));
  CHECK(c.fault());drain(c);c.observe(observation(80000,true));drain(c);
  HistoryRow row{};bool loss=false;
  for(uint32_t n=0;n<j.next();++n)if(j.read(n,row)&&row.kind==HistoryKind::Gap&&(row.flags&8))loss=true;
  CHECK(loss);return true;
}
bool powerRecoveryLabelsOldCycleAndStartsPartial() {
  Store s;CycleJournal j(s);CHECK(j.mount(device,1));CycleCapture c(j);c.startBoot(9);
  c.observe(observation(0,false));c.observe(observation(1000,true));drain(c);
  CycleJournal recovered(s);CHECK(recovered.mount(device,2));CycleCapture next(recovered);next.startBoot(10);drain(next);
  next.observe(observation(10,true));drain(next);
  HistoryRow row{};unsigned bootCount=0;bool interrupted=false,partial=false;
  for(uint32_t n=0;n<recovered.next();++n)if(recovered.read(n,row)) {
    if(row.kind==HistoryKind::Boot)++bootCount;
    if(row.kind==HistoryKind::End)interrupted=(row.flags&4)&&!(row.flags&1)&&row.boot==9;
    if(row.kind==HistoryKind::Begin && row.boot==10)partial=(row.flags&1);
  }
  CHECK(bootCount==2 && interrupted && partial);return true;
}
bool fullStorageNeverOverwrites() {
  Store s(3);CycleJournal j(s);CHECK(j.mount(device,1));CycleCapture c(j);c.startBoot(9);
  c.observe(observation(0,false));c.observe(observation(1000,true));drain(c);
  const auto saved=s.bytes;c.observe(observation(2000,true));drain(c);
  CHECK(j.full() && j.next()==3 && s.bytes==saved && c.fault());return true;
}
bool completedBootLatchDoesNotCreatePhantomCycle() {
  Store s;CycleJournal j(s);CHECK(j.mount(device,1));CycleCapture c(j);c.startBoot(9);drain(c);
  c.observe(observation(1000,true,true));c.observe(observation(2000,true,true));drain(c);
  uint32_t id=0;CHECK(j.next()==1&&!c.active(id));
  c.observe(observation(3000,false,true));c.observe(observation(4000,true,false));drain(c);
  CHECK(c.active(id)&&id==1);return true;
}
bool zeroByteFailureNeverPublishesReusableCursor() {
  Store s;CycleJournal j(s);CHECK(j.mount(device,1));
  HistoryRow boot{HistoryKind::Boot,0,9,0,0,{},0,0};CHECK(j.append(boot));
  s.failAfter=0;HistoryRow begin{HistoryKind::Begin,0,9,1,1000,{1,2,3,4,5},0,0};
  CHECK(!j.append(begin));CHECK(j.next()==1);
  s.failAfter=size_t(-1);CycleJournal retry(s);CHECK(retry.mount(device,5)&&retry.next()==1);
  CHECK(retry.append(begin));CHECK(retry.next()==2);return true;
}
bool completionSurvivesSampleQueuePressure() {
  Store s(300);CycleJournal j(s);CHECK(j.mount(device,1));CycleCapture c(j);c.startBoot(9);
  c.observe(observation(0,false));c.observe(observation(1000,true));
  for(unsigned i=2;i<90;++i)c.observe(observation(i*1000,true));
  c.observe(observation(90000,true,true));drain(c);
  HistoryRow row{};bool ended=false;
  for(uint32_t n=0;n<j.next();++n)if(j.read(n,row)&&row.kind==HistoryKind::End)ended=(row.flags&1)&&(row.flags&8);
  CHECK(ended);return true;
}
bool bootIdentityIsUniqueAndOnlyReadyAfterCommit() {
  Store s;CycleJournal j(s);CHECK(j.mount(device,1));CycleCapture c(j);c.startBoot(9);
  CHECK(!c.bootCommitted());drain(c);CHECK(c.bootCommitted()&&c.boot()==9);
  CycleJournal next(s);CHECK(next.mount(device,2));CycleCapture d(next);d.startBoot(9);
  CHECK(!d.bootCommitted());drain(d);CHECK(d.bootCommitted()&&d.boot()!=9);
  return true;
}
bool recoveryPreservesLastFreshSampleAcrossGap() {
  Store s;CycleJournal j(s);CHECK(j.mount(device,1));CycleCapture c(j);c.startBoot(9);
  c.observe(observation(0,false));c.observe(observation(1000,true));drain(c);
  auto lost=observation(2000,true);lost.healthy=false;lost.pressure=0;lost.pumps=0;c.observe(lost);drain(c);
  CycleJournal after(s);CHECK(after.mount(device,3));CycleCapture recovered(after);recovered.startBoot(10);drain(recovered);
  HistoryRow row{};bool found=false;
  for(uint32_t n=0;n<after.next();++n)if(after.read(n,row)&&row.kind==HistoryKind::End){found=true;CHECK(row.pressure==42&&row.pumps==9&&row.time==2000&&(row.flags&4));}
  CHECK(found);return true;
}
bool fullRebootRetainsReadAccessWithoutNewClockAnchor() {
  Store s(3);CycleJournal j(s);CHECK(j.mount(device,1));CycleCapture c(j);c.startBoot(9);
  c.observe(observation(0,false));c.observe(observation(1000,true));drain(c);CHECK(j.full());
  CycleJournal again(s);CHECK(again.mount(device,2));CycleCapture next(again);next.startBoot(10);drain(next);
  CHECK(again.ready()&&again.full()&&!next.bootCommitted());HistoryRow row{};
  CHECK(again.read(0,row)&&row.kind==HistoryKind::Boot);
  CHECK(again.read(1,row)&&row.kind==HistoryKind::Begin);return true;
}
bool recoveryReadErrorDoesNotInventLifecycleRows() {
  Store s;CycleJournal j(s);CHECK(j.mount(device,1));CycleCapture c(j);c.startBoot(9);drain(c);
  CycleJournal again(s);CHECK(again.mount(device,2));s.failReadAt=64;
  CycleCapture next(again);next.startBoot(10);drain(next);
  CHECK(!again.ready()&&again.fault()&&again.next()==1&&next.pending()==0);return true;
}
}
int main(){
  bool(*tests[])()={blankHeaderIsBoundToDeviceAndEpoch,nonblankOrTornHeaderIsNeverInitialized,
    tornRowConsumesItsSlotAndNeverRewrites,offlineCycleHasOneIdentityAndLatchedCompletion,
    busyGateAndLossRemainVisible,powerRecoveryLabelsOldCycleAndStartsPartial,fullStorageNeverOverwrites,
    completedBootLatchDoesNotCreatePhantomCycle,zeroByteFailureNeverPublishesReusableCursor,completionSurvivesSampleQueuePressure,
    bootIdentityIsUniqueAndOnlyReadyAfterCommit,recoveryPreservesLastFreshSampleAcrossGap,
    fullRebootRetainsReadAccessWithoutNewClockAnchor,recoveryReadErrorDoesNotInventLifecycleRows};
  unsigned passed=0;for(auto test:tests)if(test())++passed;
  std::printf("cycle journal: %u/14 passed\n",passed);return passed==14?0:1;
}
