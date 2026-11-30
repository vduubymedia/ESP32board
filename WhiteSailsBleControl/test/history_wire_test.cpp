#include "history_wire.h"
#include "rtu_fault_wire.h"
#include <cstdio>
#include <vector>
#include <cstring>

struct Store : ws::HistoryStore {
  std::vector<uint8_t> data;
  uint32_t failReadAt=UINT32_MAX;
  Store():data(64+61438*32,255){}
  uint32_t size()const override{return static_cast<uint32_t>(data.size());}
  bool read(uint32_t at,void* bytes,size_t n)override{if(at==failReadAt){failReadAt=UINT32_MAX;return false;}if(at+n>data.size())return false;memcpy(bytes,data.data()+at,n);return true;}
  bool write(uint32_t at,const void* bytes,size_t n)override{if(at+n>data.size())return false;memcpy(data.data()+at,bytes,n);return true;}
};
int main(){
  Store store;ws::CycleJournal journal(store);const uint8_t mac[]={0xac,0x27,0x6e,0x7f,0x72,0};
  if(!journal.mount(mac,1))return 1;
  ws::HistoryRow boot{ws::HistoryKind::Boot,0,UINT32_MAX,0,0,{},0,0};
  if(!journal.append(boot))return 1;
  for(uint32_t n=1;n<61438;++n) {
    const ws::HistoryRow row{ws::HistoryKind::Begin,255,UINT32_MAX,n,9007199254740991ULL,{65535,65535,65535,65535,65535},0,0};
    if(!journal.append(row))return 1;
  }
  JsonDocument page;
  if(!ws::fillHistoryPage(page,journal,"WS-7F7200","ac276e7f7200","0123456789abcdef",61430,8,false))return 1;
  const auto length=measureJson(page);
  if(length>=1536||page["history"]["rows"].size()!=8||page["history"]["next"].as<uint32_t>()!=61438)return 1;
  // A torn physical slot must consume one of the eight examined positions.
  store.data[64+61433*32]^=0x40;
  JsonDocument damaged;
  if(!ws::fillHistoryPage(damaged,journal,"WS-7F7200","ac276e7f7200","0123456789abcdef",61430,8,true))return 1;
  if(damaged["history"]["rows"].size()!=7||damaged["history"]["next"].as<uint32_t>()!=61438||!journal.fault())return 1;
  store.failReadAt=64+61431*32;JsonDocument failed;
  if(ws::fillHistoryPage(failed,journal,"WS-7F7200","ac276e7f7200","0123456789abcdef",61430,8,false))return 1;
  if(journal.ready()||!journal.fault()||!failed["history"]["next"].isNull())return 1;
  JsonDocument status;
  status["deviceName"]="Pacpress Controller WS-7F7200";status["unitId"]="WS-7F7200";
  status["bleName"]="WhiteSails WS-7F7200";status["hardwareTarget"]="XIAO-ESP32-C3-Antenna";
  status["fwVersion"]="1.4.1-plc-recovery-rc1";status["historyDevice"]="ac276e7f7200";
  status["historyEpoch"]="0123456789abcdef";status["historyReason"]="partition_unavailable";
  const char* booleans[]={"bleConnected","bleAuthenticated","bleReadOnly","bleStartStop","bleSettings","controlFault",
    "busRecoveryRequired","historyReady","historyClockReady","historyFull","historyFault","flowSwitch","pressClosed",
    "cycleOn","cycleOver","dsOk","xOk","dfOk","dfValid","dfSwap","cOk","tdOk","c1","c2","c10","c11","c12","c15"};
  for(auto key:booleans)status[key]=false;
  const char* numbers[]={"historyBoot","historyCount","historyCapacity","historyCycle","feedPsi","ds6Psi","df3Psi",
    "pumpCount","td20","td21","x3EdgeCount","startFeedPressure","finalPressurePsi","feedPressureIncrement",
    "strokeCounterTimer","finalPressureTimer","errDS","errX","errDF","errC","errTD"};
  for(auto key:numbers)status[key]=UINT32_MAX;
  status["historyVersion"]=1;status["historyUptimeMs"]=9007199254740991ULL;
  const ws::RtuFirstFault fault{255,255,"uart_unavailable",65535,65535,65535,65535,65535,UINT32_MAX,UINT32_MAX,UINT32_MAX};
  ws::fillRtuFirst(status,&fault);
  const auto statusLength=measureJson(status);
  if(statusLength>=2048){std::printf("FAIL: diagnostic status %u bytes >=2048\n",unsigned(statusLength));return 1;}
  ws::fillRtuLink(status,3,false,65535,255);
  if(measureJson(status)>=2048||status["rtuLink"].size()!=5)return 1;
  std::printf("recovery status: conservative %u bytes /2048 capacity\n",unsigned(measureJson(status)));
  std::printf("history wire: worst eight-row frame %u bytes; conservative status %u bytes; torn-slot cursor preserved\n",
    static_cast<unsigned>(length),static_cast<unsigned>(statusLength));
  return 0;
}
