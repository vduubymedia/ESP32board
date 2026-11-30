#pragma once
#include "cycle_journal.h"
#include <ArduinoJson.h>

namespace ws {
inline const char* historyKindName(HistoryKind kind) {
  switch(kind) {
    case HistoryKind::Boot:return "boot";
    case HistoryKind::Begin:return "begin";
    case HistoryKind::Sample:return "sample";
    case HistoryKind::End:return "end";
    case HistoryKind::Gap:return "gap";
  }
  return "gap";
}

inline bool fillHistoryPage(JsonDocument& document,CycleJournal& journal,const char* unit,const char* device,
                            const char* epoch,uint32_t from,uint8_t limit,bool fault) {
  auto page=document["history"].to<JsonObject>();
  page["v"]=1;page["unit"]=unit;page["device"]=device;page["epoch"]=epoch;
  page["from"]=from;page["total"]=journal.next();
  page["full"]=journal.full();page["fault"]=fault;
  auto rows=page["rows"].to<JsonArray>();
  uint32_t slot=from;
  for(unsigned examined=0;examined<limit&&slot<journal.next();++examined,++slot) {
    HistoryRow entry{};
    if(!journal.read(slot,entry)) {
      if(!journal.ready())return false;
      continue;
    }
    auto row=rows.add<JsonObject>();
    row["n"]=slot;row["k"]=historyKindName(entry.kind);row["c"]=entry.cycle;row["b"]=entry.boot;row["t"]=entry.time;
    if(entry.kind==HistoryKind::Begin) {
      auto settings=row["s"].to<JsonArray>();for(auto value:entry.settings)settings.add(value);
      row["f"]=entry.flags;
    }else if(entry.kind!=HistoryKind::Boot) {
      row["f"]=entry.flags;
      if(entry.kind!=HistoryKind::Gap){row["p"]=entry.pressure;row["q"]=entry.pumps;}
    }
  }
  page["next"]=slot;
  return journal.ready();
}
}
