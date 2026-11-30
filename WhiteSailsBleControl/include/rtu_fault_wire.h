#pragma once
#include <ArduinoJson.h>
#include "bounded_modbus.h"

namespace ws {
// Called only while constructing a status message, outside the RTU exchange.
// Null explicitly distinguishes diagnostic support from older omitted fields.
inline void fillRtuFirst(JsonDocument& document,const RtuFirstFault* fault) {
  if(!fault){document["rtuFirst"]=nullptr;return;}
  auto value=document["rtuFirst"].to<JsonObject>();
  value["v"]=1;
  value["code"]=fault->code;
  value["phase"]=fault->phase;
  value["fn"]=fault->fn;
  value["addr"]=fault->addr;
  value["arg"]=fault->arg;
  value["atMs"]=fault->atMs;
  value["elapsedMs"]=fault->elapsedMs;
  value["rx"]=fault->rx;
  value["buffered"]=fault->buffered;
  value["sinceRxMs"]=fault->sinceRxMs;
  value["tx"]=fault->tx;
}
// Live link state is separate from the immutable first-fault snapshot.
inline void fillRtuLink(JsonDocument& document,uint8_t state,bool uartReady,uint32_t recoveries,uint8_t lastError) {
  auto link=document["rtuLink"].to<JsonArray>();
  link.add(1);link.add(state);link.add(uartReady?1:0);
  link.add(recoveries>65535?65535:recoveries);link.add(lastError);
}
}
