#include <ArduinoJson.h>
#include "bounded_modbus.h"
#include <string>
#include <cstdio>
#if __has_include("rtu_fault_wire.h")
#include "rtu_fault_wire.h"
#else
// Executable red test while the new production serializer is absent.
namespace ws {static void fillRtuFirst(JsonDocument&,const RtuFirstFault*) {}}
#endif
int main(){
  unsigned failures=0;
  JsonDocument doc;ws::fillRtuFirst(doc,nullptr);
  std::string line;serializeJson(doc,line);
  if(line!="{\"rtuFirst\":null}"){++failures;std::puts("FAIL: explicit null identifies diagnostic support before first fault");}
  const ws::RtuFirstFault fault{228,3,"receive",65535,65535,65535,65535,65535,UINT32_MAX,UINT32_MAX,UINT32_MAX};
  ws::fillRtuFirst(doc,&fault);
  auto object=doc["rtuFirst"].as<JsonObject>();
  if(object.size()!=12||object["v"].as<int>()!=1||object["code"].as<int>()!=228||
     object["phase"].as<std::string>()!="receive"||object["fn"].as<int>()!=3||
     object["addr"].as<int>()!=65535||object["arg"].as<int>()!=65535||
     object["atMs"].as<uint32_t>()!=UINT32_MAX||object["elapsedMs"].as<uint32_t>()!=UINT32_MAX||
     object["rx"].as<int>()!=65535||object["buffered"].as<int>()!=65535||
     object["sinceRxMs"].as<uint32_t>()!=UINT32_MAX||object["tx"].as<int>()!=65535) {
    ++failures;std::puts("FAIL: exact first-fault v1 schema and numeric widths survive serialization");
  }
  std::printf("RTU wire: %u failures; fault document %u bytes\n",failures,unsigned(measureJson(doc)));
  ws::fillRtuFirst(doc,&fault);
  if(!doc["rtuFirst"]["late"].isNull()){++failures;std::puts("FAIL: recovery build does not claim the removed passive observation");}
  ws::fillRtuLink(doc,2,true,65535,226);
  line.clear();serializeJson(doc["rtuLink"],line);
  if(line!="[1,2,1,65535,226]"){++failures;std::puts("FAIL: live recovery metadata contract");}
  ws::fillRtuLink(doc,0,true,UINT32_MAX,226);
  if(doc["rtuLink"][3].as<unsigned>()!=65535||doc["rtuLink"].size()!=5){++failures;std::puts("FAIL: live metadata bounded and replaces prior state");}
  std::printf("RTU live metadata: %u failures\n",failures);
  return failures?1:0;
}
