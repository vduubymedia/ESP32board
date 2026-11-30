#include "bounded_modbus.h"
#include <vector>
#include <cstdio>
#if __has_include("telemetry_poll.h")
#include "telemetry_poll.h"
#else
namespace ws {struct PlcTelemetry {uint16_t ds[6]{},x=0,coils=0,td20=0,td21=0;float df3=0;bool dfValid=false;uint8_t dsError=226,xError=226,dfError=226,coilError=226,tdError=226;void tick(RtuMaster&,uint32_t,bool){}};}
#endif
static std::vector<uint8_t> crcFrame(std::vector<uint8_t> p){uint16_t c=0xffff;for(auto b:p){c^=b;for(int i=0;i<8;++i)c=(c&1)?(c>>1)^0xa001:c>>1;}p.push_back(c&255);p.push_back(c>>8);return p;}
struct Wire:ws::RtuIo {
 uint32_t now=0,arrival=0;unsigned writes=0,sleeps=0;size_t cursor=0;bool silent=false;std::vector<uint8_t> bytes;
 uint32_t nowMs()const override{return now;}int available()override{return now>=arrival?int(bytes.size()-cursor):0;}
 int read()override{return available()?bytes[cursor++]:-1;}void waitOneMs()override{++sleeps;++now;}
 size_t write(const uint8_t* p,size_t n)override{++writes;cursor=0;arrival=now+90;bytes.clear();if(silent)return n;
  const unsigned addr=(p[2]<<8)|p[3];
  if(p[1]==3&&addr==0)bytes=crcFrame({1,3,12,0,5,0,65,0,12,1,44,2,88,0,42});
  else if(p[1]==2)bytes=crcFrame({1,2,1,6});
  else if(p[1]==3&&addr==28676)bytes=crcFrame({1,3,4,0x42,0x28,0,0});
  else if(p[1]==1)bytes=crcFrame({1,1,2,0,2});
  else if(p[1]==3&&addr==45075)bytes=crcFrame({1,3,4,0,7,0,8});
  return n;
 }
};
int main(){
 unsigned failures=0;auto check=[&](bool ok,const char* label){if(!ok){++failures;std::printf("FAIL %s\n",label);}};
 Wire w;ws::RtuMaster node(w);ws::PlcTelemetry s;
 for(;w.now<900;++w.now)s.tick(node,w.now,true);
 check(!s.dsError&&!s.xError&&!s.dfError&&!s.coilError&&!s.tdError,"all five groups accept90ms responses");
 check(s.ds[5]==42&&s.ds[1]==65&&s.x==6&&s.coils==512&&s.td20==7&&s.td21==8,"each response updates only its requested group");
 check(s.dfValid&&s.df3==42.0f,"DF3 decoded after complete CRC-valid response");
 check(w.sleeps==0,"telemetry remains nonblocking");
 for(unsigned i=0;i<300;++i,++w.now)s.tick(node,w.now,false);
 const auto count=w.writes;for(unsigned i=0;i<400;++i,++w.now)s.tick(node,w.now,false);
 check(w.writes==count,"control reservation prevents new telemetry requests");
 w.silent=true;for(unsigned i=0;i<2200;++i,++w.now)s.tick(node,w.now,true);
 check(s.dsError&&s.xError&&s.dfError&&s.coilError&&s.tdError&&!s.dfValid,"transport fault immediately invalidates all cached groups");
 w.silent=false;for(unsigned i=0;i<3200;++i,++w.now)s.tick(node,w.now,true);
 check(!s.dsError&&!s.xError&&!s.dfError&&!s.coilError&&!s.tdError,"fresh groups recover without board restart");
 check(w.sleeps==0,"recovery does not block loop either");
 std::printf("telemetry poll: %u failures\n",failures);return failures?1:0;
}
