#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <initializer_list>
#if __has_include("uart_write_policy.h")
#include "uart_write_policy.h"
#else
namespace ws {static bool allowRtuWrite(const uint8_t* bytes,size_t length,uint32_t,uint32_t session,uint32_t,bool authorized,uint32_t current){const bool mutation=length>=6&&(bytes[1]==16||(bytes[1]==5&&bytes[4]!=0));return !mutation||(authorized&&session==current);}}
#endif
int main(){
 unsigned failed=0;auto check=[&](bool pass,const char* text){if(!pass){++failed;std::printf("FAIL %s\n",text);}};
 const uint8_t on[]={1,5,0x40,0,0xff,0},off[]={1,5,0x40,0,0,0},settings[]={1,16,0,0,0,5},read[]={1,3,0,0,0,6};
 for(const auto* frame:{on,settings}){
  check(ws::allowRtuWrite(frame,6,1499,7,1000,true,7),"lease still valid at499ms");
  check(!ws::allowRtuWrite(frame,6,1500,7,1000,true,7),"reject at500ms UART boundary");
  check(!ws::allowRtuWrite(frame,6,1000,0,1000,true,0),"zero generation never authorizes mutation");
  check(!ws::allowRtuWrite(frame,6,1100,7,1000,false,7),"revocation cancels mutation");
  check(!ws::allowRtuWrite(frame,6,1100,7,1000,true,8),"replacement session cancels mutation");
  check(ws::allowRtuWrite(frame,6,20,7,UINT32_MAX-100,true,7),"lease arithmetic handles clock wrap");
 }
 check(ws::allowRtuWrite(off,6,5000,7,1000,false,8),"safety OFF cleanup remains available");
 check(ws::allowRtuWrite(read,6,5000,0,0,false,0),"telemetry independent of phone authorization");
 std::printf("UART policy: %u failures\n",failed);return failed?1:0;
}
