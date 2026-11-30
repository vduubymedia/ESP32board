#include "history_protocol.h"
#include <cstdio>
#include <cstring>
int main(){
  unsigned checked=0;
  const char* valid[]={"{\"cmd\":\"history\",\"from\":0,\"limit\":8}"," { \"cmd\" : \"history\", \"from\":61438,\"limit\":1 }\n"};
  for(auto text:valid){auto r=ws::decodeHistory(text,strlen(text));if(!r.recognized||!r.valid)return 1;++checked;}
  const char* invalid[]={"{\"cmd\":\"history\",\"from\":-1,\"limit\":8}","{\"cmd\":\"history\",\"from\":0,\"limit\":0}",
    "{\"cmd\":\"history\",\"from\":0,\"limit\":9}","{\"cmd\":\"history\",\"from\":0,\"from\":2,\"limit\":8}",
    "{\"cmd\":\"history\",\"from\":4294967296,\"limit\":8}","{\"cmd\":\"history\",\"from\":1.5,\"limit\":8}",
    "{\"cmd\":\"history\",\"from\":01,\"limit\":8}","{\"cmd\":\"history\",\"from\":0,\"limit\":8,\"set\":{}}"};
  for(auto text:invalid){auto r=ws::decodeHistory(text,strlen(text));if(r.valid)return 1;++checked;}
  std::printf("history protocol: %u checks passed\n",checked);return 0;
}
