#pragma once
#include "bounded_modbus.h"
#include <math.h>
#include <string.h>

namespace ws {
struct PlcTelemetry {
  uint16_t ds[6]{};
  uint16_t x=0,coils=0,td20=0,td21=0;
  uint32_t x3Edges=0,coilsAt=0,dsAt=0,tdAt=0,xAt=0,dfAt=0;
  float df3=0;
  bool dfValid=false,dfSwap=false;
  uint8_t dsError=0xE2,xError=0xE2,dfError=0xE2,coilError=0xE2,tdError=0xE2;

  void invalidate(uint8_t error) {
    dsError=xError=dfError=coilError=tdError=error?error:0xE8;
    dfValid=false;
  }

  void tick(RtuMaster& node,uint32_t now,bool mayStart) {
    node.serviceRecovery();
    uint8_t result=0;
    if(node.pollRead(result)) {
      if(result) invalidate(result);
      else apply(node,now);
      phase_=(phase_+1)%5;
      // Give ingress/queued controls one complete loop before another request.
      return;
    }
    if(!node.readSynchronized()) {
      invalidate(node.lastError());
      return;
    }
    if(node.readPending()||!mayStart||uint32_t(now-lastStart_)<50)return;
    lastStart_=now;
    static const uint8_t functions[]={3,2,3,1,3};
    static const uint16_t addresses[]={0,0,28676,16384,45075};
    static const uint16_t counts[]={6,3,2,15,2};
    const uint8_t error=node.beginRead(functions[phase_],addresses[phase_],counts[phase_],2000);
    if(error)invalidate(error);
  }

 private:
  uint32_t lastStart_=0;
  unsigned phase_=0;
  static bool decodeFloat(uint16_t high,uint16_t low,float& value) {
    const uint32_t raw=(uint32_t(high)<<16)|low;
    memcpy(&value,&raw,sizeof(value));
    return isfinite(value)&&value>=-10.0f&&value<=5000.0f;
  }
  void apply(RtuMaster& node,uint32_t now) {
    switch(phase_) {
      case 0:
        for(unsigned i=0;i<6;++i)ds[i]=node.getResponseBuffer(i);
        dsError=0;dsAt=now;break;
      case 1: {
        const uint16_t bits=node.getResponseBuffer(0);
        if(!xError&&!(x&4)&&(bits&4))++x3Edges;
        x=bits;xError=0;xAt=now;break;
      }
      case 2: {
        const uint16_t first=node.getResponseBuffer(dfSwap?1:0),second=node.getResponseBuffer(dfSwap?0:1);
        float value=0;
        dfValid=decodeFloat(first,second,value);
        if(!dfValid&&decodeFloat(second,first,value)){dfSwap=!dfSwap;dfValid=true;}
        if(dfValid)df3=value;
        dfError=0;dfAt=now;break;
      }
      case 3:coils=node.getResponseBuffer(0);coilError=0;coilsAt=now;break;
      case 4:td20=node.getResponseBuffer(0);td21=node.getResponseBuffer(1);tdError=0;tdAt=now;break;
    }
  }
};
}
