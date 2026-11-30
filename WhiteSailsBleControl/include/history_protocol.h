#pragma once
#include "command_protocol.h"
namespace ws {
struct HistoryRequest { bool recognized,valid;uint32_t from;uint8_t limit; };
inline bool readCursor(command_protocol_detail::FrameReader& frame,uint32_t& value) {
  return frame.readUnsigned(UINT32_MAX,value);
}
inline HistoryRequest decodeHistory(const char* bytes,size_t length) {
  if(!bytes||!length||length>kMaxCommandBytes)return {false,false,0,0};
  command_protocol_detail::FrameReader frame(bytes,length);
  if(!frame.consume('{')||!frame.consume("\"cmd\"")||!frame.consume(':')||!frame.consume("\"history\""))return {false,false,0,0};
  uint32_t from=0;uint16_t limit=0;
  if(!frame.consume(',')||!frame.consume("\"from\"")||!frame.consume(':')||!readCursor(frame,from)||
     !frame.consume(',')||!frame.consume("\"limit\"")||!frame.consume(':')||!frame.readSetting(8,limit)||!limit||
     !frame.consume('}')||!frame.atEnd())return {true,false,0,0};
  return {true,true,from,static_cast<uint8_t>(limit)};
}
}
