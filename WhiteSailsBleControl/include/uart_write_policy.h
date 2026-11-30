#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ws {
// Re-evaluate at the UART boundary, after any quiet drain/read preflight.
// OFF cleanup and read-only polling do not require a surviving phone session.
inline bool allowRtuWrite(const uint8_t* bytes,size_t length,uint32_t now,
                          uint32_t requestSession,uint32_t requestAt,
                          bool authorized,uint32_t currentSession) {
  const bool mutation=length>=6&&(bytes[1]==16||(bytes[1]==5&&bytes[4]!=0));
  return !mutation||(authorized&&requestSession!=0&&requestSession==currentSession&&
                     uint32_t(now-requestAt)<500u);
}
}
