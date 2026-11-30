#pragma once

#include <stdint.h>

namespace ws {

// Reserved local result. The transport must prove no UART byte was committed.
constexpr uint8_t kWriteCancelledBeforeTransmission = 0xD0;

}  // namespace ws
