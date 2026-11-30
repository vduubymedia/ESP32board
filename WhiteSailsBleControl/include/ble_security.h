#pragma once

#include <stddef.h>
#include <stdint.h>

#include "auth_policy.h"
#include "command_protocol.h"

namespace ws {

struct BleFrame {
  uint32_t generation;
  uint32_t receivedMs;
  uint16_t length;
  char bytes[kMaxCommandBytes];
};

constexpr size_t bleIngressDepth = 8;

template <typename ReceiveStop, typename ReceiveFrame, typename Dispatch>
void drainBleIngress(ReceiveStop receiveStop, ReceiveFrame receiveFrame, Dispatch dispatch) {
  BleFrame frame{};
  if (receiveStop(frame)) dispatch(frame);
  for (size_t i = 0; i < bleIngressDepth && receiveFrame(frame); ++i) dispatch(frame);
}

struct BleReply {
  uint32_t session;
  const char* command;
  const char* stage;
  bool ok;
  uint8_t error;
};

template <size_t Capacity>
class BleReplyRing {
 public:
  bool push(const BleReply& reply) {
    if (used_ == Capacity) return false;
    entries_[(head_ + used_) % Capacity] = reply;
    ++used_;
    return true;
  }

  const BleReply* front() const { return used_ ? &entries_[head_] : nullptr; }
  size_t remaining() const { return Capacity - used_; }
  void pop() {
    if (!used_) return;
    head_ = (head_ + 1) % Capacity;
    --used_;
  }

 private:
  BleReply entries_[Capacity]{};
  size_t head_ = 0;
  size_t used_ = 0;
};

class BleReplies {
 public:
  bool push(const BleReply& reply, bool terminal = false) {
    return terminal ? terminal_.push(reply) : ordinary_.push(reply);
  }

  const BleReply* front() const {
    const auto* terminal = terminal_.front();
    return terminal ? terminal : ordinary_.front();
  }

  size_t terminalRoom() const { return terminal_.remaining(); }

  void pop() {
    if (terminal_.front()) terminal_.pop();
    else ordinary_.pop();
  }

 private:
  BleReplyRing<4> terminal_;
  BleReplyRing<16> ordinary_;
};

bool beginBleSecurity(const char* name);
void serviceBleSecurity();
BleSession currentBleSession();
bool receiveBleFrame(BleFrame& frame);
bool receiveBleStop(BleFrame& frame);
uint32_t takeBleOverflow();
void setBleTxPaused(bool paused);
bool sendBleLine(uint32_t generation, const char* bytes, size_t length);

}  // namespace ws
