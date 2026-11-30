#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

// Numeric-only diagnostic records. No strings, pointers or BLE payloads enter this API.
namespace wsdiag {
constexpr size_t capacity = 32;
constexpr size_t lineCapacity = 64;
struct Record {
  uint32_t sequence, milliseconds;
  uint8_t event;
  int32_t a;
  uint32_t b, c;
};

inline bool valid(const Record& r) {
  if (r.event < 1 || r.event > 16 || r.a < INT16_MIN || r.a > INT16_MAX ||
      r.b > UINT16_MAX || r.c > 31) return false;
  switch (r.event) {
    case 1: case 10: return r.a >= 0 && r.a <= 1 && r.b <= 1;
    case 2: case 6: case 9: return r.b == 0;
    case 3: case 11: case 12: case 13: case 14: case 15:
      return r.a >= 0 && r.a <= 1 && r.b == 0;
    case 4: return r.b <= 1;
    case 5: return r.a >= 1 && r.a <= 3 && r.b == 0;
    case 7: return r.a >= 0 && r.a <= 8 && !(r.b & 0xf0u);
    case 8: return r.a >= 0 && r.a <= 3 && r.b == 0;
    case 16: return r.a == 0 && r.b > 0 && r.c == 0;
  }
  return false;
}

inline int32_t statusCode(int32_t code) {
  return code >= INT16_MIN && code <= INT16_MAX ? code : INT16_MIN;
}

inline size_t format(const Record& r, char* out, size_t size) {
  if (!size) return 0;
  out[0] = 0;
  if (!valid(r)) return 0;
  const int length = snprintf(out, size, "WSD2 %lu %lu %u %ld %lu %lu\n",
    static_cast<unsigned long>(r.sequence), static_cast<unsigned long>(r.milliseconds),
    static_cast<unsigned>(r.event), static_cast<long>(r.a),
    static_cast<unsigned long>(r.b), static_cast<unsigned long>(r.c));
  if (length < 0 || static_cast<size_t>(length) >= size ||
      static_cast<size_t>(length) >= lineCapacity) { out[0] = 0; return 0; }
  return static_cast<size_t>(length);
}

// Caller serializes concurrent access. Full queues drop new records, never block.
class Ring {
 public:
  bool push(uint32_t ms, uint8_t event, int32_t a, uint32_t b, uint32_t c) {
    Record r{0, ms, event, a, b, c};
    if (!valid(r)) return false;
    r.sequence = ++sequence_;
    if (used_ == capacity) {
      if (dropped_ != UINT16_MAX) ++dropped_;
      return false;
    }
    records_[(head_ + used_) % capacity] = r;
    ++used_;
    return true;
  }
  bool peek(Record& r) const {
    if (!used_) return false;
    r = records_[head_];
    return true;
  }
  void pop() {
    if (used_) { head_ = (head_ + 1) % capacity; --used_; }
  }
  bool summarizeDrops(uint32_t ms) {
    if (!dropped_ || used_ == capacity) return false;
    const uint16_t count = dropped_;
    dropped_ = 0;
    return push(ms, 16, 0, count, 0);
  }
 private:
  Record records_[capacity]{};
  uint32_t sequence_ = 0;
  uint16_t dropped_ = 0;
  size_t head_ = 0, used_ = 0;
};
}  // namespace wsdiag
