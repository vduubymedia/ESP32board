#include "diagnostic_records.h"
#include <cassert>
#include <cstring>
#include <cstdio>
#include <climits>

using namespace wsdiag;

int main() {
  Ring ring;
  Record record{};
  assert(!ring.peek(record));
  for (unsigned i = 0; i < capacity; ++i) assert(ring.push(i, 2, 0, 0, 3));
  assert(!ring.push(33, 2, 0, 0, 3));
  assert(!ring.push(34, 2, 0, 0, 3));
  assert(!ring.summarizeDrops(35));
  assert(ring.peek(record) && record.sequence == 1);
  ring.pop();
  assert(ring.summarizeDrops(36));
  for (unsigned i = 2; i <= capacity; ++i) {
    assert(ring.peek(record) && record.sequence == i);
    ring.pop();
  }
  assert(ring.peek(record) && record.event == 16 && record.b == 2 && record.c == 0);
  assert(record.sequence == 35);
  ring.pop();
  assert(!ring.peek(record));

  // Invalid event/field inputs cannot enter a serialized numeric record.
  assert(!ring.push(1, 0, 0, 0, 0));
  assert(!ring.push(1, 17, 0, 0, 0));
  assert(!ring.push(1, 5, 654321, 0, 0));
  assert(!ring.push(1, 2, INT_MAX, 0, 0));
  assert(!ring.push(1, 3, 0, 1, 0));
  assert(!ring.push(1, 7, 0, 0x10, 0));
  assert(!ring.push(1, 7, 9, 0, 0));
  assert(!ring.push(1, 8, 4, 0, 0));
  assert(!ring.push(1, 10, 1, 2, 0));
  assert(!ring.push(1, 16, 0, 0, 0));
  assert(!ring.push(1, 1, 0, 0, 32));
  assert(!ring.peek(record));

  char line[lineCapacity];
  record = {UINT32_MAX, UINT32_MAX, 9, INT16_MIN, 0, 15};
  const size_t length = format(record, line, sizeof(line));
  assert(length && length < lineCapacity && line[length - 1] == '\n');
  assert(!strcmp(line, "WSD2 4294967295 4294967295 9 -32768 0 15\n"));
  for (size_t i = 5; i < length; ++i)
    assert((line[i] >= '0' && line[i] <= '9') || line[i] == ' ' || line[i] == '-' || line[i] == '\n');
  char small[8] = {};
  assert(format(record, small, sizeof(small)) == 0 && small[0] == 0);
  record.event = 5; record.a = 654321;
  assert(format(record, line, sizeof(line)) == 0 && line[0] == 0);

  Ring saturated;
  for (unsigned i = 0; i < capacity; ++i) assert(saturated.push(1, 2, 0, 0, 0));
  for (unsigned i = 0; i < 70000; ++i) assert(!saturated.push(1, 2, 0, 0, 0));
  saturated.pop();
  assert(saturated.summarizeDrops(2));
  for (unsigned i = 1; i < capacity; ++i) saturated.pop();
  assert(saturated.peek(record) && record.b == UINT16_MAX);
  puts("diagnostic numeric schema, bounded queue, overflow and serialization tests passed");
}
