#include "history_wire.h"
#include <cstdio>
#include <cstring>
#include <vector>

// Review fixture: every exported row passes the real binary encoder, CRC reader
// and production JSON serializer. No ESP, filesystem or hardware dependency.
struct FixtureStore : ws::HistoryStore {
  std::vector<uint8_t> bytes = std::vector<uint8_t>(64 + 200 * 32, 255);
  uint32_t size() const override { return static_cast<uint32_t>(bytes.size()); }
  bool read(uint32_t at, void* out, size_t count) override {
    if (at > size() || count > size() - at) return false;
    memcpy(out, bytes.data() + at, count); return true;
  }
  bool write(uint32_t at, const void* input, size_t count) override {
    if (at > size() || count > size() - at) return false;
    const auto* source = static_cast<const uint8_t*>(input);
    for (size_t i = 0; i < count; ++i) bytes[at + i] &= source[i];
    return true;
  }
};

ws::CycleObservation observation(uint64_t time, bool on, bool over = false) {
  return {time, true, on, over, {5, 65, 12, 300, 600}, 42, 9};
}
void drain(ws::CycleCapture& capture) {
  for (unsigned i = 0; i < 40; ++i) capture.flush(false);
}
bool pages(JsonArray out, ws::CycleJournal& journal, bool fault) {
  for (uint32_t from = 0; from < journal.next();) {
    JsonDocument response;
    if (!ws::fillHistoryPage(response, journal, "WS-7F7200", "ac276e7f7200",
                            "0123456789abcdef", from, 8, fault)) return false;
    if (measureJson(response) >= 1536) return false;
    from = response["history"]["next"].as<uint32_t>();
    out.add(response["history"]);
  }
  return true;
}
int main() {
  FixtureStore store;
  const uint8_t mac[] = {0xac, 0x27, 0x6e, 0x7f, 0x72, 0};
  ws::CycleJournal first(store);
  if (!first.mount(mac, 0x0123456789abcdefULL)) return 1;
  ws::CycleCapture capture(first); capture.startBoot(7); drain(capture);
  capture.observe(observation(1000, false));
  capture.observe(observation(2000, true));
  capture.observe(observation(3000, true));
  capture.observe(observation(4000, true, true)); drain(capture);
  capture.observe(observation(4500, true, true)); drain(capture);
  capture.observe(observation(5000, false));
  capture.observe(observation(6000, true));
  capture.observe(observation(7000, true));
  auto gap = observation(8000, true); gap.healthy = false;
  capture.observe(gap); drain(capture);

  ws::CycleJournal recovered(store);
  if (!recovered.mount(mac, 99)) return 2;
  ws::CycleCapture next(recovered); next.startBoot(8); drain(next);
  next.observe(observation(50, true));
  next.observe(observation(1050, true));
  next.observe(observation(1100, true, true)); drain(next);
  if (!next.bootCommitted() || recovered.next() != 15) return 3;

  JsonDocument fixture;
  auto status = fixture["status"].to<JsonObject>();
  status["historyVersion"] = 1; status["historyReady"] = true;
  status["historyClockReady"] = true; status["unitId"] = "WS-7F7200";
  status["historyDevice"] = "ac276e7f7200"; status["historyEpoch"] = "0123456789abcdef";
  status["historyBoot"] = 8; status["historyUptimeMs"] = 2000;
  status["historyCount"] = recovered.next();
  status["historyFull"] = false; status["historyFault"] = false;
  if (!pages(fixture["pages"].to<JsonArray>(), recovered, false)) return 4;
  // Damage one already encoded pressure row; export must consume its slot but
  // omit it, with subsequent valid rows and cycle identities preserved.
  store.bytes[64 + 2 * 32 + 18] ^= 0x40;
  if (!pages(fixture["tornPages"].to<JsonArray>(), recovered, true)) return 5;
  if (!recovered.fault()) return 6;
  std::string json;
  serializeJson(fixture, json);
  std::puts(json.c_str());
  return 0;
}
