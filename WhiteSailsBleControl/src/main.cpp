#include <Arduino.h>
#include <ArduinoJson.h>
#include <esp_mac.h>
#include <math.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <driver/uart.h>

#include "ble_security.h"
#include "bounded_modbus.h"
#include "telemetry_poll.h"
#include "uart_write_policy.h"
#include "rtu_fault_wire.h"
#include "command_protocol.h"
#include "control_engine.h"
#include "partition_history_store.h"
#include "history_protocol.h"
#include "history_wire.h"

#ifndef HARDWARE_TARGET
#define HARDWARE_TARGET "ESP32-C3"
#endif
#ifndef FW_VERSION
#define FW_VERSION "1.4.1-plc-recovery-rc1"
#endif

namespace {

constexpr uint32_t plcFreshMs = 750;
constexpr uint32_t publishIntervalMs = 500;
HardwareSerial plcSerial(1);
String unitId, displayName, bleName;
char historyDevice[13]{};
char historyEpoch[17]{};
uint32_t historyBoot=0;
ws::PartitionHistoryStore historyStore;
ws::CycleJournal journal(historyStore);
ws::CycleCapture capture(journal);
bool partitionReady=false;
uint64_t historyTime(){return static_cast<uint64_t>(esp_timer_get_time())/1000;}

class SerialRtuIo : public ws::RtuIo {
 public:
  bool ready() const override { return bool(plcSerial)&&uart_is_driver_installed(UART_NUM_1); }
  uint32_t nowMs() const override { return millis(); }
  int available() override { return plcSerial.available(); }
  int read() override { return plcSerial.read(); }
  void waitOneMs() override { delay(1); }

  size_t write(const uint8_t* bytes, size_t length) override {
    const auto current=ws::currentBleSession();
    if(!ws::allowRtuWrite(bytes,length,millis(),session_,requestAt_,current.authorized,current.generation))
      return ws::kRtuWriteCancelled;
    if(!ready())return 0;
    // The IDF result is driver acceptance, not confirmation of wire delivery.
    const int accepted=uart_write_bytes(UART_NUM_1,bytes,length);
    return accepted>0?size_t(accepted):0;
  }

  void useRequest(uint32_t session,uint32_t at) { session_=session;requestAt_=at; }

 private:
  uint32_t session_=0,requestAt_=0;
};

SerialRtuIo rtuIo;
ws::RtuMaster node(rtuIo);

class PlcBus : public ws::ControlBus {
 public:
  void useRequest(uint32_t session,uint32_t at) override { rtuIo.useRequest(session,at); }
  uint32_t nowMs() const override { return millis(); }

  uint8_t writeCoil(uint16_t address, bool on, uint16_t timeoutMs) override {
    return node.writeSingleCoil(address, on ? 1 : 0, timeoutMs);
  }

  uint8_t readCoils(uint16_t address, uint16_t count, uint16_t& bits, uint16_t timeoutMs) override {
    const auto error = node.readCoils(address, count, timeoutMs);
    if (!error) bits = node.getResponseBuffer(0);
    return error;
  }

  uint8_t writeSettings(const uint16_t* values, uint16_t timeoutMs) override {
    for (uint8_t i = 0; i < 5; ++i) node.setTransmitBuffer(i, values[i]);
    return node.writeMultipleRegisters(0, 5, timeoutMs);
  }

  uint8_t readSettings(uint16_t* values, uint16_t timeoutMs) override {
    const auto error = node.readHoldingRegisters(0, 5, timeoutMs);
    if (!error) {
      for (uint8_t i = 0; i < 5; ++i) values[i] = node.getResponseBuffer(i);
    }
    return error;
  }
};

PlcBus bus;
ws::ControlEngine controller(bus);

ws::PlcTelemetry status;
bool coil(unsigned index) { return (status.coils & (1u << (index - 1))) != 0; }

ws::Context context() {
  const auto session = ws::currentBleSession();
  const uint32_t now = millis();
  return {now, session.generation, session.authorized,
          node.readSynchronized() && !status.coilError && now - status.coilsAt < plcFreshMs,
          coil(10)};
}

const char* name(ws::Kind kind) {
  switch (kind) {
    case ws::Kind::Start: return "start";
    case ws::Kind::Stop: return "stop";
    case ws::Kind::Settings: return "ds";
  }
  return "invalid";
}

const char* admissionStage(ws::Admission admission) {
  switch (admission) {
    case ws::Admission::Unauthorized: return "session_retired";
    case ws::Admission::Expired: return "expired";
    case ws::Admission::Busy: return "busy";
    case ws::Admission::Faulted: return "coil_fault";
    case ws::Admission::PlcUnavailable: return "stale_plc";
    case ws::Admission::CycleActive: return "cycle_active";
    case ws::Admission::InvalidSettings: return "invalid_settings";
    case ws::Admission::Accepted: return "accepted";
  }
  return "rejected";
}

bool sendJson(uint32_t session, const JsonDocument& document) {
  String line;
  serializeJson(document, line);
  return ws::sendBleLine(session, line.c_str(), line.length());
}

bool sendAck(uint32_t session, const char* command, bool ok, uint8_t error, const char* stage) {
  JsonDocument document;
  document["ack"] = command;
  document["ok"] = ok;
  document["err"] = error;
  document["stage"] = stage;
  if (!strcmp(command, "ping")) {
    document["bleReadOnly"] = false;
    document["unitId"] = unitId;
    document["bleName"] = bleName;
    document["fwVersion"] = FW_VERSION;
  }
  return sendJson(session, document);
}

bool sendStatus(const ws::Context& current) {
  JsonDocument document;
  document["deviceName"] = displayName;
  document["unitId"] = unitId;
  document["bleName"] = bleName;
  document["hardwareTarget"] = HARDWARE_TARGET;
  document["fwVersion"] = FW_VERSION;
  document["bleConnected"] = current.authorized;
  document["bleAuthenticated"] = current.authorized;
  document["bleReadOnly"] = !current.authorized;
  document["bleStartStop"] = current.authorized;
  document["bleSettings"] = current.authorized;
  document["controlFault"] = controller.faulted();
  document["busRecoveryRequired"] = !node.readSynchronized();
  ws::fillRtuFirst(document,node.firstFault());
  ws::fillRtuLink(document,node.linkState(),rtuIo.ready(),node.recoveryCount(),node.lastError());
  const bool clockReady=capture.bootCommitted();
  document["historyVersion"]=1;
  document["historyReady"]=journal.ready();
  document["historyClockReady"]=clockReady;
  document["historyDevice"]=historyDevice;
  document["historyEpoch"]=historyEpoch;
  document["historyBoot"]=historyBoot;
  document["historyUptimeMs"]=historyTime();
  document["historyCount"]=journal.next();
  document["historyCapacity"]=journal.capacity();
  document["historyFull"]=journal.full();
  document["historyFault"]=!partitionReady||capture.fault();
  document["historyReason"]=!partitionReady?"partition_unavailable":journal.fault()?journal.reason():
    journal.full()?"full":capture.fault()?"queue_loss":!clockReady?"boot_pending":"ok";
  uint32_t cycle=0;
  if(capture.active(cycle))document["historyCycle"]=cycle;
  else document["historyCycle"]=nullptr;
  document["feedPsi"] = status.ds[5];
  document["ds6Psi"] = status.ds[5];
  document["df3Psi"] = status.df3;
  document["pumpCount"] = status.td20;
  document["td20"] = status.td20;
  document["td21"] = status.td21;
  document["x3EdgeCount"] = status.x3Edges;
  document["flowSwitch"] = (status.x & 4) != 0;
  document["pressClosed"] = (status.x & 2) != 0;
  document["cycleOn"] = current.cycleOn;
  document["cycleOver"] = coil(11);
  document["startFeedPressure"] = status.ds[0];
  document["finalPressurePsi"] = status.ds[1];
  document["feedPressureIncrement"] = static_cast<int16_t>(status.ds[2]);
  document["strokeCounterTimer"] = status.ds[3];
  document["finalPressureTimer"] = status.ds[4];
  document["dsOk"] = status.dsError == 0 && current.nowMs-status.dsAt<plcFreshMs;
  document["xOk"] = status.xError == 0 && current.nowMs-status.xAt<plcFreshMs;
  document["dfOk"] = status.dfError == 0 && current.nowMs-status.dfAt<plcFreshMs;
  document["dfValid"] = status.dfValid && !status.dfError && current.nowMs-status.dfAt<plcFreshMs;
  document["dfSwap"] = status.dfSwap;
  document["cOk"] = current.plcFresh;
  document["tdOk"] = status.tdError == 0 && current.nowMs-status.tdAt<plcFreshMs;
  document["c1"] = coil(1);
  document["c2"] = coil(2);
  document["c10"] = current.cycleOn;
  document["c11"] = coil(11);
  document["c12"] = coil(12);
  document["c15"] = coil(15);
  document["errDS"] = status.dsError;
  document["errX"] = status.xError;
  document["errDF"] = status.dfError;
  document["errC"] = status.coilError;
  document["errTD"] = status.tdError;
  return sendJson(current.session, document);
}

ws::BleReplies replies;
uint32_t statusRequest = 0, lastPublish = 0, publishedSession = 0;
uint32_t historySession=0;
ws::HistoryRequest historyRequest{};

void processFrame(const ws::BleFrame& frame) {
  const auto current = context();
  if (!current.authorized || current.session != frame.generation) return;
  if (current.nowMs - frame.receivedMs >= 500u) {
    replies.push({frame.generation, "request", "expired", false, 0xF0});
    return;
  }
  const auto history=ws::decodeHistory(frame.bytes,frame.length);
  if(history.recognized) {
    // One bounded read request. No journal cursor advances until a reply is actually delivered.
    if(historySession)return;
    historySession=frame.generation;historyRequest=history;return;
  }
  const auto command = ws::decodeCommand(frame.bytes, frame.length);
  switch (command.type) {
    case ws::DecodedCommand::Ping:
      replies.push({frame.generation, "ping", "pong", true, 0});
      return;
    case ws::DecodedCommand::Status:
      statusRequest = frame.generation;
      return;
    case ws::DecodedCommand::Invalid:
      replies.push({frame.generation, "request", command.error, false, 0xF0});
      return;
    default:
      break;
  }
  const auto kind = command.type == ws::DecodedCommand::Start ? ws::Kind::Start :
                    command.type == ws::DecodedCommand::Stop ? ws::Kind::Stop : ws::Kind::Settings;
  // Leave room for an existing command and its superseding Stop to finish.
  const size_t needed = controller.active() || kind != ws::Kind::Stop ? 2 : 1;
  if (replies.terminalRoom() < needed) {
    replies.push({frame.generation, name(kind), "busy", false, 0xF0});
    return;
  }
  ws::Request request{kind, frame.generation, frame.receivedMs, {}};
  memcpy(request.settings, command.settings, sizeof(request.settings));
  const auto admission = controller.submit(request, current);
  if (admission != ws::Admission::Accepted) {
    replies.push({frame.generation, name(kind), admissionStage(admission), false, 0xF0});
  }
}

void consumeIngress() {
  // Stop has a dedicated slot and reaches the engine before ordinary ingress.
  ws::drainBleIngress(ws::receiveBleStop, ws::receiveBleFrame, processFrame);
  const uint32_t overflow = ws::takeBleOverflow();
  if (overflow) replies.push({overflow, "request", "busy", false, 0xF0});
}

void collectResults() {
  ws::Result result{};
  while (controller.pollResult(result)) {
    const auto current = context();
    if (current.authorized && current.session == result.session) {
      replies.push({result.session, name(result.kind), result.stage, result.ok, result.error}, true);
    }
  }
}

void publish(const ws::Context& current) {
  while (const auto* reply = replies.front()) {
    if (current.authorized && current.session == reply->session &&
        !sendAck(reply->session, reply->command, reply->ok, reply->error, reply->stage)) return;
    replies.pop();
  }
  if (!current.authorized) return;
  if (publishedSession != current.session || statusRequest == current.session ||
      current.nowMs - lastPublish >= publishIntervalMs) {
    if (!sendStatus(current)) return;
    publishedSession = current.session;
    lastPublish = current.nowMs;
    statusRequest = 0;
  }
}

void publishHistory() {
  if(!historySession||controller.active())return;
  const auto current=context();
  if(!current.authorized||current.session!=historySession){historySession=0;return;}
  JsonDocument document;
  if(!historyRequest.valid||!journal.ready()||historyRequest.from>journal.next()) {
    document["historyError"]=!historyRequest.valid?"invalid_request":!journal.ready()?"unavailable":"invalid_cursor";
    document["historyVersion"]=1;
  }else {
    if(!ws::fillHistoryPage(document,journal,unitId.c_str(),historyDevice,historyEpoch,
                           historyRequest.from,historyRequest.limit,capture.fault())) {
      document.clear();document["historyError"]="read_failed";document["historyVersion"]=1;
    }
  }
  if(measureJson(document)<1536&&sendJson(historySession,document))historySession=0;
}

void recordHistory() {
  if(!journal.ready())return;
  const auto current=context();
  const bool healthy=current.plcFresh&&!status.dsError&&!status.tdError&&
    current.nowMs-status.dsAt<750&&current.nowMs-status.tdAt<750;
  ws::CycleObservation observation{historyTime(),healthy,coil(10),coil(11),{},status.ds[5],status.td20};
  memcpy(observation.settings,status.ds,5*sizeof(uint16_t));
  capture.observe(observation);
  capture.flush(controller.active()||node.readPending());
}

void makeIdentity() {
  uint8_t mac[6]{};
  char suffix[11] = "WS-UNKNOWN";
  if (esp_efuse_mac_get_default(mac) == ESP_OK) {
    snprintf(suffix, sizeof(suffix), "WS-%02X%02X%02X", mac[3], mac[4], mac[5]);
    snprintf(historyDevice,sizeof(historyDevice),"%02x%02x%02x%02x%02x%02x",mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
  }
  unitId = suffix;
  displayName = String("Pacpress Controller ") + unitId;
  bleName = String("WhiteSails ") + unitId;
}

}  // namespace

void setup() {
  Serial.begin(115200);
  makeIdentity();
  Serial.printf("UNIT_ID: %s | HARDWARE: %s | FW: %s\n", unitId.c_str(), HARDWARE_TARGET, FW_VERSION);
  plcSerial.begin(38400, SERIAL_8O1, 6, 7);
  Serial.printf("PLC_UART: ready=%u uart=1 rx=6 tx=7 baud=38400 framing=8O1\n",rtuIo.ready()?1u:0u);
  node.begin(1);
  uint8_t mac[6]{};
  const uint64_t epoch=(static_cast<uint64_t>(esp_random())<<32)|esp_random();
  partitionReady=esp_efuse_mac_get_default(mac)==ESP_OK&&historyStore.discover(ESP.getFlashChipSize());
  if(partitionReady&&journal.mount(mac,epoch)) {
    snprintf(historyEpoch,sizeof(historyEpoch),"%08lx%08lx",static_cast<unsigned long>(journal.epoch()>>32),static_cast<unsigned long>(journal.epoch()));
    capture.startBoot(journal.next()+1);
    historyBoot=capture.boot();
  }
  if (unitId == "WS-UNKNOWN" || !ws::beginBleSecurity(bleName.c_str())) {
    Serial.println("BLE security initialization failed. Controller writes are disabled.");
  }
}

void loop() {
  // Finish a pending telemetry exchange before giving the shared UART to controls.
  status.tick(node,millis(),false);
  if (!controller.executing()) ws::serviceBleSecurity();
  consumeIngress();
  const auto current = context();
  ws::setBleTxPaused(controller.active()&&!node.readPending());
  controller.tick(current,!node.readPending());
  collectResults();
  if (controller.executing()) {
    ws::setBleTxPaused(true);
    delay(1);
    return;
  }
  ws::setBleTxPaused(false);
  publish(context());
  // Use the completed-read gap for journal commits and replay before leasing
  // the UART again; otherwise sustained slow replies can starve storage.
  recordHistory();
  if(!node.readPending()&&!replies.front())publishHistory();
  status.tick(node,millis(),!controller.active());
  delay(1);
}
