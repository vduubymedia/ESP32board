#include "ble_security.h"
#include "diagnostic_records.h"
#include "owner_commit.h"

#include <Arduino.h>
#include <algorithm>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <esp_system.h>
#include <freertos/queue.h>
#include <nimble/porting/nimble/include/nimble/nimble_port.h>
#include <nvs_flash.h>

#if WS_BENCH_CONTINUOUS_SETUP
#include "advertising_recovery.h"
#include <freertos/semphr.h>
// Pinned NimBLE2.5.0 private API: locks and reads the REAL host connection list.
#include <nimble/nimble/host/src/ble_hs_atomic_priv.h>
#endif

namespace ws {
namespace {

constexpr char serviceId[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char rxId[] = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char txId[] = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
constexpr size_t txCapacity = 2048;
constexpr size_t txDepth = 4;

struct TxFrame {
  uint32_t generation;
  uint16_t length;
  char bytes[txCapacity];
};

AuthPolicy policy;
portMUX_TYPE authLock = portMUX_INITIALIZER_UNLOCKED;
bool subscribed = false;
bool storageReady = false;
bool txPaused = false;
bool unexpectedIo = false;
uint32_t overflowSession = 0;
uint32_t connectedAt = 0;
StaticQueue_t rxQueueStorage, stopQueueStorage, txQueueStorage;
uint8_t rxBuffer[bleIngressDepth * sizeof(BleFrame)], txBuffer[txDepth * sizeof(TxFrame)];
uint8_t stopBuffer[sizeof(BleFrame)];
QueueHandle_t rxQueue = nullptr, stopQueue = nullptr, txQueue = nullptr;
NimBLEServer* server = nullptr;
NimBLECharacteristic* tx = nullptr;
ble_npl_event txKick;
ble_npl_callout txPump;
TxFrame outgoing{};
uint16_t txOffset = 0;
uint8_t txAttempts = 0;
bool resetFraming = false;

#if WS_BENCH_CONTINUOUS_SETUP
StaticSemaphore_t benchRadioGateStorage;
SemaphoreHandle_t benchRadioGate = nullptr;
ble_npl_callout benchRecoveryTimer;
AdvertisingRecovery benchRecovery;
// Accessed only by public CONNECT/DISCONNECT callbacks and the same host event queue.
RetiredHandshake benchRetirement;

class BenchRadioHold {
 public:
  explicit BenchRadioHold(TickType_t wait) : held_(xSemaphoreTake(benchRadioGate, wait) == pdTRUE) {}
  ~BenchRadioHold() { if (held_) xSemaphoreGive(benchRadioGate); }
  bool held() const { return held_; }
  BenchRadioHold(const BenchRadioHold&) = delete;
  BenchRadioHold& operator=(const BenchRadioHold&) = delete;
 private:
  bool held_;
};
#endif

// Diagnostic copy only: bounded numeric records; callbacks never print.
wsdiag::Ring diagnosticQueue;
portMUX_TYPE diagnosticLock = portMUX_INITIALIZER_UNLOCKED;

uint16_t diagnosticState() {
  portENTER_CRITICAL(&authLock);
  const auto session = policy.session();
  const uint16_t state = (policy.pairingOpen(millis()) ? 1u : 0u) |
      (session.handle != AuthPolicy::noHandle ? 2u : 0u) |
      (session.authorized && storageReady ? 4u : 0u) | (subscribed ? 8u : 0u) |
      (policy.enrollmentPending() ? 16u : 0u);
  portEXIT_CRITICAL(&authLock);
  return state;
}

void diagnosticRecord(uint8_t event, int32_t a, uint16_t b = 0) {
  const uint32_t now = millis();
  const uint16_t state = diagnosticState();
  portENTER_CRITICAL(&diagnosticLock);
  diagnosticQueue.push(now, event, wsdiag::statusCode(a), b, state);
  portEXIT_CRITICAL(&diagnosticLock);
}

#if WS_BENCH_CONTINUOUS_SETUP
void openBenchSetupIfEligible() {
  portENTER_CRITICAL(&authLock);
  // openPairing also rejects an owner, pending reservation, failure, or active session.
  const bool opened = storageReady && policy.openPairing(millis());
  portEXIT_CRITICAL(&authLock);
  if (opened) {
    diagnosticRecord(11, true);
    Serial.println("BENCH first-owner setup is continuously available.");
  }
}

void retireExpiredBenchHandshake() {
  portENTER_CRITICAL(&authLock);
  const auto session = policy.session();
  const bool expired = benchHandshakeExpired(millis(), connectedAt, storageReady,
      session.handle != AuthPolicy::noHandle, session.authorized, policy.enrollmentPending());
  if (expired) {
    // Retire before releasing the policy lock: a late auth result cannot enroll it.
    policy.disconnect(session.handle);
    subscribed = false;
    overflowSession = 0;
  }
  portEXIT_CRITICAL(&authLock);
  // Same host event queue as CONNECT/auth callbacks, so no handle reuse can
  // interleave the retirement decision and this disconnect request.
  if (expired) benchRetirement.retire(session.handle);
  // A transient HCI rejection must not leave the retired peer occupying the slot.
  // Actual DISCONNECT clears this record before the host can reuse the handle.
  benchRetirement.poll(millis(), [](uint16_t handle) { return server->disconnect(handle); });
}

void recoverIdleAdvertising(ble_npl_event*) {
  {
    // Never block the host queue on main-loop persistence or explicit revocation.
    BenchRadioHold radioHold(0);
    if (radioHold.held()) {
      retireExpiredBenchHandshake();
      portENTER_CRITICAL(&authLock);
      const bool ready = storageReady;
      const bool session = policy.session().handle != AuthPolicy::noHandle;
      const bool pending = policy.enrollmentPending();
      portEXIT_CRITICAL(&authLock);
      // This callback shares the HCI event queue: a peripheral conn-complete cannot
      // interleave its advertising-state reset and connection-list insertion here.
      const AdvertisingState state{ready, ble_hs_synced() != 0, ble_gap_adv_active() != 0,
          ble_hs_atomic_first_conn_handle() != BLE_HS_CONN_HANDLE_NONE,
          ble_gap_conn_active() != 0, session, pending, false};
      benchRecovery.poll(millis(), state, [] {
        // Start-only: do not stop/cancel/reset an existing or early connection.
        diagnosticRecord(15, NimBLEDevice::startAdvertising());
      });
    }
  }
  // Rearm only after completion; there is at most one recovery callback queued.
  ble_npl_callout_reset(&benchRecoveryTimer, ble_npl_time_ms_to_ticks32(1000));
}
#endif

int diagnosticGap(ble_gap_event* event, void*) {
  if (event->type == BLE_GAP_EVENT_CONNECT) diagnosticRecord(2, event->connect.status);
  else if (event->type == BLE_GAP_EVENT_ENC_CHANGE) diagnosticRecord(6, event->enc_change.status);
  return 0;
}

void serviceDiagnostics() {
  static uint32_t lastDrain = 0;
  static int lastRadioState = -1;
  const uint32_t now = millis();
  if (now - lastDrain < 50u) return;
  lastDrain = now;
  const bool advertising = NimBLEDevice::getAdvertising()->isAdvertising();
  const bool synced = ble_hs_synced();
  const int radioState = (advertising ? 1 : 0) | (synced ? 2 : 0);
  if (radioState != lastRadioState) {
    lastRadioState = radioState;
    diagnosticRecord(10, advertising, synced);
  }
  for (unsigned count = 0; count < 2; ++count) {
    wsdiag::Record record{};
    portENTER_CRITICAL(&diagnosticLock);
    const bool available = diagnosticQueue.peek(record);
    portEXIT_CRITICAL(&diagnosticLock);
    if (!available) return;
    char line[wsdiag::lineCapacity];
    const size_t length = wsdiag::format(record, line, sizeof(line));
    if (!length || Serial.availableForWrite() < static_cast<int>(length)) return;
    Serial.write(reinterpret_cast<const uint8_t*>(line), length);
    portENTER_CRITICAL(&diagnosticLock);
    diagnosticQueue.pop();
    diagnosticQueue.summarizeDrops(now);
    portEXIT_CRITICAL(&diagnosticLock);
  }
}

PeerId peerId(const NimBLEConnInfo& link) {
  const auto address = link.getIdAddress();
  PeerId identity{};
  memcpy(identity.address, address.getBase()->val, sizeof(identity.address));
  identity.type = address.getType();
  return identity;
}

LinkSecurity security(const NimBLEConnInfo& info) {
  return {info.isEncrypted(), info.isAuthenticated(),
          info.isBonded() && NimBLEDevice::isBonded(info.getIdAddress()), info.getSecKeySize()};
}

bool writeOwner(const PeerId& owner) {
  Preferences preferences;
  if (!preferences.begin("wsble", false)) return false;
  PeerId verified{};
  const bool saved = preferences.putBytes("owner", &owner, sizeof(owner)) == sizeof(owner) &&
      preferences.getBytes("owner", &verified, sizeof(verified)) == sizeof(verified) && verified == owner;
  preferences.end();
  return saved;
}

bool writeEnrollmentGuard(bool guarded) {
  Preferences preferences;
  if (!preferences.begin("wsble", false)) return false;
  const bool saved = preferences.putBool("enrolling", guarded) == 1 &&
                     preferences.getBool("enrolling", !guarded) == guarded;
  preferences.end();
  return saved;
}

bool enrollmentRecoveryRequired() {
  nvs_handle_t handle;
  if (nvs_open("wsble", NVS_READONLY, &handle) != ESP_OK) return true;
  uint8_t value = 0;
  const esp_err_t result = nvs_get_u8(handle, "enrolling", &value);
  nvs_close(handle);
  return result != ESP_ERR_NVS_NOT_FOUND && (result != ESP_OK || value != 0);
}

struct EnrollmentStore {
  bool setGuard(bool value) { return writeEnrollmentGuard(value); }
  bool write(const PeerId& identity) { return writeOwner(identity); }
};

class DeviceCallbacks : public NimBLEDeviceCallbacks {
  int onStoreStatus(ble_store_status_event*, void*) override { return BLE_HS_ESTORE_CAP; }
};

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* instance, NimBLEConnInfo& info) override {
    const uint16_t handle = info.getConnHandle();
#if WS_BENCH_CONTINUOUS_SETUP
    benchRetirement.newPublicConnection(handle);
#endif
    portENTER_CRITICAL(&authLock);
    const bool accepted = storageReady && policy.connect(handle, millis());
    if (accepted) {
      connectedAt = millis();
      subscribed = false;
      unexpectedIo = false;
    }
    portEXIT_CRITICAL(&authLock);
    diagnosticRecord(3, accepted);
    if (!accepted) instance->disconnect(handle);
    else {
      int securityResult = 0;
      const bool started = NimBLEDevice::startSecurity(handle, &securityResult);
      diagnosticRecord(4, securityResult, started);
      if (!started) instance->disconnect(handle);
    }
  }

  void onDisconnect(NimBLEServer*, NimBLEConnInfo& info, int reason) override {
#if WS_BENCH_CONTINUOUS_SETUP
    benchRetirement.disconnected(info.getConnHandle());
#endif
    const auto identity = peerId(info);
    portENTER_CRITICAL(&authLock);
    const bool keepBond = policy.preservesBond(identity);
    if (policy.session().handle == info.getConnHandle()) {
      policy.disconnect(info.getConnHandle());
      subscribed = false;
      overflowSession = 0;
    }
    portEXIT_CRITICAL(&authLock);
    diagnosticRecord(9, reason);
    if (!keepBond && identity.valid() && NimBLEDevice::isBonded(info.getIdAddress())) {
      const bool removed = NimBLEDevice::deleteBond(info.getIdAddress());
      diagnosticRecord(14, removed);
    }
  }

  void rejectUnexpectedIo(uint8_t action, uint16_t expectedHandle = AuthPolicy::noHandle,
                          bool checkHandle = false) {
    portENTER_CRITICAL(&authLock);
    const auto session = policy.session();
    if (session.handle == AuthPolicy::noHandle ||
        (checkHandle && session.handle != expectedHandle)) {
      portEXIT_CRITICAL(&authLock);
      return;
    }
    unexpectedIo = true;
    policy.disconnect(session.handle);
    subscribed = false;
    overflowSession = 0;
    portEXIT_CRITICAL(&authLock);
    diagnosticRecord(5, action);
    if (session.handle != AuthPolicy::noHandle) server->disconnect(session.handle);
  }

  uint32_t onPassKeyDisplay() override {
    rejectUnexpectedIo(1);
    return UINT32_MAX; // Invalid sentinel only; no usable passkey is generated.
  }

  void onPassKeyEntry(NimBLEConnInfo& info) override {
    rejectUnexpectedIo(2, info.getConnHandle(), true);
  }

  void onConfirmPassKey(NimBLEConnInfo& info, uint32_t) override {
    NimBLEDevice::injectConfirmPasskey(info, false);
    rejectUnexpectedIo(3, info.getConnHandle(), true);
  }

  void onAuthenticationComplete(NimBLEConnInfo& info) override {
    const auto identity = peerId(info);
    const auto link = security(info);
    portENTER_CRITICAL(&authLock);
    const bool handleMatches = info.getConnHandle() != AuthPolicy::noHandle &&
                              policy.session().handle == info.getConnHandle();
    const uint32_t now = millis();
    const bool rejectedIo = unexpectedIo;
    const bool accepted = !rejectedIo && policy.acceptLink(info.getConnHandle(), identity, link, now);
    PeerId reserved{};
    const bool enrolled = accepted && !policy.session().authorized &&
                          !policy.enrollmentPending() && policy.beginEnrollment(now, reserved);
    portEXIT_CRITICAL(&authLock);
    const int rejection = accepted ? 0 : rejectedIo ? 8 : !handleMatches ? 1 :
        !link.encrypted ? 2 : !link.bonded ? 4 : link.keySize != 16 ? 5 :
        !identity.valid() ? 6 : 7;
    const uint16_t flags = (link.encrypted ? 1u : 0u) | (link.authenticated ? 2u : 0u) |
        (info.isBonded() ? 4u : 0u) | (link.bonded ? 8u : 0u) |
        (static_cast<uint16_t>(link.keySize) << 8);
    diagnosticRecord(7, rejection, flags);
    if (enrolled) diagnosticRecord(12, true);
    if (!accepted) server->disconnect(info.getConnHandle());
  }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo& info) override {
    const auto link = security(info);
    portENTER_CRITICAL(&authLock);
    const auto session = policy.session();
    const bool ready = storageReady;
    portEXIT_CRITICAL(&authLock);
    if (!ready || !session.authorized || session.handle != info.getConnHandle() || !link.sufficient()) return;

    BleFrame frame{};
    frame.generation = session.generation;
    frame.receivedMs = millis();
    if (characteristic->getLength() <= sizeof(frame.bytes)) {
      const auto value = characteristic->getValue();
      frame.length = value.size();
      memcpy(frame.bytes, value.data(), frame.length);
    }
    if (decodeCommand(frame.bytes, frame.length).type == DecodedCommand::Stop) {
      xQueueOverwrite(stopQueue, &frame);
      return;
    }
    if (xQueueSend(rxQueue, &frame, 0) == pdTRUE) return;
    portENTER_CRITICAL(&authLock);
    if (policy.session().generation == frame.generation) overflowSession = frame.generation;
    portEXIT_CRITICAL(&authLock);
  }
};

class TxCallbacks : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo& info, uint16_t flags) override {
    portENTER_CRITICAL(&authLock);
    if (policy.session().handle == info.getConnHandle()) subscribed = (flags & 1) != 0;
    portEXIT_CRITICAL(&authLock);
    diagnosticRecord(8, flags & 3u);
  }
};

DeviceCallbacks deviceCallbacks;
ServerCallbacks serverCallbacks;
RxCallbacks rxCallbacks;
TxCallbacks txCallbacks;

BleSession txSession() {
  portENTER_CRITICAL(&authLock);
  auto session = policy.session();
  session.authorized = session.authorized && subscribed && storageReady;
  portEXIT_CRITICAL(&authLock);
  return session;
}

// Run notify on the NimBLE host task so a disconnect/reused handle cannot
// interleave with the final generation check and transmission.
void pumpTx(ble_npl_event*) {
  portENTER_CRITICAL(&authLock);
  const bool paused = txPaused;
  portEXIT_CRITICAL(&authLock);
  if (paused) {
    ble_npl_callout_reset(&txPump, ble_npl_time_ms_to_ticks32(4));
    return;
  }
  if (!outgoing.length && xQueueReceive(txQueue, &outgoing, 0) != pdTRUE) return;
  const auto session = txSession();
  if (!session.authorized || session.generation != outgoing.generation) {
    outgoing.length = 0;
    txOffset = 0;
    txAttempts = 0;
    resetFraming = false;
  } else {
    const uint16_t mtu = server->getPeerMTU(session.handle);
    const size_t maxChunk = mtu > 3 ? std::min<size_t>(mtu - 3, 180) : 20;
    const size_t count = std::min<size_t>(outgoing.length - txOffset, maxChunk);
    const uint8_t newline = '\n';
    const bool sent = resetFraming
        ? tx->notify(&newline, 1, session.handle)
        : tx->notify(reinterpret_cast<const uint8_t*>(outgoing.bytes) + txOffset,
                     count, session.handle);
    if (sent) {
      if (resetFraming) resetFraming = false;
      else txOffset += count;
      txAttempts = 0;
    }
    if (txOffset == outgoing.length || (!sent && ++txAttempts >= 3)) {
      resetFraming = txOffset > 0 && txOffset != outgoing.length;
      outgoing.length = 0;
      txOffset = 0;
      txAttempts = 0;
    }
  }
  if (outgoing.length || uxQueueMessagesWaiting(txQueue)) {
    ble_npl_callout_reset(&txPump, ble_npl_time_ms_to_ticks32(4));
  }
}

void kickTx(ble_npl_event*) {
  if (!ble_npl_callout_is_active(&txPump)) pumpTx(nullptr);
}

// The main loop owns persistent enrollment and explicit USB revocation.
// BLE callbacks only reserve a fully qualified candidate under authLock.
void serviceEnrollment() {
  PeerId candidate{};
  portENTER_CRITICAL(&authLock);
  const bool pending = policy.enrollmentCandidate(candidate);
  const bool allowed = storageReady && !unexpectedIo;
  if (pending) storageReady = false; // No ingress/status authority during persistent commit.
  portEXIT_CRITICAL(&authLock);
  if (!pending) return;
#if WS_BENCH_CONTINUOUS_SETUP
  BenchRadioHold radioHold(portMAX_DELAY);
#endif
  EnrollmentStore store;
  const auto result = allowed ? commitFirstOwner(store, candidate, [&]() {
    portENTER_CRITICAL(&authLock);
    PeerId stillReserved{};
    const bool commit = !unexpectedIo && policy.enrollmentCandidate(stillReserved) &&
                        stillReserved == candidate;
    // Commit decision: later unexpected IO retires this owner session; it cannot
    // retroactively revoke the already qualified owner. Wire authority stays off.
    if (commit) policy.finishEnrollment(true);
    portEXIT_CRITICAL(&authLock);
    return commit;
  }) : OwnerCommit::GuardWriteFailed;
  const bool committed = result == OwnerCommit::Saved;
  portENTER_CRITICAL(&authLock);
  if (!committed) policy.failStorage();
  storageReady = committed;
  const auto session = policy.session();
  portEXIT_CRITICAL(&authLock);
  diagnosticRecord(13, committed);
  if (committed) {
    Serial.println("Phone saved as owner.");
    return;
  }
  // Target only this first-enrollment candidate, including an activation failure
  // after the RAM commit decision. A failed cleanup never restores authority.
  if (session.handle != AuthPolicy::noHandle) server->disconnect(session.handle);
  const bool wasAdvertising = NimBLEDevice::getAdvertising()->isAdvertising();
  const bool stopped = !wasAdvertising || NimBLEDevice::stopAdvertising();
  const bool removed = stopped && NimBLEDevice::deleteBond(NimBLEAddress(candidate.address, candidate.type));
  diagnosticRecord(14, removed);
  if (wasAdvertising && stopped) NimBLEDevice::startAdvertising();
  Serial.println("Owner save failed. BLE control is disabled for this boot.");
}

void handleUsb(const char* input) {
  if (!strcmp(input, "PAIR OPEN")) {
    portENTER_CRITICAL(&authLock);
    const bool opened = policy.openPairing(millis());
    portEXIT_CRITICAL(&authLock);
    diagnosticRecord(11, opened);
#if WS_BENCH_CONTINUOUS_SETUP
    portENTER_CRITICAL(&authLock);
    const bool available = policy.pairingOpen(millis());
    portEXIT_CRITICAL(&authLock);
    if (available) Serial.println("BENCH first-owner setup is continuously available.");
#else
    if (opened) Serial.println("USB setup open for 120 seconds. Connect the intended phone.");
#endif
    else Serial.println("Setup unavailable. Disconnect the current peer or revoke the owner first.");
    return;
  }

  if (!strcmp(input, "PAIR APPROVE")) {
    Serial.println("PAIR APPROVE is obsolete. Owner enrollment is automatic during USB setup.");
    return;
  }

  if (!strcmp(input, "PAIR REVOKE")) {
#if WS_BENCH_CONTINUOUS_SETUP
    BenchRadioHold radioHold(portMAX_DELAY);
#endif
    portENTER_CRITICAL(&authLock);
#if WS_BENCH_CONTINUOUS_SETUP
    // Automatic unowned setup cannot accept a new peer during explicit revocation.
    storageReady = false;
#endif
    const auto session = policy.session();
    policy.revoke();
    subscribed = false;
    overflowSession = 0;
    portEXIT_CRITICAL(&authLock);
    if (session.handle != AuthPolicy::noHandle) server->disconnect(session.handle);
    const bool ownerCleared = writeOwner(PeerId{});
    const bool bondsCleared = NimBLEDevice::deleteAllBonds();
    const bool guardCleared = ownerCleared && bondsCleared && writeEnrollmentGuard(false);
    if (!ownerCleared || !bondsCleared || !guardCleared) {
      portENTER_CRITICAL(&authLock);
      storageReady = false;
      portEXIT_CRITICAL(&authLock);
      Serial.println("Revocation storage failed. Control is disabled for this boot. Check storage before restarting.");
    } else {
      portENTER_CRITICAL(&authLock);
      storageReady = true;
      portEXIT_CRITICAL(&authLock);
      Serial.println("Phone revoked. Open a new USB setup window to enroll again.");
    }
  }
}

}  // namespace

bool beginBleSecurity(const char* name) {
#if WS_BENCH_CONTINUOUS_SETUP
  benchRadioGate = xSemaphoreCreateMutexStatic(&benchRadioGateStorage);
  if (!benchRadioGate) return false;
#endif
  // This function does not erase NVS; earlier Arduino startup can erase it on compatibility errors.
  if (nvs_flash_init() != ESP_OK) return false;
  Preferences preferences;
  if (!preferences.begin("wsble", false)) return false;
  const bool recoveryRequired = enrollmentRecoveryRequired();
  PeerId stored{};
  if (!recoveryRequired && preferences.getBytesLength("owner") == sizeof(stored)) {
    preferences.getBytes("owner", &stored, sizeof(stored));
  }
  preferences.end();
  policy.loadOwner(stored);
  rxQueue = xQueueCreateStatic(bleIngressDepth, sizeof(BleFrame), rxBuffer, &rxQueueStorage);
  stopQueue = xQueueCreateStatic(1, sizeof(BleFrame), stopBuffer, &stopQueueStorage);
  txQueue = xQueueCreateStatic(txDepth, sizeof(TxFrame), txBuffer, &txQueueStorage);
  if (!rxQueue || !stopQueue || !txQueue || !NimBLEDevice::init(name)) return false;
  storageReady = !recoveryRequired;
  if (recoveryRequired) {
    Serial.println("Enrollment recovery required. BLE control is disabled until USB revoke.");
  }
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
  NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
  NimBLEDevice::setDeviceCallbacks(&deviceCallbacks);
  NimBLEDevice::setMTU(185);
  NimBLEDevice::setPower(ESP_PWR_LVL_P6);
  ble_npl_event_init(&txKick, kickTx, nullptr);
  ble_npl_callout_init(&txPump, nimble_port_get_dflt_eventq(), pumpTx, nullptr);
  server = NimBLEDevice::createServer();
  server->setCallbacks(&serverCallbacks, false);
  server->advertiseOnDisconnect(true);
  auto* service = server->createService(serviceId);
  auto* rx = service->createCharacteristic(rxId, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_ENC,
                                           kMaxCommandBytes);
  tx = service->createCharacteristic(txId, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::READ_ENC |
                                           NIMBLE_PROPERTY::NOTIFY, 20);
  rx->setCallbacks(&rxCallbacks);
  tx->setCallbacks(&txCallbacks);
  server->start();
  auto* advertising = NimBLEDevice::getAdvertising();
  advertising->enableScanResponse(true);
  advertising->setName(name);
  advertising->addServiceUUID(serviceId);
  const bool listener = NimBLEDevice::setCustomGapHandler(diagnosticGap);
  diagnosticRecord(1, listener, ble_hs_synced());
#if WS_BENCH_CONTINUOUS_SETUP
  openBenchSetupIfEligible();
#endif
  const bool started = NimBLEDevice::startAdvertising();
  diagnosticRecord(15, started);
#if WS_BENCH_CONTINUOUS_SETUP
  ble_npl_callout_init(&benchRecoveryTimer, nimble_port_get_dflt_eventq(), recoverIdleAdvertising, nullptr);
  ble_npl_callout_reset(&benchRecoveryTimer, ble_npl_time_ms_to_ticks32(1000));
#endif
  return started;
}

void serviceBleSecurity() {
  if (!server) return;
  serviceEnrollment();
#if WS_BENCH_CONTINUOUS_SETUP
  openBenchSetupIfEligible();
#endif
  serviceDiagnostics();
  portENTER_CRITICAL(&authLock);
  const auto session = policy.session();
  const uint32_t now = millis();
  const bool expired = policy.closeExpiredPairing(now);
#if WS_BENCH_CONTINUOUS_SETUP
  // The separate host-queue deadline retires only public, non-pending sessions.
  const bool unauthenticated = false;
#else
  const bool unauthenticated = !session.authorized && !policy.enrollmentPending() && !policy.pairingOpen(now) &&
                               now - connectedAt >= 8000u;
#endif
  portEXIT_CRITICAL(&authLock);
  if ((expired || unauthenticated) && session.handle != AuthPolicy::noHandle) {
    server->disconnect(session.handle);
  }

  static char line[32]{};
  static size_t used = 0;
  static bool discard = false;
  for (unsigned count = 0; count < 32 && Serial.available(); ++count) {
    const char byte = static_cast<char>(Serial.read());
    if (byte == '\r') continue;
    if (byte == '\n') {
      line[used] = 0;
      if (!discard && storageReady) handleUsb(line);
      // A failed persistent revoke can still be retried over the attached USB.
      else if (!discard && !strcmp(line, "PAIR REVOKE")) handleUsb(line);
      used = 0;
      discard = false;
    } else if (used + 1 < sizeof(line) && !discard) {
      line[used++] = byte;
    } else {
      discard = true;
    }
  }
}

BleSession currentBleSession() {
  portENTER_CRITICAL(&authLock);
  auto session = policy.session();
  session.authorized = session.authorized && storageReady;
  portEXIT_CRITICAL(&authLock);
  return session;
}

bool receiveBleFrame(BleFrame& frame) {
  return rxQueue && xQueueReceive(rxQueue, &frame, 0) == pdTRUE;
}

bool receiveBleStop(BleFrame& frame) {
  return stopQueue && xQueueReceive(stopQueue, &frame, 0) == pdTRUE;
}

uint32_t takeBleOverflow() {
  portENTER_CRITICAL(&authLock);
  const uint32_t generation = overflowSession;
  overflowSession = 0;
  portEXIT_CRITICAL(&authLock);
  return generation;
}

void setBleTxPaused(bool paused) {
  portENTER_CRITICAL(&authLock);
  txPaused = paused;
  portEXIT_CRITICAL(&authLock);
}

bool sendBleLine(uint32_t generation, const char* bytes, size_t length) {
  const auto session = txSession();
  if (!session.authorized || generation != session.generation || length >= txCapacity) return false;
  TxFrame frame{};
  frame.generation = generation;
  frame.length = length + 1;
  memcpy(frame.bytes, bytes, length);
  frame.bytes[length] = '\n';
  if (xQueueSend(txQueue, &frame, 0) != pdTRUE) return false;
  ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &txKick);
  return true;
}

}  // namespace ws
