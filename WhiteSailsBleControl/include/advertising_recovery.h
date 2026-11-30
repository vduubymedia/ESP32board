#pragma once
#include <stdint.h>

namespace ws {
inline bool benchHandshakeExpired(uint32_t now, uint32_t connectedAt, bool storageReady,
                                  bool publicSession, bool authorized, bool pending) {
  return storageReady && publicSession && !authorized && !pending && now - connectedAt >= 60000u;
}
struct AdvertisingState {
  bool storageReady, synced, advertising, hostConnection, connecting;
  bool applicationSession, enrollmentPending, maintenance;
};
class RetiredHandshake {
 public:
  void retire(uint16_t handle) { handle_ = handle; attempted_ = false; }
  void disconnected(uint16_t handle) { if (handle_ == handle) handle_ = UINT16_MAX; }
  void newPublicConnection(uint16_t handle) { disconnected(handle); }
  template<typename Terminate>
  bool poll(uint32_t now, Terminate terminate) {
    if (handle_ == UINT16_MAX || (attempted_ && now - lastAttempt_ < 1000u)) return false;
    attempted_ = true;
    lastAttempt_ = now;
    if (terminate(handle_)) handle_ = UINT16_MAX;
    return true;
  }
 private:
  uint16_t handle_ = UINT16_MAX;
  uint32_t lastAttempt_ = 0;
  bool attempted_ = false;
};
class AdvertisingRecovery {
 public:
  template<typename Start>
  bool poll(uint32_t now, const AdvertisingState& state, Start start) {
    if (!state.storageReady || !state.synced || state.advertising || state.hostConnection ||
        state.connecting || state.applicationSession || state.enrollmentPending || state.maintenance ||
        (attempted_ && now - lastAttempt_ < 1000u)) return false;
    attempted_ = true;
    lastAttempt_ = now;
    start();
    return true;
  }
 private:
  uint32_t lastAttempt_ = 0;
  bool attempted_ = false;
};
}  // namespace ws
