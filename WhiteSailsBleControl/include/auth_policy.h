#pragma once

#include <stdint.h>
#include <string.h>

#ifndef WS_BENCH_CONTINUOUS_SETUP
#define WS_BENCH_CONTINUOUS_SETUP 0
#endif
static_assert(WS_BENCH_CONTINUOUS_SETUP == 0 || WS_BENCH_CONTINUOUS_SETUP == 1,
              "The bench setup option must be explicitly zero or one");

namespace ws {

struct PeerId {
  uint8_t address[6];
  uint8_t type;

  bool valid() const {
    const uint8_t empty[6]{};
    return type <= 1 && memcmp(address, empty, sizeof(address)) != 0;
  }

  bool operator==(const PeerId& other) const {
    return type == other.type && memcmp(address, other.address, sizeof(address)) == 0;
  }
};

struct LinkSecurity {
  bool encrypted;
  bool authenticated;
  bool bonded;
  uint8_t keySize;

  bool sufficient() const { return encrypted && bonded && keySize == 16; }
};

struct BleSession {
  uint32_t generation;
  uint16_t handle;
  bool authorized;
};

class AuthPolicy {
 public:
  static constexpr uint16_t noHandle = UINT16_MAX;

  void loadOwner(const PeerId& identity) {
    owner_ = identity.valid() ? identity : PeerId{};
  }

  bool connect(uint16_t handle, uint32_t now) {
    if (enrollmentFailed_ || handle == noHandle || handle_ != noHandle ||
        (!owner_.valid() && !pairingOpen(now))) {
      return false;
    }
    if (++generation_ == 0) ++generation_;
    handle_ = handle;
    return true;
  }

  bool openPairing(uint32_t now) {
    if (enrollmentFailed_ || owner_.valid() || enrollment_.valid() ||
        handle_ != noHandle || pairingOpen(now)) return false;
    openedAt_ = now;
    open_ = true;
    return true;
  }

  bool pairingOpen(uint32_t now) const {
#if WS_BENCH_CONTINUOUS_SETUP
    (void)now;
    return open_ && !enrollmentFailed_ && !owner_.valid() && !enrollment_.valid();
#else
    return open_ && now - openedAt_ < 120000u;
#endif
  }

  bool closeExpiredPairing(uint32_t now) {
    if (!open_ || pairingOpen(now)) return false;
    open_ = false;
    peer_ = {};
    return true;
  }

  bool acceptLink(uint16_t handle, const PeerId& peer, const LinkSecurity& link, uint32_t now) {
    if (enrollmentFailed_ || handle == noHandle || handle != handle_) return false;
    peer_ = {};
    if (!link.sufficient() || !peer.valid()) return false;
    if (owner_.valid() ? !(owner_ == peer) :
        (enrollment_.valid() ? !(enrollment_ == peer) : !pairingOpen(now))) return false;
    peer_ = peer;
    return true;
  }

  bool beginEnrollment(uint32_t now, PeerId& identity) {
    if (enrollmentFailed_ || owner_.valid() || enrollment_.valid() ||
        !pairingOpen(now) || handle_ == noHandle || !peer_.valid()) return false;
    enrollment_ = peer_;
    identity = enrollment_;
    open_ = false;
    return true;
  }

  bool enrollmentCandidate(PeerId& identity) const {
    if (!enrollment_.valid()) return false;
    identity = enrollment_;
    return true;
  }

  bool enrollmentPending() const { return enrollment_.valid(); }

  void failStorage() {
    enrollmentFailed_ = true;
    open_ = false;
    peer_ = {};
    enrollment_ = {};
  }

  void finishEnrollment(bool persisted) {
    if (!enrollment_.valid()) return;
    if (persisted) owner_ = enrollment_;
    else {
      failStorage();
    }
    enrollment_ = {};
  }

  void disconnect(uint16_t handle) {
    if (handle == noHandle || handle != handle_) return;
    handle_ = noHandle;
    peer_ = {};
  }

  void revoke() {
    owner_ = {};
    peer_ = {};
    enrollment_ = {};
    enrollmentFailed_ = false;
    open_ = false;
  }

  bool preservesBond(const PeerId& peer) const {
    return peer.valid() && (owner_ == peer || enrollment_ == peer);
  }

  BleSession session() const {
    return {generation_, handle_, !enrollmentFailed_ && handle_ != noHandle &&
                                 owner_.valid() && owner_ == peer_};
  }

 private:
  PeerId owner_{};
  PeerId peer_{};
  PeerId enrollment_{};
  uint32_t generation_ = 0;
  uint32_t openedAt_ = 0;
  uint16_t handle_ = noHandle;
  bool open_ = false;
  bool enrollmentFailed_ = false;
};

}  // namespace ws
