#include "auth_policy.h"
#include "ble_security.h"
#include <assert.h>
#include <stdio.h>
#include <initializer_list>
using ws::AuthPolicy;
using ws::LinkSecurity;
using ws::PeerId;
constexpr PeerId owner{{1,2,3,4,5,6},0};
constexpr PeerId stranger{{1,2,3,4,5,6},1};
constexpr LinkSecurity secure{true,false,true,16};

static void window_and_persistence_required() {
  AuthPolicy p; PeerId candidate{};
  assert(!p.connect(7,100));
  assert(p.openPairing(100)); assert(p.connect(7,101));
  assert(!p.connect(8,101));
  assert(p.acceptLink(7,owner,secure,102));
  assert(!p.session().authorized);
  assert(p.beginEnrollment(102,candidate) && candidate==owner);
  assert(!p.pairingOpen(102) && !p.session().authorized);
  assert(p.enrollmentCandidate(candidate) && candidate==owner);
  assert(p.preservesBond(owner) && !p.preservesBond(stranger));
  p.finishEnrollment(true); assert(p.session().authorized);
  assert(!p.enrollmentCandidate(candidate));
}
static void security_gates_and_identity() {
  const LinkSecurity invalid[]={{false,false,true,16},{true,false,false,16},
      {true,false,true,15},{true,false,true,17},{false,true,true,16}};
  for(const auto& s:invalid) { AuthPolicy p; p.loadOwner(owner); assert(p.connect(7,1));
    assert(!p.acceptLink(7,owner,s,2)); assert(!p.session().authorized); }
  AuthPolicy p; p.loadOwner(owner); assert(p.connect(7,1));
  assert(!p.acceptLink(8,owner,secure,2));
  assert(!p.acceptLink(7,PeerId{},secure,2));
  assert(!p.acceptLink(7,stranger,secure,2));
  assert(p.acceptLink(7,owner,secure,2)); assert(p.session().authorized);
}
static void failed_disconnect_preserves_only_deadline() {
  AuthPolicy p; assert(p.openPairing(100)); assert(p.connect(7,101));
  p.disconnect(7); assert(p.pairingOpen(119999));
  assert(!p.openPairing(200)); // a retry cannot extend the existing deadline
  assert(!p.preservesBond(owner)); assert(p.connect(8,120099));
  assert(!p.acceptLink(8,owner,secure,120100));
  assert(p.closeExpiredPairing(120100)); p.disconnect(8);
  assert(!p.connect(7,120101));
}
static void expiry_rollover_and_reserved_save() {
  AuthPolicy p; constexpr uint32_t start=UINT32_MAX-10;
  assert(p.openPairing(start)); assert(p.connect(7,start+1));
  assert(!p.acceptLink(7,owner,secure,start+120000u));
  assert(p.closeExpiredPairing(start+120000u));
  p.disconnect(7); assert(!p.connect(8,start+120001u));
  AuthPolicy q; PeerId candidate{}; assert(q.openPairing(start));
  assert(q.connect(7,start)); assert(q.acceptLink(7,owner,secure,start+119999u));
  assert(q.beginEnrollment(start+119999u,candidate));
  assert(!q.closeExpiredPairing(start+120000u));
  q.finishEnrollment(true); assert(q.session().authorized);
}
static void reservation_survives_disconnect_not_replacement() {
  AuthPolicy p; PeerId candidate{}; assert(p.openPairing(1)); assert(p.connect(7,2));
  assert(p.acceptLink(7,owner,secure,3)); assert(p.beginEnrollment(3,candidate));
  // A repeated event for the already reserved peer neither replaces nor authorizes it.
  assert(p.acceptLink(7,owner,secure,4)); assert(!p.beginEnrollment(4,candidate));
  p.disconnect(7); assert(!p.session().authorized); assert(p.preservesBond(owner));
  assert(!p.openPairing(5)); assert(!p.connect(8,5));
  assert(p.enrollmentCandidate(candidate) && candidate==owner);
  p.finishEnrollment(true); assert(!p.session().authorized);
  assert(p.connect(8,6)); assert(!p.acceptLink(8,stranger,secure,7));
  p.disconnect(8); assert(p.connect(7,8)); assert(p.acceptLink(7,owner,secure,9));
  assert(p.session().authorized);
}
static void persistence_failure_closes_and_disables() {
  for(bool disconnectFirst:{false,true}) {
    AuthPolicy p; PeerId candidate{}; assert(p.openPairing(1)); assert(p.connect(7,2));
    assert(p.acceptLink(7,owner,secure,3)); assert(p.beginEnrollment(3,candidate));
    if(disconnectFirst) p.disconnect(7);
    p.finishEnrollment(false); assert(!p.session().authorized);
    assert(!p.enrollmentCandidate(candidate)); assert(!p.preservesBond(owner));
    p.disconnect(7); assert(!p.openPairing(4)); assert(!p.connect(8,5));
    p.revoke(); assert(p.openPairing(6)); // explicit recovery only
  }
}
static void unchanged_owner_storage_and_generation() {
  static_assert(sizeof(PeerId)==7,"owner storage must stay seven bytes");
  uint8_t stored[7]; memcpy(stored,&owner,7); PeerId restored{}; memcpy(&restored,stored,7);
  AuthPolicy p; p.loadOwner(restored); assert(!p.openPairing(1)); assert(p.connect(7,2));
  const LinkSecurity oldMitmBond{true,true,true,16};
  assert(p.acceptLink(7,owner,oldMitmBond,3)); const auto previous=p.session();
  PeerId candidate{}; assert(!p.beginEnrollment(3,candidate));
  p.disconnect(7); assert(p.connect(7,4)); assert(p.acceptLink(7,owner,secure,5));
  assert(p.session().authorized && p.session().generation!=previous.generation);
}
static void revoke_cancels_pending_save() {
  AuthPolicy p; PeerId candidate{}; assert(p.openPairing(1)); assert(p.connect(7,2));
  assert(p.acceptLink(7,owner,secure,3)); assert(p.beginEnrollment(3,candidate));
  p.revoke(); assert(!p.enrollmentCandidate(candidate)); assert(!p.preservesBond(owner));
  p.finishEnrollment(true); assert(!p.session().authorized);
  p.disconnect(7); assert(!p.connect(8,4)); assert(p.openPairing(5));
}
static void activation_failure_retires_ram_authority() {
  AuthPolicy p; PeerId candidate{}; assert(p.openPairing(1)); assert(p.connect(7,2));
  assert(p.acceptLink(7,owner,secure,3)); assert(p.beginEnrollment(3,candidate));
  p.finishEnrollment(true); assert(p.session().authorized);
  p.failStorage(); assert(!p.session().authorized);
  p.disconnect(7); assert(!p.connect(8,4)); assert(!p.openPairing(4));
  p.revoke(); assert(p.openPairing(5));
}

static void priority_stop_dispatches_before_a_full_ordinary_queue() {
  using ws::BleFrame;
  using ws::DecodedCommand;
  static constexpr char stop[] = "{\"cmd\":\"stop\"}\n";
  static constexpr char start[] = "{\"cmd\":\"start\"}\n";
  unsigned ordinary = 0;
  unsigned dispatched = 0;
  ws::drainBleIngress(
      [&](BleFrame& frame) {
        memcpy(frame.bytes, stop, sizeof(stop) - 1);
        frame.length = sizeof(stop) - 1;
        return true;
      },
      [&](BleFrame& frame) {
        if (ordinary == ws::bleIngressDepth + 1) return false;
        ++ordinary;
        memcpy(frame.bytes, start, sizeof(start) - 1);
        frame.length = sizeof(start) - 1;
        return true;
      },
      [&](const BleFrame& frame) {
        const auto command = ws::decodeCommand(frame.bytes, frame.length);
        assert(command.type == (dispatched++ == 0 ? DecodedCommand::Stop : DecodedCommand::Start));
      });
  assert(ordinary == ws::bleIngressDepth);
  assert(dispatched == ws::bleIngressDepth + 1);
}

static void ordinary_replies_cannot_drop_the_terminal_pulse_result() {
  ws::BleReplies replies;
  for (unsigned attempt = 0; attempt < 20; ++attempt) {
    assert(replies.push({7, "ping", "pong", true, 0}) == (attempt < 16));
  }
  assert(replies.push({7, "stop", "off_unverified", false, 0xF3}, true));
  const auto* result = replies.front();
  assert(result && result->session == 7 && !result->ok && result->error == 0xF3);
  replies.pop();
  assert(replies.front() && replies.front()->ok);
}

int main() {
  window_and_persistence_required(); security_gates_and_identity();
  failed_disconnect_preserves_only_deadline(); expiry_rollover_and_reserved_save();
  reservation_survives_disconnect_not_replacement(); persistence_failure_closes_and_disables();
  unchanged_owner_storage_and_generation(); revoke_cancels_pending_save();
  activation_failure_retires_ram_authority();
  priority_stop_dispatches_before_a_full_ordinary_queue();
  ordinary_replies_cannot_drop_the_terminal_pulse_result();
  puts("rc2 authorization: 11 scenario groups passed");
}
