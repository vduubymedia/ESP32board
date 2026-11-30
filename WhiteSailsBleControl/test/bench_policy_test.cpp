#include "auth_policy.h"
#include <cstdio>
#include <initializer_list>

#if !WS_BENCH_CONTINUOUS_SETUP
#error This test exercises only the explicit bench option.
#endif

using ws::AuthPolicy;
using ws::PeerId;
constexpr PeerId owner{{1,2,3,4,5,6},0};
constexpr PeerId stranger{{1,2,3,4,5,7},0};
constexpr ws::LinkSecurity secure{true,false,true,16};
#define CHECK(test) do { if (!(test)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#test); return 1; } } while (0)

int main() {
  // Firmware opens only after its storage gate; the policy starts closed.
  AuthPolicy p;
  CHECK(!p.pairingOpen(0)); CHECK(!p.connect(7,0));
  CHECK(p.openPairing(100));
  for (uint32_t now : {120100u,86400100u,UINT32_MAX,0u,100u}) {
    CHECK(p.pairingOpen(now)); CHECK(!p.closeExpiredPairing(now));
  }
  CHECK(p.connect(7,86400100u)); CHECK(!p.connect(8,86400101u));
  p.disconnect(7); CHECK(p.pairingOpen(86400102u));
  CHECK(!p.preservesBond(owner)); CHECK(p.connect(8,86400103u));

  // Extended eligibility never bypasses encrypted/bonded/128-bit identity gates.
  for (const auto& weak : {ws::LinkSecurity{false,false,true,16},
      ws::LinkSecurity{true,false,false,16},ws::LinkSecurity{true,false,true,15}}) {
    CHECK(!p.acceptLink(8,owner,weak,86400104u)); CHECK(!p.session().authorized);
  }
  CHECK(!p.acceptLink(8,PeerId{},secure,86400104u));
  CHECK(p.acceptLink(8,owner,secure,86400104u));
  PeerId candidate{};
  CHECK(p.beginEnrollment(86400104u,candidate)); CHECK(candidate==owner);
  CHECK(!p.pairingOpen(86400105u)); CHECK(!p.session().authorized);
  p.disconnect(8); CHECK(!p.connect(9,86400106u));
  CHECK(!p.openPairing(86400106u)); CHECK(p.preservesBond(owner));

  // Only successful persistent commit becomes ownership; owner reconnect remains gated.
  p.finishEnrollment(true); CHECK(!p.pairingOpen(86400107u));
  CHECK(!p.openPairing(86400107u)); CHECK(p.connect(9,86400107u));
  CHECK(!p.acceptLink(9,stranger,secure,86400108u));
  CHECK(p.acceptLink(9,owner,secure,86400108u)); CHECK(p.session().authorized);
  p.disconnect(9); const auto generation=p.session().generation;
  CHECK(p.connect(9,86400109u)); CHECK(p.acceptLink(9,owner,secure,86400110u));
  CHECK(p.session().authorized && p.session().generation!=generation);

  // Storage failure stays closed indefinitely, including a disconnected reservation.
  for (bool disconnected : {false,true}) {
    AuthPolicy failed; CHECK(failed.openPairing(0)); CHECK(failed.connect(7,1));
    CHECK(failed.acceptLink(7,owner,secure,2)); CHECK(failed.beginEnrollment(2,candidate));
    if (disconnected) failed.disconnect(7);
    failed.finishEnrollment(false); failed.disconnect(7);
    CHECK(!failed.pairingOpen(UINT32_MAX)); CHECK(!failed.openPairing(4));
    CHECK(!failed.connect(8,5)); CHECK(!failed.session().authorized);
  }

  // A restored owner or recovery guard cannot silently become first-owner setup.
  AuthPolicy restored; restored.loadOwner(owner); CHECK(!restored.openPairing(0));
  CHECK(restored.connect(1,1)); CHECK(!restored.acceptLink(1,stranger,secure,2));
  CHECK(restored.acceptLink(1,owner,secure,2)); CHECK(restored.session().authorized);
  restored.failStorage(); restored.disconnect(1); CHECK(!restored.openPairing(3));
  CHECK(!restored.connect(2,4));

  // Explicit revoke retires the reservation; firmware reopens only after successful storage work.
  AuthPolicy revoked; CHECK(revoked.openPairing(0)); CHECK(revoked.connect(7,1));
  CHECK(revoked.acceptLink(7,owner,secure,2)); CHECK(revoked.beginEnrollment(2,candidate));
  revoked.revoke(); revoked.disconnect(7); revoked.finishEnrollment(true);
  CHECK(!revoked.session().authorized); CHECK(!revoked.pairingOpen(3));
  CHECK(!revoked.connect(8,3)); CHECK(revoked.openPairing(4));
  CHECK(revoked.pairingOpen(UINT32_MAX)); CHECK(!revoked.preservesBond(owner));
  std::puts("bench policy: 6 scenario groups passed");
}
