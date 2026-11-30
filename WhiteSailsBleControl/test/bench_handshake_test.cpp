#include "advertising_recovery.h"
#include "auth_policy.h"
#include <cstdio>
#include <initializer_list>
#define CHECK(test) do { if (!(test)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#test); return 1; } } while (0)

int main() {
  using ws::benchHandshakeExpired;
  CHECK(!benchHandshakeExpired(60099,100,true,true,false,false));
  CHECK(benchHandshakeExpired(60100,100,true,true,false,false));
  CHECK(benchHandshakeExpired(90000,100,true,true,false,false));
  CHECK(!benchHandshakeExpired(90000,100,false,true,false,false));
  CHECK(!benchHandshakeExpired(90000,100,true,false,false,false)); // pre-public host link
  CHECK(!benchHandshakeExpired(90000,100,true,true,true,false));
  CHECK(!benchHandshakeExpired(90000,100,true,true,false,true));
  CHECK(!benchHandshakeExpired(29999,UINT32_MAX-29999u,true,true,false,false));
  CHECK(benchHandshakeExpired(30000,UINT32_MAX-29999u,true,true,false,false));

  // The timeout decision retires the public session before any later auth callback.
  constexpr ws::PeerId phone{{1,2,3,4,5,6},0};
  constexpr ws::LinkSecurity secure{true,false,true,16};
  ws::AuthPolicy p; CHECK(p.openPairing(0)); CHECK(p.connect(7,1));
  auto before=p.session();
  CHECK(benchHandshakeExpired(60001,1,true,true,before.authorized,p.enrollmentPending()));
  p.disconnect(before.handle);
  CHECK(!p.acceptLink(7,phone,secure,60002));
  CHECK(p.pairingOpen(60002)); CHECK(p.connect(7,60003));
  CHECK(p.session().generation!=before.generation);
  CHECK(!benchHandshakeExpired(60004,60003,true,true,false,false));
  CHECK(p.acceptLink(7,phone,secure,60004));
  ws::PeerId reserved{}; CHECK(p.beginEnrollment(60004,reserved));
  CHECK(!benchHandshakeExpired(3600000,60003,true,true,false,p.enrollmentPending()));
  p.finishEnrollment(true);
  CHECK(!benchHandshakeExpired(3600000,60003,true,true,p.session().authorized,false));
  std::puts("bench handshake: deadline, wrap, 4 exemptions, retirement and reconnect scenarios passed");
}
