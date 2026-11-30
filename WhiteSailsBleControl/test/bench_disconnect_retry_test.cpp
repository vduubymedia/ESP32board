#include "advertising_recovery.h"
#include <cstdio>
#include <cstdlib>
#define CHECK(test) do { if (!(test)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#test); return 1; } } while (0)

int main() {
  ws::RetiredHandshake retry;
  unsigned requests=0;
  bool accepted=false;
  auto terminate=[&](uint16_t handle) { ++requests; if (handle!=7) std::abort(); return accepted; };
  CHECK(!retry.poll(0,terminate)); // Never selects an early/raw host link.
  retry.retire(7);
  CHECK(retry.poll(0,terminate)); CHECK(requests==1);
  CHECK(!retry.poll(999,terminate)); CHECK(requests==1);
  CHECK(retry.poll(1000,terminate)); CHECK(requests==2);
  accepted=true;
  CHECK(retry.poll(2000,terminate)); CHECK(requests==3);
  CHECK(!retry.poll(3000,terminate)); // Accepted termination need not be resubmitted.

  accepted=false; retry.retire(7); CHECK(retry.poll(4000,terminate));
  retry.disconnected(8); CHECK(retry.poll(5000,terminate));
  retry.disconnected(7); CHECK(!retry.poll(6000,terminate));
  // A real DISCONNECT callback clears retirement before the controller reuses its handle.
  retry.newPublicConnection(7); CHECK(!retry.poll(7000,terminate));
  retry.retire(7); CHECK(retry.poll(8000,terminate));
  retry.newPublicConnection(7); CHECK(!retry.poll(9000,terminate));

  retry.retire(7); CHECK(retry.poll(UINT32_MAX-499u,terminate));
  CHECK(!retry.poll(499u,terminate)); CHECK(retry.poll(500u,terminate));
  retry.disconnected(7); CHECK(!retry.poll(1500u,terminate));
  std::puts("bench disconnect retry: transient failure, pacing, acceptance, disconnect/reuse and wrap passed");
}
