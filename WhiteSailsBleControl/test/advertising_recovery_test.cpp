#include "advertising_recovery.h"
#include <cstdio>
#include <initializer_list>

#define CHECK(test) do { if (!(test)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#test); return 1; } } while (0)

int main() {
  using ws::AdvertisingRecovery;
  using ws::AdvertisingState;
  const AdvertisingState idle{true,true,false,false,false,false,false,false};
  unsigned attempts=0;
  auto start=[&]{++attempts;};
  AdvertisingRecovery r;
  CHECK(r.poll(100,idle,start)); CHECK(attempts==1);
  CHECK(!r.poll(101,idle,start)); CHECK(!r.poll(1099,idle,start));
  CHECK(r.poll(1100,idle,start)); CHECK(attempts==2);
  // An unsuccessful start remains rate-limited; the callback never cancels a link.
  CHECK(!r.poll(1101,idle,start)); CHECK(r.poll(2100,idle,start));

  // Each real host/procedure/application gate must suppress recovery independently.
  for (unsigned gate=0;gate<8;++gate) {
    AdvertisingRecovery blocked;
    auto state=idle;
    switch(gate) {
      case 0:state.storageReady=false;break;
      case 1:state.synced=false;break;
      case 2:state.advertising=true;break;
      case 3:state.hostConnection=true;break; // early link, before app CONNECT
      case 4:state.connecting=true;break;
      case 5:state.applicationSession=true;break;
      case 6:state.enrollmentPending=true;break;
      case 7:state.maintenance=true;break;
    }
    const auto before=attempts;
    CHECK(!blocked.poll(5000,state,start)); CHECK(attempts==before);
    CHECK(blocked.poll(5001,idle,start)); CHECK(attempts==before+1);
  }

  // Controller loss before public CONNECT is recoverable only after the real host link disappears.
  AdvertisingRecovery early;
  auto connected=idle; connected.hostConnection=true;
  CHECK(!early.poll(10000,connected,start));
  CHECK(!early.poll(15000,connected,start));
  CHECK(early.poll(15001,idle,start));
  auto advertising=idle; advertising.advertising=true;
  CHECK(!early.poll(17000,advertising,start));

  // Unsigned millis wrap neither floods retries nor permanently disables them.
  AdvertisingRecovery wrap;
  CHECK(wrap.poll(UINT32_MAX-499u,idle,start));
  CHECK(!wrap.poll(499u,idle,start)); CHECK(wrap.poll(500u,idle,start));
  std::puts("advertising recovery: pacing, 8 guards, early link and wrap scenarios passed");
}
