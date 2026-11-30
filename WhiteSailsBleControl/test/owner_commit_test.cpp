#include "owner_commit.h"
#include <cassert>
#include <cstdio>

constexpr ws::PeerId phone{{1,2,3,4,5,6},0};
struct Store {
  bool guarded=false, guardFails=false, ownerFails=false, rollbackFails=false, activationFails=false;
  bool invalidateDuringWrite=false, rejected=false;
  unsigned writes=0;
  ws::PeerId owner{};
  bool setGuard(bool value) {
    if ((value && guardFails) || (!value && activationFails)) return false;
    guarded=value; return true;
  }
  bool write(const ws::PeerId& value) {
    ++writes;
    if (!value.valid() && rollbackFails) return false;
    owner=value;
    if (value.valid() && invalidateDuringWrite) rejected=true;
    return !(value.valid() && ownerFails);
  }
  bool bootMayLoadOwner() const { return !guarded && owner.valid(); }
};

int main() {
  Store ok; bool decision=false;
  assert(ws::commitFirstOwner(ok,phone,[&]{decision=true;return true;})==ws::OwnerCommit::Saved);
  assert(decision && ok.bootMayLoadOwner() && ok.owner==phone);
  Store invalid; invalid.invalidateDuringWrite=true;
  assert(ws::commitFirstOwner(invalid,phone,[&]{return !invalid.rejected;})==ws::OwnerCommit::RejectedRolledBack);
  assert(invalid.writes==2 && !invalid.owner.valid() && !invalid.bootMayLoadOwner());
  Store rollback; rollback.invalidateDuringWrite=true; rollback.rollbackFails=true;
  assert(ws::commitFirstOwner(rollback,phone,[&]{return !rollback.rejected;})==ws::OwnerCommit::RollbackFailed);
  assert(rollback.owner==phone && rollback.guarded && !rollback.bootMayLoadOwner());
  Store ownerFailure; ownerFailure.ownerFails=true;
  assert(ws::commitFirstOwner(ownerFailure,phone,[]{assert(false);return true;})==ws::OwnerCommit::OwnerWriteFailed);
  assert(!ownerFailure.bootMayLoadOwner()); // Even an indeterminate partial write stays guarded.
  Store guardFailure; guardFailure.guardFails=true;
  assert(ws::commitFirstOwner(guardFailure,phone,[]{assert(false);return true;})==ws::OwnerCommit::GuardWriteFailed);
  assert(guardFailure.writes==0 && !guardFailure.bootMayLoadOwner());
  Store activationFailure; activationFailure.activationFails=true;
  assert(ws::commitFirstOwner(activationFailure,phone,[]{return true;})==ws::OwnerCommit::ActivationFailed);
  assert(activationFailure.guarded && !activationFailure.bootMayLoadOwner());
  Store interrupted; assert(interrupted.setGuard(true)); assert(interrupted.write(phone));
  assert(!interrupted.bootMayLoadOwner());
  Store oldOwner; oldOwner.owner=phone; // Existing seven-byte owners have no guard.
  assert(oldOwner.bootMayLoadOwner());
  puts("owner commit: 8 persistence/invalidation/reboot scenarios passed");
}
