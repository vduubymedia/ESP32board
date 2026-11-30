#pragma once
#include "auth_policy.h"

namespace ws {
enum class OwnerCommit {
  Saved, GuardWriteFailed, OwnerWriteFailed, RejectedRolledBack, RollbackFailed, ActivationFailed
};

// The durable guard prevents a reboot from loading a staged or rejected owner.
// decide() is the serialized commit decision after the owner write; it must not
// expose command/status authority until this function returns Saved.
template<class Store, class Decide>
OwnerCommit commitFirstOwner(Store& store, const PeerId& candidate, Decide decide) {
  if (!store.setGuard(true)) return OwnerCommit::GuardWriteFailed;
  if (!store.write(candidate)) return OwnerCommit::OwnerWriteFailed;
  if (!decide()) {
    return store.write(PeerId{}) ? OwnerCommit::RejectedRolledBack : OwnerCommit::RollbackFailed;
  }
  if (!store.setGuard(false)) return OwnerCommit::ActivationFailed;
  return OwnerCommit::Saved;
}
}  // namespace ws
