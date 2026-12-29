// HYP-10: miser::lease::WindowLease<K, L> & ArmedTimerGuard<K> specification.
// Proves 1-to-1 linear conservation of close-timer guards and active hardware leases:
// - `open_until` pre-arms close timer `K`; if `open(guard)` fails, `guard` is
//   automatically disarmed (`mintedGuards == consumedGuards + disarmedGuards`).
// - Every opened lease consumed an accepted close-timer guard (`mintedLeases == consumedGuards`).
// - If fallible `reap(L)` fails when closing (e.g., full output queue on base-RX restore),
//   `PendingReap` retains `L` (`ShHoldWarmSram`) and retries via `poll_reap`.
module window_lease {
  type WinPhase = WinIdle | WinOpen | WinPendingReap
  type SleepHold = ShIdle | ShHoldWarmSram

  type WindowAction =
    | ActInit
    | ActTick
    | ActOpenTimerRejected
    | ActOpenCallbackRejected
    | ActOpenSuccess
    | ActOpenWhileBusy
    | ActCloseEarly
    | ActCloseStaleKey
    | ActCloseDuplicate
    | ActCloseReapBlocked
    | ActCloseSuccess
    | ActPollReapBlocked
    | ActPollReapSuccess
    | ActForceCloseBlocked
    | ActForceCloseSuccess

  pure val MAX_TIME = 3
  pure val MAX_OPS = 4

  var now: int
  var phase: WinPhase
  var activeKey: int
  var untilMs: int
  var leaseId: int
  var mintedGuards: int
  var consumedGuards: int
  var disarmedGuards: int
  var mintedLeases: int
  var reapedLeases: int
  var lastAction: WindowAction

  pure def winSleepHold(p: WinPhase): SleepHold =
    if (p == WinIdle) ShIdle else ShHoldWarmSram

  action init = all {
    now' = 0,
    phase' = WinIdle,
    activeKey' = 0,
    untilMs' = 0,
    leaseId' = 0,
    mintedGuards' = 0,
    consumedGuards' = 0,
    disarmedGuards' = 0,
    mintedLeases' = 0,
    reapedLeases' = 0,
    lastAction' = ActInit,
  }

  action keepCounts(tag: WindowAction): bool = all {
    now' = now,
    phase' = phase,
    activeKey' = activeKey,
    untilMs' = untilMs,
    leaseId' = leaseId,
    mintedGuards' = mintedGuards,
    consumedGuards' = consumedGuards,
    disarmedGuards' = disarmedGuards,
    mintedLeases' = mintedLeases,
    reapedLeases' = reapedLeases,
    lastAction' = tag,
  }

  action tick = all {
    now < MAX_TIME,
    now' = now + 1,
    phase' = phase,
    activeKey' = activeKey,
    untilMs' = untilMs,
    leaseId' = leaseId,
    mintedGuards' = mintedGuards,
    consumedGuards' = consumedGuards,
    disarmedGuards' = disarmedGuards,
    mintedLeases' = mintedLeases,
    reapedLeases' = reapedLeases,
    lastAction' = ActTick,
  }

  action openTimerRejected = all {
    phase == WinIdle,
    keepCounts(ActOpenTimerRejected),
  }

  action openCallbackRejected = all {
    phase == WinIdle,
    mintedGuards < MAX_OPS,
    now' = now,
    phase' = WinIdle,
    activeKey' = 0,
    untilMs' = 0,
    leaseId' = 0,
    mintedGuards' = mintedGuards + 1,
    consumedGuards' = consumedGuards,
    disarmedGuards' = disarmedGuards + 1,
    mintedLeases' = mintedLeases,
    reapedLeases' = reapedLeases,
    lastAction' = ActOpenCallbackRejected,
  }

  action openSuccess(key: int, until: int): bool = all {
    phase == WinIdle,
    mintedGuards < MAX_OPS,
    until > now,
    now' = now,
    phase' = WinOpen,
    activeKey' = key,
    untilMs' = until,
    leaseId' = mintedLeases + 1,
    mintedGuards' = mintedGuards + 1,
    consumedGuards' = consumedGuards + 1,
    disarmedGuards' = disarmedGuards,
    mintedLeases' = mintedLeases + 1,
    reapedLeases' = reapedLeases,
    lastAction' = ActOpenSuccess,
  }

  action openWhileBusy = all {
    phase != WinIdle,
    keepCounts(ActOpenWhileBusy),
  }

  action closeEarly = all {
    phase == WinOpen,
    now < untilMs,
    keepCounts(ActCloseEarly),
  }

  action closeStaleKey(probeKey: int): bool = all {
    phase == WinOpen,
    probeKey != activeKey,
    keepCounts(ActCloseStaleKey),
  }

  action closeDuplicate = all {
    phase != WinOpen,
    keepCounts(ActCloseDuplicate),
  }

  action closeDue(reapOk: bool): bool = all {
    phase == WinOpen,
    now >= untilMs,
    now' = now,
    phase' = if (reapOk) WinIdle else WinPendingReap,
    activeKey' = 0,
    untilMs' = 0,
    leaseId' = if (reapOk) 0 else leaseId,
    mintedGuards' = mintedGuards,
    consumedGuards' = consumedGuards,
    disarmedGuards' = disarmedGuards,
    mintedLeases' = mintedLeases,
    reapedLeases' = if (reapOk) reapedLeases + 1 else reapedLeases,
    lastAction' = if (reapOk) ActCloseSuccess else ActCloseReapBlocked,
  }

  action pollReap(reapOk: bool): bool = all {
    phase == WinPendingReap,
    now' = now,
    phase' = if (reapOk) WinIdle else WinPendingReap,
    activeKey' = 0,
    untilMs' = 0,
    leaseId' = if (reapOk) 0 else leaseId,
    mintedGuards' = mintedGuards,
    consumedGuards' = consumedGuards,
    disarmedGuards' = disarmedGuards,
    mintedLeases' = mintedLeases,
    reapedLeases' = if (reapOk) reapedLeases + 1 else reapedLeases,
    lastAction' = if (reapOk) ActPollReapSuccess else ActPollReapBlocked,
  }

  action forceClose(reapOk: bool): bool = all {
    phase != WinIdle,
    now' = now,
    phase' = if (reapOk) WinIdle else WinPendingReap,
    activeKey' = 0,
    untilMs' = 0,
    leaseId' = if (reapOk) 0 else leaseId,
    mintedGuards' = mintedGuards,
    consumedGuards' = consumedGuards,
    disarmedGuards' = disarmedGuards,
    mintedLeases' = mintedLeases,
    reapedLeases' = if (reapOk) reapedLeases + 1 else reapedLeases,
    lastAction' = if (reapOk) ActForceCloseSuccess else ActForceCloseBlocked,
  }

  action step = {
    nondet key = oneOf(Set(1, 2))
    nondet until = oneOf(Set(1, 2, 3))
    nondet reapOk = oneOf(Set(true, false))
    any {
      tick,
      openTimerRejected,
      openCallbackRejected,
      openSuccess(key, until),
      openWhileBusy,
      closeEarly,
      closeStaleKey(key),
      closeDuplicate,
      closeDue(reapOk),
      pollReap(reapOk),
      forceClose(reapOk),
    }
  }

  val inv_guard_conservation =
    mintedGuards == consumedGuards + disarmedGuards

  val inv_open_requires_consumed_guard =
    mintedLeases == consumedGuards

  val inv_linear_lease_conservation =
    (mintedLeases - reapedLeases) == (if (phase == WinIdle) 0 else 1)

  val inv_phase_metadata = all {
    (phase == WinOpen) == (activeKey > 0 and untilMs > 0),
    (phase == WinIdle) == (leaseId == 0),
    (phase == WinPendingReap) implies (activeKey == 0 and untilMs == 0 and leaseId == mintedLeases),
  }

  val inv_sleep_hold_covers_pending_reap =
    (winSleepHold(phase) == ShHoldWarmSram) == (phase != WinIdle)

  val inv_all = all {
    inv_guard_conservation,
    inv_open_requires_consumed_guard,
    inv_linear_lease_conservation,
    inv_phase_metadata,
    inv_sleep_hold_covers_pending_reap,
  }

  temporal fairReapResolution = (
    always(eventually(phase != WinPendingReap or lastAction == ActPollReapSuccess or lastAction == ActForceCloseSuccess))
  ) implies always(phase == WinPendingReap implies eventually(phase == WinIdle and mintedLeases == reapedLeases))

  run fullCoverageWitness = init
    .then(closeDuplicate)
    .then(openTimerRejected).expect(mintedGuards == 0 and phase == WinIdle)
    .then(openCallbackRejected)
    .expect(mintedGuards == 1 and disarmedGuards == 1 and mintedLeases == 0 and phase == WinIdle)
    .then(openSuccess(1, 2))
    .expect(phase == WinOpen and activeKey == 1 and leaseId == 1 and consumedGuards == 1)
    .then(openWhileBusy).expect(leaseId == 1 and mintedGuards == 2)
    .then(closeEarly).expect(phase == WinOpen)
    .then(closeStaleKey(2)).expect(phase == WinOpen)
    .then(tick).then(tick)
    .then(closeDue(false))
    .expect(phase == WinPendingReap and leaseId == 1 and reapedLeases == 0 and winSleepHold(phase) == ShHoldWarmSram)
    .then(openWhileBusy)
    .then(closeDuplicate)
    .then(pollReap(false)).expect(phase == WinPendingReap and reapedLeases == 0)
    .then(pollReap(true)).expect(phase == WinIdle and leaseId == 0 and reapedLeases == 1)
    .then(openSuccess(2, 3)).expect(phase == WinOpen and leaseId == 2)
    .then(forceClose(false)).expect(phase == WinPendingReap and leaseId == 2)
    .then(forceClose(true)).expect(phase == WinIdle and reapedLeases == 2)
    .then(openSuccess(1, 3)).expect(phase == WinOpen and leaseId == 3)
    .then(tick)
    .then(closeDue(true))
    .expect(phase == WinIdle and mintedLeases == 3 and reapedLeases == 3 and mintedGuards == 4)
}
