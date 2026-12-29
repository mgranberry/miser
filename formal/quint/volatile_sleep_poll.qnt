// HYP-10: miser::handoff::SleepHold lattice & structural `poll_volatile` composition.
// Folds `(DeadlineSlot::Hold, DeadlineSlot::Opportunity, WindowLease)` into
// `SleepHold::{ShIdle < ShDiscardable < ShHoldWarmSram}` and gates power transitions:
// - `WarmSleep` requires zero unsubmitted backpressure retries/reaps and preserves SRAM.
// - `DeepSleep` requires `sleepHold != ShHoldWarmSram` (never drops mandatory Hold work
//   or active/pending-reap leases), stages a one-shot checkpoint, and discards `Armed`
//   opportunities cleanly on wake.
// - `Shutdown` additionally requires durable `shutdownConsent`.
// - `BootReset` invalidates unconsumed/torn checkpoints (`RecLost`) and wipes volatile SRAM.
module volatile_sleep_poll {
  type Phase = Idle | Retry | Armed
  type WinPhase = WinIdle | WinOpen | WinPendingReap
  type SleepHold = ShIdle | ShDiscardable | ShHoldWarmSram
  type PowerMode = PwAwake | PwWarmSleep | PwDeepSleep | PwShutdown
  type RecoveryKind = RecClean | RecRetained | RecLost

  type SleepAction =
    | ActInit
    | ActArmHold
    | ActCompleteHold
    | ActArmOpp
    | ActCompleteOpp
    | ActOpenWindow
    | ActCloseWindowBlocked
    | ActCloseWindowOk
    | ActSetConsent
    | ActPollVolatile
    | ActDenyWarmSleep
    | ActEnterWarmSleep
    | ActWakeWarmSleep
    | ActDenyDeepSleep
    | ActEnterDeepSleep
    | ActWakeDeepSleep
    | ActDenyShutdown
    | ActEnterShutdown
    | ActBootReset

  var holdSlot: Phase
  var oppSlot: Phase
  var winLease: WinPhase
  var shutdownConsent: bool
  var checkpointSaved: bool
  var recovered: RecoveryKind
  var power: PowerMode
  var polledHold: SleepHold
  var reqAccept: bool
  var reqExpired: bool
  var pollAttempts: int
  var lastAction: SleepAction

  pure def holdSleep(p: Phase): SleepHold =
    if (p == Idle) ShIdle else ShHoldWarmSram

  pure def oppSleep(p: Phase): SleepHold =
    match p {
      | Idle => ShIdle
      | Armed => ShDiscardable
      | Retry => ShHoldWarmSram
    }

  pure def winSleep(w: WinPhase): SleepHold =
    if (w == WinIdle) ShIdle else ShHoldWarmSram

  pure def joinHold(a: SleepHold, b: SleepHold): SleepHold =
    if (a == ShHoldWarmSram or b == ShHoldWarmSram) ShHoldWarmSram
    else if (a == ShDiscardable or b == ShDiscardable) ShDiscardable
    else ShIdle

  pure def aggregateHold(h: Phase, o: Phase, w: WinPhase): SleepHold =
    joinHold(joinHold(holdSleep(h), oppSleep(o)), winSleep(w))

  pure def hasPendingRetry(h: Phase, o: Phase, w: WinPhase): bool =
    h == Retry or o == Retry or w == WinPendingReap

  action setState(
    h: Phase, o: Phase, w: WinPhase, consent: bool, saved: bool,
    rec: RecoveryKind, pw: PowerMode, rAccept: bool, rExpired: bool, attempts: int, tag: SleepAction
  ): bool = all {
    holdSlot' = h,
    oppSlot' = o,
    winLease' = w,
    shutdownConsent' = consent,
    checkpointSaved' = saved,
    recovered' = rec,
    power' = pw,
    polledHold' = aggregateHold(h, o, w),
    reqAccept' = rAccept,
    reqExpired' = rExpired,
    pollAttempts' = attempts,
    lastAction' = tag,
  }

  action init = all {
    holdSlot' = Idle,
    oppSlot' = Idle,
    winLease' = WinIdle,
    shutdownConsent' = false,
    checkpointSaved' = false,
    recovered' = RecClean,
    power' = PwAwake,
    polledHold' = ShIdle,
    reqAccept' = false,
    reqExpired' = false,
    pollAttempts' = 0,
    lastAction' = ActInit,
  }

  action armHold(accept: bool): bool = all {
    power == PwAwake,
    setState(
      if (accept) Armed else Retry, oppSlot, winLease,
      shutdownConsent, checkpointSaved, recovered, PwAwake, accept, false, 1, ActArmHold
    ),
  }

  action completeHold = all {
    power == PwAwake,
    holdSlot == Armed,
    setState(Idle, oppSlot, winLease, shutdownConsent, checkpointSaved, recovered, PwAwake, false, false, 0, ActCompleteHold),
  }

  action armOpp(accept: bool): bool = all {
    power == PwAwake,
    setState(
      holdSlot, if (accept) Armed else Retry, winLease,
      shutdownConsent, checkpointSaved, recovered, PwAwake, accept, false, 1, ActArmOpp
    ),
  }

  action completeOpp = all {
    power == PwAwake,
    oppSlot == Armed,
    setState(holdSlot, Idle, winLease, shutdownConsent, checkpointSaved, recovered, PwAwake, false, false, 0, ActCompleteOpp),
  }

  action openWindow = all {
    power == PwAwake,
    winLease == WinIdle,
    setState(holdSlot, oppSlot, WinOpen, shutdownConsent, checkpointSaved, recovered, PwAwake, false, false, 1, ActOpenWindow),
  }

  action closeWindow(reapOk: bool): bool = all {
    power == PwAwake,
    winLease == WinOpen,
    setState(
      holdSlot, oppSlot, if (reapOk) WinIdle else WinPendingReap,
      shutdownConsent, checkpointSaved, recovered, PwAwake, reapOk, false, 1,
      if (reapOk) ActCloseWindowOk else ActCloseWindowBlocked
    ),
  }

  action setConsent(consent: bool): bool = all {
    power == PwAwake,
    setState(holdSlot, oppSlot, winLease, consent, checkpointSaved, recovered, PwAwake, consent, false, 0, ActSetConsent),
  }

  action pollVolatile(sinkAccept: bool, oppExpired: bool): bool = {
    val nextH = if (holdSlot == Retry and sinkAccept) Armed else holdSlot
    val nextO =
      if (oppSlot == Retry and oppExpired) Idle
      else if (oppSlot == Retry and sinkAccept) Armed
      else oppSlot
    val nextW = if (winLease == WinPendingReap and sinkAccept) WinIdle else winLease
    val attempts =
      (if (holdSlot == Retry) 1 else 0)
        + (if (oppSlot == Retry and not(oppExpired)) 1 else 0)
        + (if (winLease == WinPendingReap) 1 else 0)
    all {
      power == PwAwake,
      setState(nextH, nextO, nextW, shutdownConsent, checkpointSaved, recovered, PwAwake, sinkAccept, oppExpired, attempts, ActPollVolatile),
    }
  }

  action denyWarmSleep = all {
    power == PwAwake,
    hasPendingRetry(holdSlot, oppSlot, winLease),
    setState(holdSlot, oppSlot, winLease, shutdownConsent, checkpointSaved, recovered, PwAwake, false, false, 0, ActDenyWarmSleep),
  }

  action enterWarmSleep = all {
    power == PwAwake,
    not(hasPendingRetry(holdSlot, oppSlot, winLease)),
    setState(holdSlot, oppSlot, winLease, shutdownConsent, false, recovered, PwWarmSleep, false, false, 0, ActEnterWarmSleep),
  }

  action wakeWarmSleep = all {
    power == PwWarmSleep,
    setState(holdSlot, oppSlot, winLease, shutdownConsent, false, recovered, PwAwake, false, false, 0, ActWakeWarmSleep),
  }

  action denyDeepSleep = all {
    power == PwAwake,
    aggregateHold(holdSlot, oppSlot, winLease) == ShHoldWarmSram,
    setState(holdSlot, oppSlot, winLease, shutdownConsent, false, recovered, PwAwake, false, false, 0, ActDenyDeepSleep),
  }

  action enterDeepSleep = all {
    power == PwAwake,
    aggregateHold(holdSlot, oppSlot, winLease) != ShHoldWarmSram,
    setState(holdSlot, oppSlot, winLease, shutdownConsent, true, recovered, PwDeepSleep, false, false, 0, ActEnterDeepSleep),
  }

  action wakeDeepSleep = all {
    power == PwDeepSleep,
    checkpointSaved,
    setState(Idle, Idle, WinIdle, shutdownConsent, false, RecRetained, PwAwake, false, false, 0, ActWakeDeepSleep),
  }

  action denyShutdown = all {
    power == PwAwake,
    aggregateHold(holdSlot, oppSlot, winLease) == ShHoldWarmSram or not(shutdownConsent),
    setState(holdSlot, oppSlot, winLease, shutdownConsent, false, recovered, PwAwake, false, false, 0, ActDenyShutdown),
  }

  action enterShutdown = all {
    power == PwAwake,
    aggregateHold(holdSlot, oppSlot, winLease) != ShHoldWarmSram,
    shutdownConsent,
    setState(holdSlot, oppSlot, winLease, shutdownConsent, false, recovered, PwShutdown, false, false, 0, ActEnterShutdown),
  }

  action bootReset =
    setState(Idle, Idle, WinIdle, false, false, RecLost, PwAwake, false, false, 0, ActBootReset)

  action step = any {
    { nondet accept = oneOf(Set(true, false)); armHold(accept) },
    completeHold,
    { nondet accept = oneOf(Set(true, false)); armOpp(accept) },
    completeOpp,
    openWindow,
    { nondet accept = oneOf(Set(true, false)); closeWindow(accept) },
    { nondet consent = oneOf(Set(true, false)); setConsent(consent) },
    {
      nondet accept = oneOf(Set(true, false))
      nondet expired = oneOf(Set(true, false))
      pollVolatile(accept, expired)
    },
    denyWarmSleep,
    enterWarmSleep,
    wakeWarmSleep,
    denyDeepSleep,
    enterDeepSleep,
    wakeDeepSleep,
    denyShutdown,
    enterShutdown,
    bootReset,
  }

  val inv_lattice_exact = all {
    polledHold == aggregateHold(holdSlot, oppSlot, winLease),
    (polledHold == ShHoldWarmSram) == (holdSlot != Idle or winLease != WinIdle or oppSlot == Retry),
    (polledHold == ShDiscardable) == (holdSlot == Idle and winLease == WinIdle and oppSlot == Armed),
    (polledHold == ShIdle) == (holdSlot == Idle and winLease == WinIdle and oppSlot == Idle),
  }

  val inv_deep_sleep_preserves_mandatory =
    (power == PwDeepSleep or power == PwShutdown) implies
      (holdSlot == Idle and winLease == WinIdle and oppSlot != Retry)

  val inv_warm_sleep_no_unsubmitted_retry =
    (power == PwWarmSleep) implies not(hasPendingRetry(holdSlot, oppSlot, winLease))

  val inv_shutdown_requires_consent =
    (power == PwShutdown) implies shutdownConsent

  val inv_checkpoint_one_shot = all {
    checkpointSaved == (power == PwDeepSleep),
    (lastAction == ActWakeDeepSleep) implies (
      recovered == RecRetained and not(checkpointSaved) and polledHold == ShIdle
    ),
    (lastAction == ActBootReset) implies (
      recovered == RecLost and not(checkpointSaved) and polledHold == ShIdle
    ),
  }

  val inv_all = all {
    inv_lattice_exact,
    inv_deep_sleep_preserves_mandatory,
    inv_warm_sleep_no_unsubmitted_retry,
    inv_shutdown_requires_consent,
    inv_checkpoint_one_shot,
  }

  // Environmental fairness: whenever retries are pending while awake, the host eventually
  // runs `pollVolatile(sinkAccept=true, _)` (or resets), which MUST actually drain all retries!
  temporal fairRetryDrain = (
    always(eventually(
      not(hasPendingRetry(holdSlot, oppSlot, winLease))
      or (lastAction == ActPollVolatile and reqAccept)
      or lastAction == ActBootReset
    ))
  ) implies always(
    (power == PwAwake and hasPendingRetry(holdSlot, oppSlot, winLease)) implies
      eventually(not(hasPendingRetry(holdSlot, oppSlot, winLease)))
  )

  run fullCoverageWitness = init
    .then(armHold(false)).expect(polledHold == ShHoldWarmSram)
    // Rejected poll with an idle window MUST keep `holdSlot == Retry`!
    .then(pollVolatile(false, false)).expect(holdSlot == Retry and winLease == WinIdle and not(reqAccept))
    .then(denyWarmSleep)
    .then(denyDeepSleep)
    .then(denyShutdown)
    .then(pollVolatile(true, false)).expect(holdSlot == Armed and polledHold == ShHoldWarmSram)
    .then(enterWarmSleep).expect(power == PwWarmSleep)
    .then(wakeWarmSleep).expect(power == PwAwake and holdSlot == Armed)
    .then(completeHold).expect(polledHold == ShIdle)
    // Simultaneous mixed obligations: hold Retry + opp Retry + window PendingReap!
    .then(armHold(false))
    .then(armOpp(false))
    .then(openWindow).expect(winLease == WinOpen and polledHold == ShHoldWarmSram)
    .then(closeWindow(false)).expect(winLease == WinPendingReap and polledHold == ShHoldWarmSram)
    .then(pollVolatile(false, true)).expect(holdSlot == Retry and oppSlot == Idle and winLease == WinPendingReap)
    .then(denyDeepSleep)
    .then(pollVolatile(true, false)).expect(holdSlot == Armed and winLease == WinIdle and polledHold == ShHoldWarmSram)
    .then(completeHold).expect(polledHold == ShIdle)
    .then(openWindow).then(closeWindow(true)).expect(winLease == WinIdle)
    .then(armOpp(false)).expect(oppSlot == Retry and polledHold == ShHoldWarmSram)
    .then(pollVolatile(true, false)).expect(oppSlot == Armed and polledHold == ShDiscardable)
    .then(enterDeepSleep).expect(power == PwDeepSleep and checkpointSaved)
    .then(wakeDeepSleep).expect(power == PwAwake and oppSlot == Idle and recovered == RecRetained)
    .then(armOpp(true)).then(completeOpp).expect(polledHold == ShIdle)
    .then(denyShutdown)
    .then(setConsent(true))
    .then(enterShutdown).expect(power == PwShutdown)
    .then(bootReset).expect(power == PwAwake and recovered == RecLost and not(shutdownConsent))
}
