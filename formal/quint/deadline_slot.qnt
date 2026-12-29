// HYP-10: miser::timer::DeadlineSlot<K> specification.
// Models two independent slots sharing a push-only host timer queue:
// - `hold` (mandatory work): retries as `max(at, now)` until accepted, coalesces
//   earlier deadlines, and holds WarmSleep SRAM (`ShHoldWarmSram`) while occupied.
// - `opp` (slotted wake opportunity): retries only while `now <= at`, expires quietly
//   to `Idle` if `now > at` while rejected, and reports `ShDiscardable` once armed.
// Covers equal-deadline key supersession (`K1 -> K2` at `t = 2`), early/stale/duplicate
// callback fencing, cross-slot cancel isolation, and reset.
module deadline_slot {
  type Phase = Idle | Retry | Armed
  type SleepHold = ShIdle | ShDiscardable | ShHoldWarmSram
  type SlotState = { phase: Phase, at: int, key: int }

  type DeadlineAction =
    | ActInit
    | ActTick
    | ActArmHoldAccept
    | ActArmHoldReject
    | ActArmEarlierHoldAccept
    | ActArmEarlierHoldReject
    | ActArmEarlierHoldKeep
    | ActPollHoldAccept
    | ActPollHoldReject
    | ActFireHold
    | ActArmOppAccept
    | ActArmOppReject
    | ActSupersedeOppReject
    | ActPollOppAccept
    | ActPollOppReject
    | ActExpireOpp
    | ActFireOpp
    | ActEarlyFire
    | ActStaleKeyFire
    | ActDuplicateFire
    | ActCancelHold
    | ActCancelOpp
    | ActReset

  pure val MAX_TIME = 3
  pure val IDLE_SLOT: SlotState = { phase: Idle, at: 0, key: 0 }

  var now: int
  var hold: SlotState
  var opp: SlotState
  var reqAt: int
  var reqKey: int
  var reqAccept: bool
  var attemptedSlot: int
  var attemptedAt: int
  var attemptedKey: int
  var emittedSlot: int
  var emittedAt: int
  var emittedKey: int
  var firedSlot: int
  var firedKey: int
  var lastAction: DeadlineAction

  pure def maxInt(a: int, b: int): int = if (a >= b) a else b

  pure def holdSleep(s: SlotState): SleepHold =
    if (s.phase == Idle) ShIdle else ShHoldWarmSram

  pure def oppSleep(s: SlotState): SleepHold =
    match s.phase {
      | Idle => ShIdle
      | Armed => ShDiscardable
      | Retry => ShHoldWarmSram
    }

  action stepOut(
    nextNow: int, nextHold: SlotState, nextOpp: SlotState,
    rAt: int, rKey: int, rAccept: bool,
    aSlot: int, aAt: int, aKey: int,
    eSlot: int, eAt: int, eKey: int, fSlot: int, fKey: int, tag: DeadlineAction
  ): bool = all {
    now' = nextNow,
    hold' = nextHold,
    opp' = nextOpp,
    reqAt' = rAt,
    reqKey' = rKey,
    reqAccept' = rAccept,
    attemptedSlot' = aSlot,
    attemptedAt' = aAt,
    attemptedKey' = aKey,
    emittedSlot' = eSlot,
    emittedAt' = eAt,
    emittedKey' = eKey,
    firedSlot' = fSlot,
    firedKey' = fKey,
    lastAction' = tag,
  }

  action init = all {
    now' = 0,
    hold' = IDLE_SLOT,
    opp' = IDLE_SLOT,
    reqAt' = 0,
    reqKey' = 0,
    reqAccept' = false,
    attemptedSlot' = 0,
    attemptedAt' = 0,
    attemptedKey' = 0,
    emittedSlot' = 0,
    emittedAt' = 0,
    emittedKey' = 0,
    firedSlot' = 0,
    firedKey' = 0,
    lastAction' = ActInit,
  }

  action tick = all {
    now < MAX_TIME,
    stepOut(now + 1, hold, opp, 0, 0, false, 0, 0, 0, 0, 0, 0, 0, 0, ActTick),
  }

  action armHold(at: int, key: int, accept: bool): bool = {
    val target = maxInt(at, now)
    val sameArmed = hold.phase == Armed and hold.at == target and hold.key == key
    val nextHold =
      if (sameArmed or accept) { phase: Armed, at: target, key: key }
      else { phase: Retry, at: target, key: key }
    val attempt = not(sameArmed)
    val emit = attempt and accept
    val tag = if (accept) ActArmHoldAccept else ActArmHoldReject
    stepOut(
      now, nextHold, opp,
      at, key, accept,
      if (attempt) 1 else 0, if (attempt) target else 0, if (attempt) key else 0,
      if (emit) 1 else 0, if (emit) target else 0, if (emit) key else 0,
      0, 0, tag
    )
  }

  action armEarlierHold(at: int, key: int, accept: bool): bool = {
    val keepArmed = hold.phase == Armed and hold.key == key and hold.at > now and hold.at <= at
    val keepRetry = hold.phase == Retry and hold.at <= at
    val chosenAt = maxInt(if (keepRetry) hold.at else at, now)
    val chosenKey = if (keepRetry) hold.key else key
    val nextHold =
      if (keepArmed) hold
      else if (accept) { phase: Armed, at: chosenAt, key: chosenKey }
      else { phase: Retry, at: chosenAt, key: chosenKey }
    val attempt = not(keepArmed)
    val emit = attempt and accept
    val tag =
      if (keepArmed) ActArmEarlierHoldKeep
      else if (accept) ActArmEarlierHoldAccept
      else ActArmEarlierHoldReject
    stepOut(
      now, nextHold, opp,
      at, key, accept,
      if (attempt) 1 else 0, if (attempt) chosenAt else 0, if (attempt) chosenKey else 0,
      if (emit) 1 else 0, if (emit) chosenAt else 0, if (emit) chosenKey else 0,
      0, 0, tag
    )
  }

  action pollHold(accept: bool): bool = {
    val target = maxInt(hold.at, now)
    val nextHold = if (accept) { phase: Armed, at: target, key: hold.key } else hold
    all {
      hold.phase == Retry,
      stepOut(
        now, nextHold, opp,
        0, 0, accept,
        1, target, hold.key,
        if (accept) 1 else 0, if (accept) target else 0, if (accept) hold.key else 0,
        0, 0, if (accept) ActPollHoldAccept else ActPollHoldReject
      ),
    }
  }

  action fireHold = all {
    hold.phase == Armed,
    now >= hold.at,
    stepOut(now, IDLE_SLOT, opp, 0, hold.key, false, 0, 0, 0, 0, 0, 0, 1, hold.key, ActFireHold),
  }

  action armOpp(at: int, key: int, accept: bool): bool = {
    val superseding = opp.phase != Idle and opp.key != key and opp.at == at
    val sameArmed = opp.phase == Armed and opp.at == at and opp.key == key
    val nextOpp =
      if (sameArmed or accept) { phase: Armed, at: at, key: key }
      else { phase: Retry, at: at, key: key }
    val attempt = not(sameArmed)
    val emit = attempt and accept
    val tag =
      if (accept) ActArmOppAccept
      else if (superseding) ActSupersedeOppReject
      else ActArmOppReject
    all {
      at >= now,
      stepOut(
        now, hold, nextOpp,
        at, key, accept,
        if (attempt) 2 else 0, if (attempt) at else 0, if (attempt) key else 0,
        if (emit) 2 else 0, if (emit) at else 0, if (emit) key else 0,
        0, 0, tag
      ),
    }
  }

  action pollOpp(accept: bool): bool = all {
    opp.phase == Retry,
    if (now > opp.at)
      stepOut(now, hold, IDLE_SLOT, 0, 0, accept, 0, 0, 0, 0, 0, 0, 0, 0, ActExpireOpp)
    else
      stepOut(
        now, hold,
        if (accept) { phase: Armed, at: opp.at, key: opp.key } else opp,
        0, 0, accept,
        2, opp.at, opp.key,
        if (accept) 2 else 0, if (accept) opp.at else 0, if (accept) opp.key else 0,
        0, 0, if (accept) ActPollOppAccept else ActPollOppReject
      ),
  }

  action fireOpp = all {
    opp.phase == Armed,
    now >= opp.at,
    stepOut(now, hold, IDLE_SLOT, 0, opp.key, false, 0, 0, 0, 0, 0, 0, 2, opp.key, ActFireOpp),
  }

  action earlyFire = all {
    (hold.phase == Armed and now < hold.at) or (opp.phase == Armed and now < opp.at),
    stepOut(now, hold, opp, 0, 0, false, 0, 0, 0, 0, 0, 0, 0, 0, ActEarlyFire),
  }

  action staleKeyFire(probeKey: int): bool = all {
    (hold.phase == Armed and hold.key != probeKey)
      or hold.phase == Retry
      or (opp.phase == Armed and opp.key != probeKey)
      or opp.phase == Retry,
    stepOut(now, hold, opp, 0, probeKey, false, 0, 0, 0, 0, 0, 0, 0, 0, ActStaleKeyFire),
  }

  action duplicateFire = all {
    hold.phase == Idle or opp.phase == Idle,
    stepOut(now, hold, opp, 0, 0, false, 0, 0, 0, 0, 0, 0, 0, 0, ActDuplicateFire),
  }

  action cancelHold = stepOut(now, IDLE_SLOT, opp, 0, 0, false, 0, 0, 0, 0, 0, 0, 0, 0, ActCancelHold)
  action cancelOpp = stepOut(now, hold, IDLE_SLOT, 0, 0, false, 0, 0, 0, 0, 0, 0, 0, 0, ActCancelOpp)
  action resetAll = stepOut(now, IDLE_SLOT, IDLE_SLOT, 0, 0, false, 0, 0, 0, 0, 0, 0, 0, 0, ActReset)

  action step = any {
    tick,
    {
      nondet at = oneOf(Set(1, 2, 3))
      nondet key = oneOf(Set(1, 2))
      nondet accept = oneOf(Set(true, false))
      armHold(at, key, accept)
    },
    {
      nondet at = oneOf(Set(1, 2, 3))
      nondet key = oneOf(Set(1, 2))
      nondet accept = oneOf(Set(true, false))
      armEarlierHold(at, key, accept)
    },
    {
      nondet accept = oneOf(Set(true, false))
      pollHold(accept)
    },
    fireHold,
    {
      nondet at = oneOf(Set(1, 2, 3))
      nondet key = oneOf(Set(1, 2))
      nondet accept = oneOf(Set(true, false))
      armOpp(at, key, accept)
    },
    {
      nondet accept = oneOf(Set(true, false))
      pollOpp(accept)
    },
    fireOpp,
    earlyFire,
    {
      nondet key = oneOf(Set(1, 2))
      staleKeyFire(key)
    },
    duplicateFire,
    cancelHold,
    cancelOpp,
    resetAll,
  }

  val inv_domain = all {
    0 <= now and now <= MAX_TIME,
    (hold.phase == Idle) == (hold.at == 0 and hold.key == 0),
    (opp.phase == Idle) == (opp.at == 0 and opp.key == 0),
    hold.phase != Idle implies Set(1, 2).contains(hold.key),
    opp.phase != Idle implies Set(1, 2).contains(opp.key),
  }

  val inv_fire_iff_due_armed = all {
    (firedSlot != 0) == (lastAction == ActFireHold or lastAction == ActFireOpp),
    (firedSlot == 1) implies (hold.phase == Idle and Set(1, 2).contains(firedKey)),
    (firedSlot == 2) implies (opp.phase == Idle and Set(1, 2).contains(firedKey)),
    (firedSlot == 0) == (firedKey == 0),
  }

  val inv_fenced_callbacks_quiet =
    Set(ActEarlyFire, ActStaleKeyFire, ActDuplicateFire).contains(lastAction) implies
      (firedSlot == 0 and emittedSlot == 0)

  val inv_no_late_opp_emission =
    (emittedSlot == 2) implies (emittedAt >= now and opp.phase == Armed and opp.at == emittedAt)

  val inv_hold_emission_clamped =
    (emittedSlot == 1) implies (emittedAt >= now and hold.phase == Armed and hold.at == emittedAt)

  val inv_expired_opp_clears =
    (lastAction == ActExpireOpp) implies (opp == IDLE_SLOT and emittedSlot == 0 and firedSlot == 0)

  val inv_supersede_invalidates_old_armed =
    (lastAction == ActSupersedeOppReject) implies (opp.phase == Retry and emittedSlot == 0)

  val inv_sleep_hold_mapping = all {
    (holdSleep(hold) == ShHoldWarmSram) == (hold.phase != Idle),
    (oppSleep(opp) == ShIdle) == (opp.phase == Idle),
    (oppSleep(opp) == ShDiscardable) == (opp.phase == Armed),
    (oppSleep(opp) == ShHoldWarmSram) == (opp.phase == Retry),
  }

  val inv_all = all {
    inv_domain,
    inv_fire_iff_due_armed,
    inv_fenced_callbacks_quiet,
    inv_no_late_opp_emission,
    inv_hold_emission_clamped,
    inv_expired_opp_clears,
    inv_supersede_invalidates_old_armed,
    inv_sleep_hold_mapping,
  }

  // Once callers stop overwriting `hold` with fresh arm requests, fair polling,
  // clock progress (entering and leaving `ActTick`), and due firing resolve `hold` to `Idle`.
  temporal fairHoldResolution = (
    eventually(always(not(Set(
      ActArmHoldAccept, ActArmHoldReject, ActArmEarlierHoldAccept, ActArmEarlierHoldReject
    ).contains(lastAction)))) and
    always(eventually(hold.phase != Retry or lastAction == ActPollHoldAccept or lastAction == ActCancelHold or lastAction == ActReset)) and
    always(eventually(now >= MAX_TIME or lastAction == ActTick)) and
    always(eventually(now >= MAX_TIME or lastAction != ActTick)) and
    always(eventually(not(hold.phase == Armed and now >= hold.at) or lastAction == ActFireHold or lastAction == ActCancelHold or lastAction == ActReset))
  ) implies eventually(always(hold.phase == Idle))

  run fullCoverageWitness = init
    .then(duplicateFire)
    .then(armOpp(1, 1, false))
    .expect(lastAction == ActArmOppReject and opp.phase == Retry and opp.at == 1)
    .then(armHold(3, 1, false))
    .then(pollHold(false))
    .then(armEarlierHold(2, 1, false))
    .expect(hold.phase == Retry and hold.at == 2)
    .then(armEarlierHold(3, 2, true))
    .expect(hold.phase == Armed and hold.at == 2 and hold.key == 1 and emittedAt == 2)
    .then(armEarlierHold(3, 1, false))
    .expect(lastAction == ActArmEarlierHoldKeep and hold.at == 2)
    .then(earlyFire)
    .then(staleKeyFire(2))
    .then(tick).then(tick)
    .then(pollOpp(true))
    .expect(lastAction == ActExpireOpp and opp.phase == Idle and emittedSlot == 0)
    .then(fireHold).expect(firedSlot == 1 and firedKey == 1 and hold.phase == Idle)
    .then(armOpp(2, 1, true))
    .expect(opp.phase == Armed and opp.key == 1 and oppSleep(opp) == ShDiscardable)
    .then(armOpp(2, 2, false))
    .expect(lastAction == ActSupersedeOppReject and opp.phase == Retry and opp.key == 2)
    .then(pollOpp(false))
    .then(pollOpp(true))
    .expect(opp.phase == Armed and opp.key == 2)
    .then(fireOpp).expect(firedSlot == 2 and firedKey == 2 and opp.phase == Idle)
    .then(armHold(2, 2, false))
    .then(tick)
    .then(pollHold(true)).expect(hold.phase == Armed and hold.at == 3 and emittedAt == 3)
    .then(cancelHold).expect(hold.phase == Idle)
    .then(armOpp(3, 1, true))
    .then(cancelOpp).expect(opp.phase == Idle)
    .then(armHold(3, 1, true)).expect(hold.phase == Armed)
    .then(resetAll).expect(hold.phase == Idle and opp.phase == Idle)
}
