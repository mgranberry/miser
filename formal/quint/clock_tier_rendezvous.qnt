// HYP-11: miser::rtc_margin::RetainedSlotSchedule & miser::clocks::ClockQualityTier specification.
// Proves:
// - Multi-miss deep-sleep slot advance lands on the first usable future slot with
//   `open_rx >= now`, `open_rx <= center <= close_rx`, `close_rx - open_rx == 2 * guard <= 2 * MAX_GUARD_MS`.
// - Drift exceeding `MAX_GUARD_MS` or lost clock continuity (`Clock::Unknown` / epoch mismatch)
//   fails closed to `SchedExpired` (forcing discovery/anchor resync instead of unbounded RX listen).
// - Clock-tier phase-pull dominance (`Xtal32k > CalibratedRc > UncalibratedRc > Unknown`) ignores
//   lower/unknown tiers, averages equal tiers, pulls full error on strictly higher tiers clamped to
//   `±MAX_STEP_MS`, and structurally marks `SrcPeerCoasting` (never `SrcAuthoritative`).
module clock_tier_rendezvous {
  type ClockTier = TierUnknown | TierUncalRc | TierCalRc | TierXtal32k
  type PhaseSrc = SrcAuthoritative | SrcPeerCoasting
  type SchedState = SchedLocked | SchedExpired

  type RendezvousAction =
    | ActInit
    | ActWakeAdvanceOk
    | ActWakeGuardExceeded
    | ActWakeClockLost
    | ActPeerPullIgnoredLower
    | ActPeerPullEqualAvg
    | ActPeerPullHigherFull
    | ActAnchorResync

  pure val PERIOD_MS = 1000
  pure val JITTER_FLOOR_MS = 5
  pure val MAX_GUARD_MS = 50
  pure val MAX_STEP_MS = 15
  pure val PPM_SCALE = 1000000
  pure val MAX_TIME = 10000
  pure val MAX_PULLS = 2
  pure val MAX_EPOCH = 2

  var now: int
  var epochId: int
  var phaseMs: int
  var lastSyncMs: int
  var localTier: ClockTier
  var peerPpm: int
  var phaseSource: PhaseSrc
  var residualPhaseErrMs: int
  var schedState: SchedState
  var pulls: int
  var lastOpenRx: int
  var lastCenter: int
  var lastCloseRx: int
  var lastGuard: int
  var lastSlotsAdvanced: int
  var lastStepMs: int
  var lastAction: RendezvousAction

  pure def tierRank(t: ClockTier): int =
    match t {
      | TierUnknown => 0
      | TierUncalRc => 1
      | TierCalRc => 2
      | TierXtal32k => 3
    }

  pure def tierPpm(t: ClockTier): int =
    match t {
      | TierUnknown => 70000
      | TierUncalRc => 70000
      | TierCalRc => 5000
      | TierXtal32k => 50
    }

  pure def ceilDiv(n: int, d: int): int =
    if (n <= 0) 0 else ((n - 1) / d) + 1

  pure def pairwiseGuardForTier(elapsed: int, t: ClockTier): int =
    match t {
      | TierXtal32k => ceilDiv(elapsed * 5050, PPM_SCALE) + JITTER_FLOOR_MS
      | TierCalRc => ceilDiv(elapsed * 10000, PPM_SCALE) + JITTER_FLOOR_MS
      | TierUncalRc => ceilDiv(elapsed * 75000, PPM_SCALE) + JITTER_FLOOR_MS
      | TierUnknown => ceilDiv(elapsed * 75000, PPM_SCALE) + JITTER_FLOOR_MS
    }

  pure def clampInt(v: int, lo: int, hi: int): int =
    if (v < lo) lo else if (v > hi) hi else v

  pure def absInt(v: int): int =
    if (v < 0) -v else v

  pure def signedPhaseErr(peerSlot: int, phase: int): int =
    if (peerSlot >= phase) {
      val rem = (peerSlot - phase) % PERIOD_MS
      if (rem <= PERIOD_MS / 2) rem else -(PERIOD_MS - rem)
    } else {
      val rem = (phase - peerSlot) % PERIOD_MS
      if (rem <= PERIOD_MS / 2) -rem else (PERIOD_MS - rem)
    }

  action init = all {
    now' = 1000,
    epochId' = 1,
    phaseMs' = 1000,
    lastSyncMs' = 1000,
    localTier' = TierCalRc,
    peerPpm' = 5000,
    phaseSource' = SrcAuthoritative,
    residualPhaseErrMs' = 0,
    schedState' = SchedLocked,
    pulls' = 0,
    lastOpenRx' = 995,
    lastCenter' = 1000,
    lastCloseRx' = 1005,
    lastGuard' = 5,
    lastSlotsAdvanced' = 0,
    lastStepMs' = 0,
    lastAction' = ActInit,
  }

  // Deep-sleep wake with continuous clock where widened guard stays within MAX_GUARD_MS.
  // Nondeterministically selects the exact first usable slot `k` (checked by minimality:
  // `k - 1` is unusable and `k` is usable) without nested division in SMT.
  action wakeAdvanceOk(sleepMs: int, k: int): bool = {
    val nextNow = now + sleepMs
    val center = phaseMs + k * PERIOD_MS
    val guard = pairwiseGuardForTier(center - lastSyncMs, localTier) + residualPhaseErrMs
    val prevCenter = phaseMs + (k - 1) * PERIOD_MS
    val prevGuard = pairwiseGuardForTier(prevCenter - lastSyncMs, localTier) + residualPhaseErrMs
    all {
      schedState == SchedLocked,
      localTier != TierUnknown,
      k >= 1,
      nextNow <= MAX_TIME,
      guard <= MAX_GUARD_MS,
      center - guard >= nextNow,
      prevCenter - prevGuard < nextNow,
      now' = nextNow,
      epochId' = epochId,
      phaseMs' = phaseMs,
      lastSyncMs' = lastSyncMs,
      localTier' = localTier,
      peerPpm' = peerPpm,
      phaseSource' = phaseSource,
      residualPhaseErrMs' = residualPhaseErrMs,
      schedState' = SchedLocked,
      pulls' = pulls,
      lastOpenRx' = center - guard,
      lastCenter' = center,
      lastCloseRx' = center + guard,
      lastGuard' = guard,
      lastSlotsAdvanced' = k,
      lastStepMs' = 0,
      lastAction' = ActWakeAdvanceOk,
    }
  }

  // Deep-sleep wake where accumulated drift exceeds MAX_GUARD_MS -> fails closed.
  action wakeGuardExceeded(sleepMs: int): bool = {
    val nextNow = now + sleepMs
    val elapsedNow = nextNow - lastSyncMs
    val guardNow = pairwiseGuardForTier(elapsedNow, localTier) + residualPhaseErrMs
    all {
      schedState == SchedLocked,
      nextNow <= MAX_TIME,
      guardNow > MAX_GUARD_MS,
      now' = nextNow,
      epochId' = epochId,
      phaseMs' = phaseMs,
      lastSyncMs' = lastSyncMs,
      localTier' = localTier,
      peerPpm' = peerPpm,
      residualPhaseErrMs' = residualPhaseErrMs,
      phaseSource' = phaseSource,
      schedState' = SchedExpired,
      pulls' = pulls,
      lastOpenRx' = 0,
      lastCenter' = 0,
      lastCloseRx' = 0,
      lastGuard' = 0,
      lastSlotsAdvanced' = 0,
      lastStepMs' = 0,
      lastAction' = ActWakeGuardExceeded,
    }
  }

  // Wake with Clock::Unknown or epoch discontinuity -> fails closed.
  action wakeClockLost = all {
    schedState == SchedLocked,
    epochId < MAX_EPOCH,
    now + 500 <= MAX_TIME,
    now' = now + 500,
    epochId' = epochId + 1,
    phaseMs' = phaseMs,
    lastSyncMs' = lastSyncMs,
    localTier' = localTier,
    peerPpm' = peerPpm,
    phaseSource' = phaseSource,
    residualPhaseErrMs' = residualPhaseErrMs,
    schedState' = SchedExpired,
    pulls' = pulls,
    lastOpenRx' = 0,
    lastCenter' = 0,
    lastCloseRx' = 0,
    lastGuard' = 0,
    lastSlotsAdvanced' = 0,
    lastStepMs' = 0,
    lastAction' = ActWakeClockLost,
  }

  // Peer sample from a strictly lower or unknown clock tier is ignored with zero mutation.
  action peerPullIgnoredLower(peerTier: ClockTier): bool = all {
    schedState == SchedLocked,
    peerTier == TierUnknown or tierRank(peerTier) < tierRank(localTier),
    now' = now,
    epochId' = epochId,
    phaseMs' = phaseMs,
    lastSyncMs' = lastSyncMs,
    localTier' = localTier,
    peerPpm' = peerPpm,
    phaseSource' = phaseSource,
    residualPhaseErrMs' = residualPhaseErrMs,
    schedState' = schedState,
    pulls' = pulls,
    lastOpenRx' = lastOpenRx,
    lastCenter' = lastCenter,
    lastCloseRx' = lastCloseRx,
    lastGuard' = lastGuard,
    lastSlotsAdvanced' = lastSlotsAdvanced,
    lastStepMs' = 0,
    lastAction' = ActPeerPullIgnoredLower,
  }

  // Peer sample from equal tier averages half the signed error clamped to ±MAX_STEP_MS
  // without resetting `lastSyncMs` (peer trims never collapse the coasting drift horizon).
  action peerPullEqualAvg(offsetMs: int): bool = {
    val peerSlot = now + offsetMs
    val rawErr = signedPhaseErr(peerSlot, phaseMs)
    val target = rawErr / 2
    val step = clampInt(target, -MAX_STEP_MS, MAX_STEP_MS)
    val residual = absInt(target - step)
    all {
      schedState == SchedLocked,
      localTier != TierUnknown,
      pulls < MAX_PULLS,
      now' = now,
      epochId' = epochId,
      phaseMs' = phaseMs + step,
      lastSyncMs' = lastSyncMs,
      localTier' = localTier,
      peerPpm' = peerPpm,
      phaseSource' = SrcPeerCoasting,
      residualPhaseErrMs' = residual,
      schedState' = SchedLocked,
      pulls' = pulls + 1,
      lastOpenRx' = lastOpenRx,
      lastCenter' = lastCenter,
      lastCloseRx' = lastCloseRx,
      lastGuard' = lastGuard,
      lastSlotsAdvanced' = lastSlotsAdvanced,
      lastStepMs' = step,
      lastAction' = ActPeerPullEqualAvg,
    }
  }

  // Peer sample from strictly higher tier pulls full signed error clamped to ±MAX_STEP_MS
  // without resetting `lastSyncMs`.
  action peerPullHigherFull(peerTier: ClockTier, offsetMs: int): bool = {
    val peerSlot = now + offsetMs
    val rawErr = signedPhaseErr(peerSlot, phaseMs)
    val step = clampInt(rawErr, -MAX_STEP_MS, MAX_STEP_MS)
    val residual = absInt(rawErr - step)
    all {
      schedState == SchedLocked,
      localTier != TierUnknown,
      tierRank(peerTier) > tierRank(localTier),
      pulls < MAX_PULLS,
      now' = now,
      epochId' = epochId,
      phaseMs' = phaseMs + step,
      lastSyncMs' = lastSyncMs,
      localTier' = localTier,
      peerPpm' = peerPpm,
      phaseSource' = SrcPeerCoasting,
      residualPhaseErrMs' = residual,
      schedState' = SchedLocked,
      pulls' = pulls + 1,
      lastOpenRx' = lastOpenRx,
      lastCenter' = lastCenter,
      lastCloseRx' = lastCloseRx,
      lastGuard' = lastGuard,
      lastSlotsAdvanced' = lastSlotsAdvanced,
      lastStepMs' = step,
      lastAction' = ActPeerPullHigherFull,
    }
  }

  // Authoritative anchor resync restores lock and switches local clock tier if promoted.
  action anchorResync(nextTier: ClockTier): bool = all {
    nextTier != TierUnknown,
    now' = now,
    epochId' = epochId,
    phaseMs' = now,
    lastSyncMs' = now,
    localTier' = nextTier,
    peerPpm' = peerPpm,
    residualPhaseErrMs' = 0,
    phaseSource' = SrcAuthoritative,
    schedState' = SchedLocked,
    pulls' = pulls,
    lastOpenRx' = now - JITTER_FLOOR_MS,
    lastCenter' = now,
    lastCloseRx' = now + JITTER_FLOOR_MS,
    lastGuard' = JITTER_FLOOR_MS,
    lastSlotsAdvanced' = 0,
    lastStepMs' = 0,
    lastAction' = ActAnchorResync,
  }

  action step = any {
    {
      nondet sleepMs = oneOf(Set(1000, 3000, 5000))
      nondet k = oneOf(Set(1, 2, 3, 4, 5, 6))
      wakeAdvanceOk(sleepMs, k)
    },
    {
      nondet sleepMs = oneOf(Set(1000, 3000, 5000))
      wakeGuardExceeded(sleepMs)
    },
    wakeClockLost,
    {
      nondet peerTier = oneOf(Set(TierUnknown, TierUncalRc, TierCalRc))
      peerPullIgnoredLower(peerTier)
    },
    {
      nondet offsetMs = oneOf(Set(-24, 24))
      peerPullEqualAvg(offsetMs)
    },
    {
      nondet peerTier = oneOf(Set(TierCalRc, TierXtal32k))
      nondet offsetMs = oneOf(Set(-24, 24))
      peerPullHigherFull(peerTier, offsetMs)
    },
    {
      nondet nextTier = oneOf(Set(TierCalRc, TierXtal32k))
      anchorResync(nextTier)
    },
  }

  val inv_window_bounds =
    (schedState == SchedLocked) implies all {
      lastOpenRx <= lastCenter,
      lastCenter <= lastCloseRx,
      lastCloseRx - lastOpenRx == 2 * lastGuard,
      lastGuard <= MAX_GUARD_MS,
    }

  val inv_monotonic_advance = all {
    lastSlotsAdvanced >= 0,
    (lastAction == ActWakeAdvanceOk) implies all {
      lastOpenRx >= now,
      lastCenter == phaseMs + lastSlotsAdvanced * PERIOD_MS,
    },
  }

  val inv_fail_closed_on_expiry =
    (lastAction == ActWakeGuardExceeded or lastAction == ActWakeClockLost)
      implies (schedState == SchedExpired)

  val inv_peer_pull_bounded_and_coasting =
    (lastAction == ActPeerPullEqualAvg or lastAction == ActPeerPullHigherFull)
      implies all {
        phaseSource == SrcPeerCoasting,
        lastStepMs >= -MAX_STEP_MS,
        lastStepMs <= MAX_STEP_MS,
      }

  val inv_lower_tier_never_pulls =
    (lastAction == ActPeerPullIgnoredLower) implies (lastStepMs == 0)

  val inv_monotonic_sync =
    lastSyncMs <= now

  val inv_residual_guard_retention = all {
    residualPhaseErrMs >= 0,
    (lastAction == ActWakeAdvanceOk) implies (lastGuard >= JITTER_FLOOR_MS + residualPhaseErrMs),
    (lastAction == ActAnchorResync) implies (residualPhaseErrMs == 0),
  }

  val inv_all = all {
    inv_window_bounds,
    inv_monotonic_advance,
    inv_fail_closed_on_expiry,
    inv_peer_pull_bounded_and_coasting,
    inv_lower_tier_never_pulls,
    inv_monotonic_sync,
    inv_residual_guard_retention,
  }

  temporal fairRecovery = (
    always(eventually(schedState == SchedLocked or lastAction == ActAnchorResync))
  ) implies always(schedState == SchedExpired implies eventually(schedState == SchedLocked))

  run fullCoverageWitness = init
    // 1. Multi-miss deep sleep advance (3000 ms -> skips 4 missed slots, guard widens within cap)
    .then(wakeAdvanceOk(3000, 4))
    .expect(schedState == SchedLocked and lastSlotsAdvanced == 4 and lastOpenRx >= now and lastGuard <= MAX_GUARD_MS)
    // 2. Lower-tier peer sample ignored without mutation
    .then(peerPullIgnoredLower(TierUncalRc))
    .expect(lastStepMs == 0 and phaseSource == SrcAuthoritative)
    // 3. Equal-tier peer sample averages half the error (+24 / 2 = +12) and sets PeerCoasting
    .then(peerPullEqualAvg(24))
    .expect(lastStepMs == 12 and phaseSource == SrcPeerCoasting)
    // 4. Higher-tier peer sample pulls full error clamped to -MAX_STEP_MS (-15)
    .then(peerPullHigherFull(TierXtal32k, -24))
    .expect(lastStepMs == -15 and residualPhaseErrMs == 21 and phaseSource == SrcPeerCoasting)
    // 5. Long sleep exceeds guard budget -> fails closed to SchedExpired
    .then(wakeGuardExceeded(5000))
    .expect(schedState == SchedExpired)
    // 6. Authoritative anchor resync restores lock and promotes to TierXtal32k
    .then(anchorResync(TierXtal32k))
    .expect(schedState == SchedLocked and localTier == TierXtal32k and phaseSource == SrcAuthoritative)
    // 7. Clock discontinuity fails closed to SchedExpired
    .then(wakeClockLost)
    .expect(schedState == SchedExpired)
    // 8. Final anchor recovery
    .then(anchorResync(TierCalRc))
    .expect(schedState == SchedLocked and phaseSource == SrcAuthoritative)
}
