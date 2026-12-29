// HYP-11: miser::rtc_margin::RetainedSlotSchedule & miser::clocks::ClockQualityTier specification.
// Proves:
// - Multi-miss deep-sleep slot advance lands on the first usable future slot with
//   `open_rx >= now`, `open_rx <= center <= close_rx`, `close_rx - open_rx == 2 * guard <= 2 * MAX_GUARD_MS`,
//   and `center == nextSlotMs(phaseMs, slotsAdvanced, ppmTrim, localTier)`.
// - Every modeled wake has exactly one enabled outcome (`wakeAdvanceEnabled` XOR `wakeExpiredEnabled`)
//   and a unique first eligible future slot (`inv_wake_outcome_partition`).
// - Drift exceeding `MAX_GUARD_MS` at the first eligible future center or lost clock continuity
//   (`Clock::Unknown` / epoch mismatch) fails closed to `SchedExpired`.
// - Clock-tier phase-pull dominance (`Xtal32k > CalibratedRc > UncalibratedRc > Unknown`) ignores
//   lower/unknown tiers, averages equal tiers, pulls full error on strictly higher tiers clamped to
//   `±MAX_STEP_MS`, enforces monotonic `lastObsLocalMs` across equal-tier, higher-tier, and anchor
//   observations, and structurally marks `SrcPeerCoasting` (never `SrcAuthoritative`).
// - Authoritative anchor sync (`observe_anchor_sync`) and consecutive same-peer higher-tier chirps
//   learn bounded integer `ppmTrim` (`±tierMaxPpm(localTier)`) with phase rebasing on trim change
//   and missed-period aliasing rejection (`maxDrift < PERIOD_MS / 4`).
module clock_tier_rendezvous {
  type ClockTier = TierUnknown | TierUncalRc | TierCalRc | TierXtal32k
  type PhaseSrc = SrcAuthoritative | SrcPeerCoasting
  type SchedState = SchedLocked | SchedExpired
  type FreqRefKind = RefNone | RefAnchor | RefHigherPeer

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
  pure val MIN_FREQ_EST_DT_MS = 1000
  pure val MAX_TIME = 10000
  pure val MAX_PULLS = 3
  pure val MAX_LOCKED_SYNCS = 2
  pure val MAX_EPOCH = 2

  var now: int
  var epochId: int
  var phaseMs: int
  var lastSyncMs: int
  var localTier: ClockTier
  var peerPpm: int
  var phaseSource: PhaseSrc
  var residualPhaseErrMs: int
  var ppmTrim: int
  var ppmTrimSet: bool
  var freqRefKind: FreqRefKind
  var freqRefPeerId: int
  var freqRefLocalMs: int
  var freqRefAnchorMs: int
  var lastObsLocalMs: int
  var lastObsSet: bool
  var clockLost: bool
  var schedState: SchedState
  var pulls: int
  var lockedSyncs: int
  var lastAnchorTsMs: int
  var lastPeerId: int
  var lastPeerOffsetMs: int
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

  pure def tierMaxPpm(t: ClockTier): int =
    match t {
      | TierUnknown => 0
      | TierUncalRc => 70000
      | TierCalRc => 5000
      | TierXtal32k => 50
    }

  pure def ceilDiv(n: int, d: int): int =
    if (n <= 0) 0 else ((n - 1) / d) + 1

  pure def clampInt(v: int, lo: int, hi: int): int =
    if (v < lo) lo else if (v > hi) hi else v

  pure def absInt(v: int): int =
    if (v < 0) -v else v

  pure def effectiveSlotPpmTrim(trim: int, trimSet: bool, t: ClockTier): int =
    if (not(trimSet) or t != TierCalRc) 0
    else clampInt(trim, -tierMaxPpm(t), tierMaxPpm(t))

  pure def mulSmallK(k: int, x: int): int =
    if (k <= 0) 0
    else if (k == 1) x
    else if (k == 2) 2 * x
    else if (k == 3) 3 * x
    else if (k == 4) 4 * x
    else if (k == 5) 5 * x
    else if (k == 6) 6 * x
    else if (k == 7) 7 * x
    else if (k == 8) 8 * x
    else if (k == 9) 9 * x
    else if (k == 10) 10 * x
    else if (k == 11) 11 * x
    else 0

  pure def divBySmallPeriods(num: int, periods: int): int =
    if (periods == 1) num
    else if (periods == 2) num / 2
    else if (periods == 3) num / 3
    else if (periods == 4) num / 4
    else if (periods == 5) num / 5
    else if (periods == 6) num / 6
    else if (periods == 7) num / 7
    else if (periods == 8) num / 8
    else if (periods == 9) num / 9
    else 0

  pure def nextSlotMs(phase: int, k: int, trim: int, trimSet: bool, t: ClockTier): int = {
    val effTrim = effectiveSlotPpmTrim(trim, trimSet, t)
    val nominalMs = k * PERIOD_MS
    if (effTrim == 0 or k <= 0) phase + nominalMs
    else {
      val delta = mulSmallK(k, absInt(effTrim)) / 1000
      if (effTrim > 0) phase + nominalMs + delta
      else if (nominalMs >= delta) phase + nominalMs - delta
      else phase
    }
  }

  pure def pairwiseGuardForTier(elapsed: int, t: ClockTier): int =
    match t {
      | TierXtal32k => ceilDiv(elapsed * 5050, PPM_SCALE) + JITTER_FLOOR_MS
      | TierCalRc => ceilDiv(elapsed * 10000, PPM_SCALE) + JITTER_FLOOR_MS
      | TierUncalRc => ceilDiv(elapsed * 75000, PPM_SCALE) + JITTER_FLOOR_MS
      | TierUnknown => ceilDiv(elapsed * 75000, PPM_SCALE) + JITTER_FLOOR_MS
    }

  pure def guardAtCenter(center: int, syncMs: int, t: ClockTier, residual: int): int =
    pairwiseGuardForTier(if (center > syncMs) center - syncMs else 0, t) + residual

  pure def isFirstEligibleSlot(
    phase: int,
    syncMs: int,
    t: ClockTier,
    residual: int,
    trim: int,
    trimSet: bool,
    nextNow: int,
    k: int
  ): bool = {
    val center = nextSlotMs(phase, k, trim, trimSet, t)
    val guard = guardAtCenter(center, syncMs, t, residual)
    val prevCenter = nextSlotMs(phase, k - 1, trim, trimSet, t)
    val prevGuard = guardAtCenter(prevCenter, syncMs, t, residual)
    all {
      k >= 1,
      center - guard >= nextNow,
      prevCenter - prevGuard < nextNow,
    }
  }

  pure def wakeAdvanceEnabled(
    phase: int,
    syncMs: int,
    t: ClockTier,
    residual: int,
    trim: int,
    trimSet: bool,
    nextNow: int,
    k: int
  ): bool = {
    val center = nextSlotMs(phase, k, trim, trimSet, t)
    val guard = guardAtCenter(center, syncMs, t, residual)
    isFirstEligibleSlot(phase, syncMs, t, residual, trim, trimSet, nextNow, k)
      and guard <= MAX_GUARD_MS
  }

  pure def wakeExpiredEnabled(
    phase: int,
    syncMs: int,
    t: ClockTier,
    residual: int,
    trim: int,
    trimSet: bool,
    nextNow: int,
    k: int
  ): bool = {
    val center = nextSlotMs(phase, k, trim, trimSet, t)
    val guard = guardAtCenter(center, syncMs, t, residual)
    isFirstEligibleSlot(phase, syncMs, t, residual, trim, trimSet, nextNow, k)
      and guard > MAX_GUARD_MS
  }

  // Exact integer `floor((diff * 1_000_000) / dtAnchor)` for the modeled anchor skew values
  // (matches Rust `signed_ppm_clamped` bit-for-bit without non-linear SMT division).
  pure def signedPpmAnchor(dtLocal: int, dtAnchor: int, maxPpm: int): int =
    if (dtAnchor <= 0 or maxPpm <= 0 or dtLocal == dtAnchor) 0
    else {
      val rawMag =
        if (dtLocal - dtAnchor == 6) {
          if (dtAnchor == 994) 6036
          else if (dtAnchor == 1994) 3009
          else if (dtAnchor == 2994) 2004
          else if (dtAnchor == 3994) 1502
          else if (dtAnchor == 4994) 1201
          else if (dtAnchor == 5994) 1001
          else if (dtAnchor == 6994) 857
          else if (dtAnchor == 7994) 750
          else if (dtAnchor == 8994) 667
          else 0
        } else 0
      val mag = clampInt(rawMag, 0, maxPpm)
      if (dtLocal >= dtAnchor) mag else -mag
    }

  pure def signedPpmPeer(errAbs: int, pos: bool, periods: int, maxPpm: int): int =
    if (periods <= 0 or maxPpm <= 0 or errAbs == 0) 0
    else {
      val mag = clampInt(divBySmallPeriods(errAbs * 1000, periods), 0, maxPpm)
      if (pos) mag else -mag
    }

  pure def nextTrimEma(curTrim: int, curSet: bool, sample: int, maxPpm: int): int = {
    val clamped = clampInt(sample, -maxPpm, maxPpm)
    if (not(curSet)) clamped
    else {
      val raw = curTrim * 3 + clamped
      val blended = if (raw >= 0) raw / 4 else -((-raw) / 4)
      clampInt(blended, -maxPpm, maxPpm)
    }
  }

  // Nearest-slot innovation on the active trimmed lattice (matches Rust nearest_slot_innovation).
  pure def nearestTrimmedSlot(phase: int, target: int, trim: int, trimSet: bool, t: ClockTier): int = {
    val effTrim = effectiveSlotPpmTrim(trim, trimSet, t)
    if (effTrim == 0) {
      if (target >= phase) {
        val rem = (target - phase) % PERIOD_MS
        if (rem <= PERIOD_MS / 2) target - rem else target + (PERIOD_MS - rem)
      } else {
        val rem = (phase - target) % PERIOD_MS
        if (rem <= PERIOD_MS / 2) target + rem else target - (PERIOD_MS - rem)
      }
    } else if (target <= phase) {
      phase
    } else {
      val k0 = (target - phase) / PERIOD_MS
      val c0 = nextSlotMs(phase, k0, trim, trimSet, t)
      val c1 = nextSlotMs(phase, k0 + 1, trim, trimSet, t)
      if (absInt(target - c0) <= absInt(target - c1)) c0 else c1
    }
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
    ppmTrim' = 0,
    ppmTrimSet' = false,
    freqRefKind' = RefNone,
    freqRefPeerId' = 0,
    freqRefLocalMs' = 0,
    freqRefAnchorMs' = 0,
    lastObsLocalMs' = 0,
    lastObsSet' = false,
    clockLost' = false,
    schedState' = SchedLocked,
    pulls' = 0,
    lockedSyncs' = 0,
    lastAnchorTsMs' = 0,
    lastPeerId' = 0,
    lastPeerOffsetMs' = 0,
    lastOpenRx' = 995,
    lastCenter' = 1000,
    lastCloseRx' = 1005,
    lastGuard' = 5,
    lastSlotsAdvanced' = 0,
    lastStepMs' = 0,
    lastAction' = ActInit,
  }

  // Deep-sleep wake with continuous clock where the first eligible future slot's guard
  // stays within MAX_GUARD_MS.
  action wakeAdvanceOk(sleepMs: int, k: int): bool = {
    val nextNow = now + sleepMs
    val center = nextSlotMs(phaseMs, k, ppmTrim, ppmTrimSet, localTier)
    val guard = guardAtCenter(center, lastSyncMs, localTier, residualPhaseErrMs)
    all {
      schedState == SchedLocked,
      localTier != TierUnknown,
      nextNow <= MAX_TIME,
      wakeAdvanceEnabled(phaseMs, lastSyncMs, localTier, residualPhaseErrMs, ppmTrim, ppmTrimSet, nextNow, k),
      now' = nextNow,
      epochId' = epochId,
      phaseMs' = phaseMs,
      lastSyncMs' = lastSyncMs,
      localTier' = localTier,
      peerPpm' = peerPpm,
      phaseSource' = phaseSource,
      residualPhaseErrMs' = residualPhaseErrMs,
      ppmTrim' = ppmTrim,
      ppmTrimSet' = ppmTrimSet,
      freqRefKind' = freqRefKind,
      freqRefPeerId' = freqRefPeerId,
      freqRefLocalMs' = freqRefLocalMs,
      freqRefAnchorMs' = freqRefAnchorMs,
      lastObsLocalMs' = lastObsLocalMs,
      lastObsSet' = lastObsSet,
      clockLost' = clockLost,
      schedState' = SchedLocked,
      pulls' = pulls,
      lockedSyncs' = lockedSyncs,
      lastAnchorTsMs' = 0,
      lastPeerId' = 0,
      lastPeerOffsetMs' = 0,
      lastOpenRx' = center - guard,
      lastCenter' = center,
      lastCloseRx' = center + guard,
      lastGuard' = guard,
      lastSlotsAdvanced' = k,
      lastStepMs' = 0,
      lastAction' = ActWakeAdvanceOk,
    }
  }

  // Deep-sleep wake where the first eligible future slot's guard exceeds MAX_GUARD_MS -> fails closed.
  action wakeGuardExceeded(sleepMs: int, k: int): bool = {
    val nextNow = now + sleepMs
    all {
      schedState == SchedLocked,
      localTier != TierUnknown,
      nextNow <= MAX_TIME,
      wakeExpiredEnabled(phaseMs, lastSyncMs, localTier, residualPhaseErrMs, ppmTrim, ppmTrimSet, nextNow, k),
      now' = nextNow,
      epochId' = epochId,
      phaseMs' = phaseMs,
      lastSyncMs' = lastSyncMs,
      localTier' = localTier,
      peerPpm' = peerPpm,
      residualPhaseErrMs' = residualPhaseErrMs,
      ppmTrim' = ppmTrim,
      ppmTrimSet' = ppmTrimSet,
      freqRefKind' = freqRefKind,
      freqRefPeerId' = freqRefPeerId,
      freqRefLocalMs' = freqRefLocalMs,
      freqRefAnchorMs' = freqRefAnchorMs,
      lastObsLocalMs' = lastObsLocalMs,
      lastObsSet' = lastObsSet,
      clockLost' = clockLost,
      phaseSource' = phaseSource,
      schedState' = SchedExpired,
      pulls' = pulls,
      lockedSyncs' = lockedSyncs,
      lastAnchorTsMs' = 0,
      lastPeerId' = 0,
      lastPeerOffsetMs' = 0,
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
    ppmTrim' = ppmTrim,
    ppmTrimSet' = ppmTrimSet,
    freqRefKind' = RefNone,
    freqRefPeerId' = 0,
    freqRefLocalMs' = 0,
    freqRefAnchorMs' = 0,
    lastObsLocalMs' = 0,
    lastObsSet' = false,
    clockLost' = true,
    schedState' = SchedExpired,
    pulls' = pulls,
    lockedSyncs' = lockedSyncs,
    lastAnchorTsMs' = 0,
    lastPeerId' = 0,
    lastPeerOffsetMs' = 0,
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
    ppmTrim' = ppmTrim,
    ppmTrimSet' = ppmTrimSet,
    freqRefKind' = freqRefKind,
    freqRefPeerId' = freqRefPeerId,
    freqRefLocalMs' = freqRefLocalMs,
    freqRefAnchorMs' = freqRefAnchorMs,
    lastObsLocalMs' = lastObsLocalMs,
    lastObsSet' = lastObsSet,
    clockLost' = clockLost,
    schedState' = schedState,
    pulls' = pulls,
    lockedSyncs' = lockedSyncs,
    lastAnchorTsMs' = 0,
    lastPeerId' = 0,
    lastPeerOffsetMs' = 0,
    lastOpenRx' = lastOpenRx,
    lastCenter' = lastCenter,
    lastCloseRx' = lastCloseRx,
    lastGuard' = lastGuard,
    lastSlotsAdvanced' = lastSlotsAdvanced,
    lastStepMs' = 0,
    lastAction' = ActPeerPullIgnoredLower,
  }

  // Peer sample from equal tier averages half the signed innovation against the active trimmed
  // lattice clamped to ±MAX_STEP_MS without resetting `lastSyncMs` or training `ppmTrim`, and
  // advances the monotonic `lastObsLocalMs` watermark.
  action peerPullEqualAvg(offsetMs: int): bool = {
    val peerSlot = now + offsetMs
    val predicted = nearestTrimmedSlot(phaseMs, peerSlot, ppmTrim, ppmTrimSet, localTier)
    val rawErr = peerSlot - predicted
    val target = if (rawErr >= 0) rawErr / 2 else -((-rawErr) / 2)
    val step = clampInt(target, -MAX_STEP_MS, MAX_STEP_MS)
    val residual = absInt(target - step)
    all {
      schedState == SchedLocked,
      localTier != TierUnknown,
      pulls < MAX_PULLS,
      peerSlot >= lastSyncMs,
      not(lastObsSet) or peerSlot > lastObsLocalMs,
      now' = now,
      epochId' = epochId,
      phaseMs' = phaseMs + step,
      lastSyncMs' = lastSyncMs,
      localTier' = localTier,
      peerPpm' = peerPpm,
      phaseSource' = SrcPeerCoasting,
      residualPhaseErrMs' = residual,
      ppmTrim' = ppmTrim,
      ppmTrimSet' = ppmTrimSet,
      freqRefKind' = freqRefKind,
      freqRefPeerId' = freqRefPeerId,
      freqRefLocalMs' = freqRefLocalMs,
      freqRefAnchorMs' = freqRefAnchorMs,
      lastObsLocalMs' = peerSlot,
      lastObsSet' = true,
      clockLost' = clockLost,
      schedState' = SchedLocked,
      pulls' = pulls + 1,
      lockedSyncs' = lockedSyncs,
      lastAnchorTsMs' = 0,
      lastPeerId' = 1,
      lastPeerOffsetMs' = offsetMs,
      lastOpenRx' = lastOpenRx,
      lastCenter' = lastCenter,
      lastCloseRx' = lastCloseRx,
      lastGuard' = lastGuard,
      lastSlotsAdvanced' = lastSlotsAdvanced,
      lastStepMs' = step,
      lastAction' = ActPeerPullEqualAvg,
    }
  }

  // Peer sample from strictly higher tier pulls full signed innovation clamped to ±MAX_STEP_MS,
  // learns bounded `ppmTrim` across consecutive same-peer chirps when worst-case drift < PERIOD_MS / 4,
  // rebases `phaseMs` to `predicted + step` whenever effective `ppmTrim` changes, and advances
  // `lastObsLocalMs`.
  action peerPullHigherFull(peerId: int, peerTier: ClockTier, offsetMs: int): bool = {
    val peerSlot = now + offsetMs
    val predicted = nearestTrimmedSlot(phaseMs, peerSlot, ppmTrim, ppmTrimSet, localTier)
    val rawErr = peerSlot - predicted
    val step = clampInt(rawErr, -MAX_STEP_MS, MAX_STEP_MS)
    val residual = absInt(rawErr - step)
    val samePeer = freqRefKind == RefHigherPeer and freqRefPeerId == peerId and peerSlot > freqRefLocalMs
    val dtLocal = if (samePeer) peerSlot - freqRefLocalMs else 0
    val worstPpm = tierMaxPpm(localTier) + tierMaxPpm(peerTier)
    val maxDrift = ceilDiv(dtLocal * worstPpm, PPM_SCALE)
    val rem = dtLocal % PERIOD_MS
    val errAbs = if (rem <= PERIOD_MS / 2) rem else PERIOD_MS - rem
    val pos = rem <= PERIOD_MS / 2
    val dtTrue = if (rem <= PERIOD_MS / 2) dtLocal - rem else dtLocal + (PERIOD_MS - rem)
    val periods = dtTrue / PERIOD_MS
    val canTrain = samePeer and maxDrift < PERIOD_MS / 4 and dtTrue >= MIN_FREQ_EST_DT_MS
    val samplePpm = signedPpmPeer(errAbs, pos, periods, tierMaxPpm(localTier))
    val nextTrim =
      if (canTrain) nextTrimEma(ppmTrim, ppmTrimSet, samplePpm, tierMaxPpm(localTier))
      else ppmTrim
    val nextTrimSet = ppmTrimSet or canTrain
    val oldEff = effectiveSlotPpmTrim(ppmTrim, ppmTrimSet, localTier)
    val newEff = effectiveSlotPpmTrim(nextTrim, nextTrimSet, localTier)
    val nextPhase = if (newEff != oldEff) predicted + step else phaseMs + step
    all {
      schedState == SchedLocked,
      localTier != TierUnknown,
      tierRank(peerTier) > tierRank(localTier),
      pulls < MAX_PULLS,
      peerSlot >= lastSyncMs,
      not(lastObsSet) or peerSlot > lastObsLocalMs,
      now' = now,
      epochId' = epochId,
      phaseMs' = nextPhase,
      lastSyncMs' = lastSyncMs,
      localTier' = localTier,
      peerPpm' = peerPpm,
      phaseSource' = SrcPeerCoasting,
      residualPhaseErrMs' = residual,
      ppmTrim' = nextTrim,
      ppmTrimSet' = nextTrimSet,
      freqRefKind' = RefHigherPeer,
      freqRefPeerId' = peerId,
      freqRefLocalMs' = peerSlot,
      freqRefAnchorMs' = 0,
      lastObsLocalMs' = peerSlot,
      lastObsSet' = true,
      clockLost' = clockLost,
      schedState' = SchedLocked,
      pulls' = pulls + 1,
      lockedSyncs' = lockedSyncs,
      lastAnchorTsMs' = 0,
      lastPeerId' = peerId,
      lastPeerOffsetMs' = offsetMs,
      lastOpenRx' = lastOpenRx,
      lastCenter' = lastCenter,
      lastCloseRx' = lastCloseRx,
      lastGuard' = lastGuard,
      lastSlotsAdvanced' = lastSlotsAdvanced,
      lastStepMs' = step,
      lastAction' = ActPeerPullHigherFull,
    }
  }

  // Authoritative anchor resync (`observe_anchor_sync` / `reanchor_epoch`) restores lock,
  // enforces `now > lastObsLocalMs` in the same epoch, learns bounded integer `ppmTrim` when a
  // prior same-epoch anchor sample exists with `dt_anchor >= MIN_FREQ_EST_DT_MS`, clamps `ppmTrim`
  // on tier change, and rebases `phaseMs`.
  action anchorResync(nextTier: ClockTier, anchorSkewMs: int): bool = {
    val maxPpm = tierMaxPpm(nextTier)
    val baseTrim = if (ppmTrimSet) clampInt(ppmTrim, -maxPpm, maxPpm) else 0
    val hasPriorAnchor = not(clockLost) and freqRefKind == RefAnchor
    val dtLocal = now - freqRefLocalMs
    val anchorTs = if (hasPriorAnchor) freqRefAnchorMs + dtLocal - anchorSkewMs else now
    val dtAnchor = anchorTs - freqRefAnchorMs
    val canTrain = hasPriorAnchor and dtLocal > 0 and dtAnchor >= MIN_FREQ_EST_DT_MS
    val learnedTrim =
      if (canTrain) nextTrimEma(baseTrim, ppmTrimSet, signedPpmAnchor(dtLocal, dtAnchor, maxPpm), maxPpm)
      else baseTrim
    val nextTrimSet = ppmTrimSet or canTrain
    all {
      nextTier != TierUnknown,
      schedState == SchedExpired or lockedSyncs < MAX_LOCKED_SYNCS,
      clockLost or not(lastObsSet) or now > lastObsLocalMs,
      not(hasPriorAnchor) or (now > freqRefLocalMs and anchorTs > freqRefAnchorMs),
      now' = now,
      epochId' = epochId,
      phaseMs' = now,
      lastSyncMs' = now,
      localTier' = nextTier,
      peerPpm' = peerPpm,
      residualPhaseErrMs' = 0,
      ppmTrim' = learnedTrim,
      ppmTrimSet' = nextTrimSet,
      freqRefKind' = RefAnchor,
      freqRefPeerId' = 0,
      freqRefLocalMs' = now,
      freqRefAnchorMs' = anchorTs,
      lastObsLocalMs' = now,
      lastObsSet' = true,
      clockLost' = false,
      phaseSource' = SrcAuthoritative,
      schedState' = SchedLocked,
      pulls' = pulls,
      lockedSyncs' = if (schedState == SchedLocked) lockedSyncs + 1 else lockedSyncs,
      lastAnchorTsMs' = anchorTs,
      lastPeerId' = 0,
      lastPeerOffsetMs' = 0,
      lastOpenRx' = now - JITTER_FLOOR_MS,
      lastCenter' = now,
      lastCloseRx' = now + JITTER_FLOOR_MS,
      lastGuard' = JITTER_FLOOR_MS,
      lastSlotsAdvanced' = 0,
      lastStepMs' = 0,
      lastAction' = ActAnchorResync,
    }
  }

  action step = any {
    {
      nondet sleepMs = oneOf(Set(1000, 3000, 5000))
      nondet k = oneOf(1.to(11))
      wakeAdvanceOk(sleepMs, k)
    },
    {
      nondet sleepMs = oneOf(Set(1000, 3000, 5000))
      nondet k = oneOf(1.to(11))
      wakeGuardExceeded(sleepMs, k)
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
      nondet peerId = oneOf(Set(1, 2))
      nondet peerTier = oneOf(Set(TierCalRc, TierXtal32k))
      nondet offsetMs = oneOf(Set(0, 24))
      peerPullHigherFull(peerId, peerTier, offsetMs)
    },
    {
      nondet nextTier = oneOf(Set(TierCalRc, TierXtal32k))
      nondet anchorSkewMs = oneOf(if (ppmTrimSet) Set(0) else Set(0, 6))
      anchorResync(nextTier, anchorSkewMs)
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
      lastCenter == nextSlotMs(phaseMs, lastSlotsAdvanced, ppmTrim, ppmTrimSet, localTier),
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

  val inv_ppm_trim_bounded = all {
    ppmTrim >= -tierMaxPpm(localTier),
    ppmTrim <= tierMaxPpm(localTier),
    not(ppmTrimSet) implies (ppmTrim == 0),
  }

  // Directly asserts that every modeled wake when locked & within MAX_TIME has a unique first
  // eligible future slot (`eligibleCount == 1`) and exact mutual exclusivity + completeness of
  // `wakeAdvanceEnabled` XOR `wakeExpiredEnabled`.
  val inv_wake_outcome_partition =
    (schedState == SchedLocked and localTier != TierUnknown) implies
      Set(1000, 3000, 5000).forall(sleepMs =>
        (now + sleepMs <= MAX_TIME) implies {
          val nextNow = now + sleepMs
          val advExists = 1.to(11).exists(k =>
            wakeAdvanceEnabled(phaseMs, lastSyncMs, localTier, residualPhaseErrMs, ppmTrim, ppmTrimSet, nextNow, k)
          )
          val expExists = 1.to(11).exists(k =>
            wakeExpiredEnabled(phaseMs, lastSyncMs, localTier, residualPhaseErrMs, ppmTrim, ppmTrimSet, nextNow, k)
          )
          val eligibleCount = 1.to(11).filter(k =>
            isFirstEligibleSlot(phaseMs, lastSyncMs, localTier, residualPhaseErrMs, ppmTrim, ppmTrimSet, nextNow, k)
          ).size()
          (advExists != expExists) and (eligibleCount == 1)
        }
      )

  val inv_all = all {
    inv_window_bounds,
    inv_monotonic_advance,
    inv_fail_closed_on_expiry,
    inv_peer_pull_bounded_and_coasting,
    inv_lower_tier_never_pulls,
    inv_monotonic_sync,
    inv_residual_guard_retention,
    inv_ppm_trim_bounded,
    inv_wake_outcome_partition,
  }

  temporal fairRecovery = (
    always(eventually(schedState == SchedLocked or lastAction == ActAnchorResync))
  ) implies always(schedState == SchedExpired implies eventually(schedState == SchedLocked))

  run fullCoverageWitness = init
    // 1. Multi-miss deep sleep advance (1000 ms -> now = 2000)
    .then(wakeAdvanceOk(1000, 2))
    .expect(schedState == SchedLocked and lastSlotsAdvanced == 2 and lastOpenRx >= now and lastGuard <= MAX_GUARD_MS)
    // 2. First authoritative anchor sync establishes Anchor frequency reference at now = 2000
    .then(anchorResync(TierCalRc, 0))
    .expect(schedState == SchedLocked and freqRefKind == RefAnchor and ppmTrim == 0 and not(ppmTrimSet))
    // 3. Sleep 3000 ms -> now = 5000, advance 4 slots to 6000
    .then(wakeAdvanceOk(3000, 4))
    .expect(schedState == SchedLocked and lastSlotsAdvanced == 4)
    // 4. Second authoritative anchor sync with +6 ms local skew over 2994 ms anchor dt -> learns +2004 ppm!
    .then(anchorResync(TierCalRc, 6))
    .expect(schedState == SchedLocked and ppmTrim == 2004 and ppmTrimSet)
    // 5. Trimmed deep-sleep wake (1000 ms -> now = 6000, center = 7004 using +2004 ppm trim)
    .then(wakeAdvanceOk(1000, 2))
    .expect(schedState == SchedLocked and lastSlotsAdvanced == 2 and lastCenter == 7004)
    // 6. Lower-tier peer sample ignored without mutation
    .then(peerPullIgnoredLower(TierUncalRc))
    .expect(lastStepMs == 0 and phaseSource == SrcAuthoritative and ppmTrim == 2004)
    // 7. Equal-tier peer sample at 5976 (-24 ms) averages half the trimmed innovation (-26 / 2 = -13) and updates lastObsLocalMs
    .then(peerPullEqualAvg(-24))
    .expect(lastStepMs == -13 and phaseSource == SrcPeerCoasting and lastObsLocalMs == 5976 and ppmTrim == 2004)
    // 8. First higher-tier peer chirp from peer 1 at 6000 (> 5976) sets RefHigherPeer(1, 6000)
    .then(peerPullHigherFull(1, TierXtal32k, 0))
    .expect(freqRefKind == RefHigherPeer and freqRefPeerId == 1 and freqRefLocalMs == 6000 and lastObsLocalMs == 6000)
    // 9. Advance 1000 ms -> now = 7000 (k=3 is first eligible slot after phaseMs=4998)
    .then(wakeAdvanceOk(1000, 3))
    .expect(schedState == SchedLocked and lastSlotsAdvanced == 3)
    // 10. Second consecutive higher-tier chirp from peer 1 at 7024 (dtLocal = 1024 -> +5000 clamped -> EMA 2753 ppm, rebases phaseMs, clamps step +15)
    .then(peerPullHigherFull(1, TierXtal32k, 24))
    .expect(ppmTrim == 2753 and ppmTrimSet and lastStepMs == 15 and residualPhaseErrMs > 0 and phaseSource == SrcPeerCoasting)
    // 11. Wake where first eligible future slot exceeds MAX_GUARD_MS -> fails closed to SchedExpired
    .then(wakeGuardExceeded(1000, 2))
    .expect(schedState == SchedExpired)
    // 12. Authoritative anchor resync at now = 8000 (> lastObsLocalMs = 7024) restores lock and promotes to TierXtal32k (clamping ppmTrim to 50)
    .then(anchorResync(TierXtal32k, 0))
    .expect(schedState == SchedLocked and localTier == TierXtal32k and ppmTrim == 50 and phaseSource == SrcAuthoritative)
    // 13. Clock discontinuity fails closed to SchedExpired
    .then(wakeClockLost)
    .expect(schedState == SchedExpired and clockLost and not(lastObsSet))
    // 14. Final post-reset anchor recovery
    .then(anchorResync(TierCalRc, 0))
    .expect(schedState == SchedLocked and not(clockLost) and phaseSource == SrcAuthoritative)
}
