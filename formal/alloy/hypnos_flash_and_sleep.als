module hypnos_flash_and_sleep

-- Alloy 6.2.0 relational & inductive temporal formal model for `miser` + `hypnos` (HYP-09):
--   Part A: 3-sector "MHCF" A/B/Golden NOR flash store + "MHB1" BootLog + FailedSectors
--           (crates/miser/src/storage.rs, crates/hypnos/src/flash.rs)
--   Part B: Hypnos DeepSleep retention, SleepLock, peripheral dormancy & GPIO pin disjointness
--           (crates/miser/src/sleep_lock.rs, sleep_plan.rs, dormant.rs, pins.rs, retention.rs;
--            crates/hypnos/src/hal.rs; crates/hypnos-nrf/src/gpio.rs; crates/hypnos-esp/src/{retention,sleep}.rs)

abstract sig Bool {}
one sig True, False extends Bool {}

--------------------------------------------------------------------------------
-- PART A: "MHCF" 3-Sector A/B/Golden NOR Flash + "MHB1" BootLog (Temporal)
--------------------------------------------------------------------------------

abstract sig FlashSlot {}
one sig SlotA, SlotB, Golden extends FlashSlot {}

abstract sig SectorState {}
one sig Empty, Erasing, WritingPayload, Valid extends SectorState {}

abstract sig BootLogState {}
one sig PendingNew, Healthy extends BootLogState {}

abstract sig FlashAction {}
one sig ActInit, ActEraseTarget, ActWritePayload, ActCommitHeader,
        ActMarkHealthy, ActPowerCut, ActReboot, ActStutter extends FlashAction {}

one sig FlashStore {
  var state             : FlashSlot -> one SectorState,
  var bootLog           : one BootLogState,
  -- Currently loaded config sector (Golden = CompiledDefaults, or active A/B slot)
  var activeConfig      : one FlashSlot,
  -- Previous valid A/B slot retained across PendingNew until mark_boot_healthy
  var rollbackSlot      : lone (SlotA + SlotB),
  -- Bad A/B sectors quarantined on crash-loop rollback (miser::storage::FailedSectors),
  -- erased strictly inside mark_boot_healthy()
  var failedSectors     : set (SlotA + SlotB),
  var writeTarget       : lone FlashSlot,
  var committedThisBoot : one Bool,
  var lastAction        : one FlashAction
}

pred FlashInit {
  -- Cold boot: Golden (factory/CompiledDefaults) is permanently Valid; A/B start Empty;
  -- record_boot_start() starts the boot PendingNew (rejecting commits until mark_boot_healthy).
  FlashStore.state[Golden] = Valid
  FlashStore.state[SlotA] = Empty
  FlashStore.state[SlotB] = Empty
  FlashStore.bootLog = PendingNew
  FlashStore.activeConfig = Golden
  no FlashStore.rollbackSlot
  no FlashStore.failedSectors
  no FlashStore.writeTarget
  FlashStore.committedThisBoot = False
  FlashStore.lastAction = ActInit
}

pred FlashEraseTarget[t: FlashSlot] {
  -- Mirrors miser::storage::plan_slot_commit:
  -- Only reclaim an inactive A/B sector during a confirmed Healthy boot,
  -- before any commit has occurred in this boot, never touching Golden or activeConfig.
  t != Golden
  FlashStore.bootLog = Healthy
  FlashStore.committedThisBoot = False
  no FlashStore.writeTarget
  t != FlashStore.activeConfig

  FlashStore.state' = FlashStore.state ++ (t -> Erasing)
  FlashStore.bootLog' = FlashStore.bootLog
  FlashStore.activeConfig' = FlashStore.activeConfig
  FlashStore.rollbackSlot' = FlashStore.rollbackSlot
  FlashStore.failedSectors' = FlashStore.failedSectors - t
  FlashStore.writeTarget' = t
  FlashStore.committedThisBoot' = FlashStore.committedThisBoot
  FlashStore.lastAction' = ActEraseTarget
}

pred FlashWritePayload[t: SlotA + SlotB] {
  FlashStore.writeTarget = t
  FlashStore.state[t] = Erasing

  FlashStore.state' = FlashStore.state ++ (t -> WritingPayload)
  FlashStore.bootLog' = FlashStore.bootLog
  FlashStore.activeConfig' = FlashStore.activeConfig
  FlashStore.rollbackSlot' = FlashStore.rollbackSlot
  FlashStore.failedSectors' = FlashStore.failedSectors
  FlashStore.writeTarget' = t
  FlashStore.committedThisBoot' = FlashStore.committedThisBoot
  FlashStore.lastAction' = ActWritePayload
}

pred FlashCommitHeader[t: SlotA + SlotB] {
  -- Payload-before-header commit: sector must already hold WritingPayload.
  FlashStore.writeTarget = t
  FlashStore.state[t] = WritingPayload

  FlashStore.state' = FlashStore.state ++ (t -> Valid)
  FlashStore.bootLog' = FlashStore.bootLog
  (FlashStore.activeConfig in SlotA + SlotB implies
    FlashStore.rollbackSlot' = FlashStore.activeConfig
   else
    no FlashStore.rollbackSlot')
  FlashStore.activeConfig' = t
  FlashStore.failedSectors' = FlashStore.failedSectors
  no FlashStore.writeTarget'
  FlashStore.committedThisBoot' = True
  FlashStore.lastAction' = ActCommitHeader
}

pred FlashReboot {
  no FlashStore.writeTarget

  FlashStore.state' = FlashStore.state
  FlashStore.bootLog' = PendingNew
  FlashStore.activeConfig' = FlashStore.activeConfig
  FlashStore.rollbackSlot' = FlashStore.rollbackSlot
  FlashStore.failedSectors' = FlashStore.failedSectors
  no FlashStore.writeTarget'
  FlashStore.committedThisBoot' = False
  FlashStore.lastAction' = ActReboot
}

pred FlashMarkHealthy {
  -- Mirrors PersistentConfigStore::mark_boot_healthy (storage.rs:584-594):
  -- Erases quarantined failedSectors only after the boot is confirmed healthy,
  -- preserving Golden and activeConfig, and clears rollbackSlot.
  FlashStore.bootLog = PendingNew
  no FlashStore.writeTarget

  all s: FlashSlot |
    (s in FlashStore.failedSectors implies
      FlashStore.state'[s] = Empty
     else
      FlashStore.state'[s] = FlashStore.state[s])

  FlashStore.bootLog' = Healthy
  FlashStore.activeConfig' = FlashStore.activeConfig
  no FlashStore.rollbackSlot'
  no FlashStore.failedSectors'
  no FlashStore.writeTarget'
  FlashStore.committedThisBoot' = False
  FlashStore.lastAction' = ActMarkHealthy
}

pred FlashPowerCut {
  -- Arbitrary power loss at any step:
  -- 1. Any in-flight target (Erasing or WritingPayload) is torn/unreadable (Empty).
  -- 2. All other sectors (including Golden, activeConfig, rollbackSlot, failedSectors) persist.
  -- 3. Next boot starts PendingNew with committedThisBoot reset to False.
  -- 4. During PendingNew, crash-loop recovery may:
  --    (a) retain activeConfig (streak < BOOT_LOOP_THRESHOLD = 3),
  --    (b) roll back to rollbackSlot and quarantine activeConfig in failedSectors (streak >= 3), or
  --    (c) fall back to Golden (CompiledDefaults) and quarantine present A/B slots (streak >= 6).
  (some FlashStore.writeTarget implies
    FlashStore.state' = FlashStore.state ++ (FlashStore.writeTarget -> Empty)
   else
    FlashStore.state' = FlashStore.state)

  FlashStore.bootLog' = PendingNew
  no FlashStore.writeTarget'
  FlashStore.committedThisBoot' = False

  (FlashStore.bootLog = PendingNew and FlashStore.activeConfig in SlotA + SlotB) implies (
    (
      FlashStore.activeConfig' = FlashStore.activeConfig and
      FlashStore.rollbackSlot' = FlashStore.rollbackSlot and
      FlashStore.failedSectors' = FlashStore.failedSectors
    ) or (
      some FlashStore.rollbackSlot and
      FlashStore.activeConfig' = FlashStore.rollbackSlot and
      no FlashStore.rollbackSlot' and
      FlashStore.failedSectors' = FlashStore.failedSectors + FlashStore.activeConfig
    ) or (
      FlashStore.activeConfig' = Golden and
      no FlashStore.rollbackSlot' and
      FlashStore.failedSectors' = FlashStore.failedSectors + FlashStore.activeConfig + FlashStore.rollbackSlot
    )
  ) else (
    FlashStore.activeConfig' = FlashStore.activeConfig and
    FlashStore.rollbackSlot' = FlashStore.rollbackSlot and
    FlashStore.failedSectors' = FlashStore.failedSectors
  )

  FlashStore.lastAction' = ActPowerCut
}

pred FlashStutter {
  FlashStore.state' = FlashStore.state
  FlashStore.bootLog' = FlashStore.bootLog
  FlashStore.activeConfig' = FlashStore.activeConfig
  FlashStore.rollbackSlot' = FlashStore.rollbackSlot
  FlashStore.failedSectors' = FlashStore.failedSectors
  FlashStore.writeTarget' = FlashStore.writeTarget
  FlashStore.committedThisBoot' = FlashStore.committedThisBoot
  FlashStore.lastAction' = ActStutter
}

fact FlashTrace {
  FlashInit
  always (
    (some t: FlashSlot | FlashEraseTarget[t]) or
    (some t: SlotA + SlotB | FlashWritePayload[t]) or
    (some t: SlotA + SlotB | FlashCommitHeader[t]) or
    FlashReboot or
    FlashMarkHealthy or
    FlashPowerCut or
    FlashStutter
  )
}

-- Part A Safety Assertions (expected UNSAT)

assert GoldenNeverErased {
  always (
    FlashStore.state[Golden] = Valid and
    FlashStore.writeTarget != Golden
  )
}

assert AlwaysOneValidReadableSector {
  always (
    (some s: FlashSlot | FlashStore.state[s] = Valid) and
    FlashStore.state[FlashStore.activeConfig] = Valid
  )
}

assert PayloadBeforeHeaderCommit {
  always (
    all s: SlotA + SlotB |
      (FlashStore.state[s] != Valid and FlashStore.state'[s] = Valid)
      implies FlashStore.state[s] = WritingPayload
  )
}

assert NoPrematureInactiveReclaim {
  always (
    FlashStore.bootLog = PendingNew implies (
      no FlashStore.writeTarget and
      (all s: SlotA + SlotB | FlashStore.state'[s] != Erasing) and
      (all s: FlashStore.failedSectors | FlashStore.state[s] = Valid) and
      (some FlashStore.rollbackSlot implies FlashStore.state[FlashStore.rollbackSlot] = Valid) and
      (FlashStore.lastAction' != ActMarkHealthy implies
        (all s: FlashStore.failedSectors | FlashStore.state'[s] = Valid))
    )
  )
}

assert AtMostOneCommitPerHealthyBoot {
  always (
    FlashStore.lastAction = ActCommitHeader implies (
      FlashStore.committedThisBoot = True and
      after (
        (FlashStore.lastAction in ActReboot + ActPowerCut)
        releases
        (FlashStore.lastAction != ActCommitHeader)
      )
    )
  )
}

-- Part A Non-Vacuous Witnesses (expected SAT)

pred WitnessTornWritePreservesActive {
  eventually (
    FlashStore.activeConfig = SlotA and
    FlashStore.state[SlotA] = Valid and
    FlashStore.writeTarget = SlotB and
    FlashStore.state[SlotB] = WritingPayload and
    after (
      FlashStore.lastAction = ActPowerCut and
      FlashStore.state[SlotB] = Empty and
      FlashStore.state[SlotA] = Valid and
      FlashStore.state[Golden] = Valid
    )
  )
}

pred WitnessRollbackAndFailedSectorCleanup {
  -- Exercises commit -> PendingNew -> PowerCut rollback (quarantining failedSectors) ->
  -- MarkHealthy erasing the quarantined failed sector while keeping activeConfig & Golden Valid.
  eventually (
    FlashStore.activeConfig = SlotA and
    FlashStore.bootLog = PendingNew and
    after (
      FlashStore.lastAction = ActPowerCut and
      FlashStore.activeConfig = Golden and
      SlotA in FlashStore.failedSectors and
      FlashStore.state[SlotA] = Valid and
      after (
        FlashStore.lastAction = ActMarkHealthy and
        FlashStore.bootLog = Healthy and
        no FlashStore.failedSectors and
        FlashStore.state[SlotA] = Empty and
        FlashStore.state[Golden] = Valid
      )
    )
  )
}

pred WitnessTwoHealthyBootsTwoCommits {
  eventually (
    FlashStore.lastAction = ActCommitHeader and
    FlashStore.activeConfig = SlotA and
    after eventually (
      FlashStore.lastAction = ActMarkHealthy and
      after eventually (
        FlashStore.lastAction = ActCommitHeader and
        FlashStore.activeConfig = SlotB and
        FlashStore.rollbackSlot = SlotA
      )
    )
  )
}

--------------------------------------------------------------------------------
-- PART B: Hypnos DeepSleep Retention, SleepLock, Dormancy & Pin Disjointness
--         (Inductive Temporal State Machine — zero conclusion-assuming facts)
--------------------------------------------------------------------------------

abstract sig SiliconFamily {
  hasRtcFastRetention  : one Bool,
  timerWakeInDeepSleep : one Bool
}
one sig Nrf5x, Esp32 extends SiliconFamily {}

fact SiliconCapabilities {
  -- nRF52840 System OFF: no RTC_FAST retention and no timed wakeup from DeepSleep.
  Nrf5x.hasRtcFastRetention = False
  Nrf5x.timerWakeInDeepSleep = False
  -- ESP32-C3 / ESP32-S3: retains RTC_FAST (set_rtc_fastmem_pd_en(false)) and supports RTC timer wake.
  Esp32.hasRtcFastRetention = True
  Esp32.timerWakeInDeepSleep = True
}

abstract sig PowerState {}
one sig Active, Idle, WarmSleep, DeepSleep extends PowerState {}

abstract sig SleepLockLevel {}
one sig NoLightSleep, NoDeepSleep extends SleepLockLevel {}

abstract sig RetainedObligation {}
one sig Eu868DutyDebt, ActiveTimer, BleDmaLease extends RetainedObligation {}

abstract sig WakeSource {}
one sig UnconditionalExternalPin, PoweredSubsystemPin, AnalogComparatorWake, OutOfRangeWakePin extends WakeSource {}

abstract sig Peripheral {}
one sig Spim, Qspi, Saadc, Twim, Uarte extends Peripheral {}

sig PowerRail {}

abstract sig SleepAction {}
one sig ActSleepInit, ActWakePeripheral, ActDropPeripheral, ActAcquireRail, ActReleaseRail,
        ActSetAutonomous, ActAcquireLock, ActReleaseLock, ActArmObligation, ActClearObligation,
        ActEnterIdle, ActEnterWarmSleep, ActEnterDeepSleep, ActWakeToActive, ActSleepStutter extends SleepAction {}

one sig HypnosMachine {
  family                 : one SiliconFamily,
  wakeSources            : set WakeSource,
  hasPowerLatch          : one Bool,
  allowLatchShutdown     : one Bool,
  var powerState         : one PowerState,
  var activeLocks        : set SleepLockLevel,
  var obligations        : set RetainedObligation,
  var awakePeripherals   : set Peripheral,
  var energizedRails     : set PowerRail,
  var autonomousSubsysOn : one Bool,
  var lastSleepAction    : one SleepAction
}

pred HasLiveWakeSource {
  -- Mirrors miser::sleep_plan::SleepPinPlan::can_enter_wakeable_deep_sleep_for_max_pin:
  -- Timer wake requires ActiveTimer AND family.timerWakeInDeepSleep = True;
  -- OutOfRangeWakePin (pin > max_wake_pin) is never a live wake source.
  (ActiveTimer in HypnosMachine.obligations and HypnosMachine.family.timerWakeInDeepSleep = True) or
  (UnconditionalExternalPin in HypnosMachine.wakeSources) or
  (AnalogComparatorWake in HypnosMachine.wakeSources) or
  (PoweredSubsystemPin in HypnosMachine.wakeSources and HypnosMachine.autonomousSubsysOn = True)
}

pred IdleAuditClean {
  -- Mirrors miser::dormant::audit_idle_peripherals().is_clean()
  no HypnosMachine.awakePeripherals
  no HypnosMachine.energizedRails
}

pred DeepSleepPermitAllowed {
  -- Mirrors miser::sleep_lock::DeepSleepPermit::try_new + hypnos::hal::DeepSleepExecutor
  no HypnosMachine.activeLocks
  (ActiveTimer in HypnosMachine.obligations) implies (HypnosMachine.family.timerWakeInDeepSleep = True)
  (Eu868DutyDebt in HypnosMachine.obligations) implies (HypnosMachine.family.hasRtcFastRetention = True)
  BleDmaLease not in HypnosMachine.obligations
  HasLiveWakeSource or (HypnosMachine.allowLatchShutdown = True and HypnosMachine.hasPowerLatch = True)
  IdleAuditClean
}

pred HypnosInit {
  HypnosMachine.powerState = Active
  no HypnosMachine.activeLocks
  no HypnosMachine.obligations
  no HypnosMachine.awakePeripherals
  no HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn = False
  HypnosMachine.lastSleepAction = ActSleepInit
}

pred WakePeripheral[p: Peripheral] {
  HypnosMachine.powerState = Active
  p not in HypnosMachine.awakePeripherals

  HypnosMachine.powerState' = Active
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals + p
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActWakePeripheral
}

pred DropActivePeripheral[p: Peripheral] {
  HypnosMachine.powerState = Active
  p in HypnosMachine.awakePeripherals

  HypnosMachine.powerState' = Active
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals - p
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActDropPeripheral
}

pred AcquireRail[r: PowerRail] {
  HypnosMachine.powerState = Active
  r not in HypnosMachine.energizedRails

  HypnosMachine.powerState' = Active
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails + r
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActAcquireRail
}

pred ReleaseRail[r: PowerRail] {
  HypnosMachine.powerState = Active
  r in HypnosMachine.energizedRails

  HypnosMachine.powerState' = Active
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails - r
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActReleaseRail
}

pred SetAutonomousSubsys[b: Bool] {
  HypnosMachine.powerState = Active

  HypnosMachine.powerState' = Active
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = b
  HypnosMachine.lastSleepAction' = ActSetAutonomous
}

pred AcquireSleepLock[l: SleepLockLevel] {
  HypnosMachine.powerState = Active
  l not in HypnosMachine.activeLocks

  HypnosMachine.powerState' = Active
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks + l
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActAcquireLock
}

pred ReleaseSleepLock[l: SleepLockLevel] {
  HypnosMachine.powerState = Active
  l in HypnosMachine.activeLocks
  -- Active BLE/DMA lease retains NoDeepSleep until cleared
  (l = NoDeepSleep implies BleDmaLease not in HypnosMachine.obligations)

  HypnosMachine.powerState' = Active
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks - l
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActReleaseLock
}

pred ArmObligation[o: RetainedObligation] {
  HypnosMachine.powerState = Active
  o not in HypnosMachine.obligations

  HypnosMachine.powerState' = Active
  (o = BleDmaLease implies
    HypnosMachine.activeLocks' = HypnosMachine.activeLocks + NoDeepSleep
   else
    HypnosMachine.activeLocks' = HypnosMachine.activeLocks)
  HypnosMachine.obligations' = HypnosMachine.obligations + o
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActArmObligation
}

pred ClearObligation[o: RetainedObligation] {
  HypnosMachine.powerState = Active
  o in HypnosMachine.obligations

  HypnosMachine.powerState' = Active
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations - o
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActClearObligation
}

pred EnterIdle {
  HypnosMachine.powerState = Active

  HypnosMachine.powerState' = Idle
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActEnterIdle
}

pred EnterWarmSleep {
  HypnosMachine.powerState in Active + Idle
  NoLightSleep not in HypnosMachine.activeLocks
  no HypnosMachine.awakePeripherals
  (HypnosMachine.autonomousSubsysOn = False implies no HypnosMachine.energizedRails)

  HypnosMachine.powerState' = WarmSleep
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActEnterWarmSleep
}

pred EnterDeepSleep {
  HypnosMachine.powerState in Active + Idle
  DeepSleepPermitAllowed

  HypnosMachine.powerState' = DeepSleep
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActEnterDeepSleep
}

pred WakeToActive {
  HypnosMachine.powerState in Idle + WarmSleep + DeepSleep

  HypnosMachine.powerState' = Active
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  -- WarmSleep/Idle preserves SRAM on both Nrf5x and Esp32;
  -- DeepSleep preserves obligations ONLY on silicon with RTC_FAST retention.
  (HypnosMachine.powerState = DeepSleep and HypnosMachine.family.hasRtcFastRetention = False) implies
    no HypnosMachine.obligations'
  else
    HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActWakeToActive
}

pred SleepStutter {
  HypnosMachine.powerState' = HypnosMachine.powerState
  HypnosMachine.activeLocks' = HypnosMachine.activeLocks
  HypnosMachine.obligations' = HypnosMachine.obligations
  HypnosMachine.awakePeripherals' = HypnosMachine.awakePeripherals
  HypnosMachine.energizedRails' = HypnosMachine.energizedRails
  HypnosMachine.autonomousSubsysOn' = HypnosMachine.autonomousSubsysOn
  HypnosMachine.lastSleepAction' = ActSleepStutter
}

fact HypnosTrace {
  HypnosInit
  always (
    (some p: Peripheral | WakePeripheral[p]) or
    (some p: Peripheral | DropActivePeripheral[p]) or
    (some r: PowerRail | AcquireRail[r]) or
    (some r: PowerRail | ReleaseRail[r]) or
    (some b: Bool | SetAutonomousSubsys[b]) or
    (some l: SleepLockLevel | AcquireSleepLock[l]) or
    (some l: SleepLockLevel | ReleaseSleepLock[l]) or
    (some o: RetainedObligation | ArmObligation[o]) or
    (some o: RetainedObligation | ClearObligation[o]) or
    EnterIdle or
    EnterWarmSleep or
    EnterDeepSleep or
    WakeToActive or
    SleepStutter
  )
}

-- GPIO Pin Disjointness (miser::pins::PinReservationSet<N> with PIN_UNUSED = 0xFF)

sig GpioPin {}
one sig PinUnused extends GpioPin {}

sig PinClient {}

one sig PinTable {
  var clientPin : PinClient -> lone GpioPin,
  var reserved  : set (GpioPin - PinUnused)
}

pred PinInit {
  no PinTable.clientPin
  no PinTable.reserved
}

pred PinReserve[c: PinClient, p: GpioPin] {
  -- Mirrors PinReservationSet::reserve:
  -- PIN_UNUSED is always accepted without consuming a slot;
  -- real pins are rejected if already in reserved.
  no c.(PinTable.clientPin)
  (p = PinUnused) or (p not in PinTable.reserved)

  PinTable.clientPin' = PinTable.clientPin + (c -> p)
  (p = PinUnused) implies
    PinTable.reserved' = PinTable.reserved
  else
    PinTable.reserved' = PinTable.reserved + p
}

pred PinClear {
  no PinTable.clientPin'
  no PinTable.reserved'
}

pred PinStutter {
  PinTable.clientPin' = PinTable.clientPin
  PinTable.reserved' = PinTable.reserved
}

fact PinTrace {
  PinInit
  always (
    (some c: PinClient, p: GpioPin | PinReserve[c, p]) or
    PinClear or
    PinStutter
  )
}

-- Part B Safety Assertions (expected UNSAT)

assert WakeCapableDeepSleepGating {
  always (
    (HypnosMachine.powerState = DeepSleep implies (
      no HypnosMachine.activeLocks and
      -- Nrf5x has no RTC_FAST retention and no DeepSleep timer wake, so it MUST
      -- stay in WarmSleep (or higher) whenever any obligation must survive.
      (HypnosMachine.family = Nrf5x implies no HypnosMachine.obligations) and
      (ActiveTimer in HypnosMachine.obligations implies HypnosMachine.family.timerWakeInDeepSleep = True) and
      (Eu868DutyDebt in HypnosMachine.obligations implies HypnosMachine.family.hasRtcFastRetention = True) and
      -- Independent raw-relation wake-source oracle (never delegates to HasLiveWakeSource):
      -- OutOfRangeWakePin alone or PoweredSubsystemPin with autonomousSubsysOn=False is rejected.
      (
        (ActiveTimer in HypnosMachine.obligations and HypnosMachine.family.timerWakeInDeepSleep = True) or
        (UnconditionalExternalPin in HypnosMachine.wakeSources) or
        (AnalogComparatorWake in HypnosMachine.wakeSources) or
        (PoweredSubsystemPin in HypnosMachine.wakeSources and HypnosMachine.autonomousSubsysOn = True) or
        (HypnosMachine.allowLatchShutdown = True and HypnosMachine.hasPowerLatch = True)
      )
    )) and
    -- Zero silent obligation loss across WakeToActive from any sleep depth
    (HypnosMachine.lastSleepAction' = ActWakeToActive implies
      HypnosMachine.obligations in HypnosMachine.obligations')
  )
}

assert NoLeakingPeripheralInSleep {
  always (
    (HypnosMachine.powerState in WarmSleep + DeepSleep implies no HypnosMachine.awakePeripherals) and
    (HypnosMachine.powerState = WarmSleep and HypnosMachine.autonomousSubsysOn = False implies
      no HypnosMachine.energizedRails) and
    -- Independent raw-relation rail oracle (never delegates to IdleAuditClean)
    (HypnosMachine.powerState = DeepSleep implies
      (no HypnosMachine.awakePeripherals and no HypnosMachine.energizedRails))
  )
}

assert PinReservationDisjointness {
  always (
    all c1, c2: PinClient |
      (c1 != c2 and some c1.(PinTable.clientPin) and c1.(PinTable.clientPin) != PinUnused)
      implies c1.(PinTable.clientPin) != c2.(PinTable.clientPin)
  )
}

-- Part B Non-Vacuous Multi-Step Witnesses (expected SAT)

pred WitnessNrf5xWarmSleepWithDutyDebt {
  HypnosMachine.family = Nrf5x and
  eventually (
    HypnosMachine.powerState = WarmSleep and
    Eu868DutyDebt in HypnosMachine.obligations and
    ActiveTimer in HypnosMachine.obligations and
    no HypnosMachine.awakePeripherals and
    after (
      HypnosMachine.lastSleepAction = ActWakeToActive and
      HypnosMachine.powerState = Active and
      Eu868DutyDebt in HypnosMachine.obligations and
      ActiveTimer in HypnosMachine.obligations
    )
  )
}

pred WitnessEsp32DeepSleepWithRtcFast {
  HypnosMachine.family = Esp32 and
  eventually (
    HypnosMachine.powerState = DeepSleep and
    Eu868DutyDebt in HypnosMachine.obligations and
    ActiveTimer in HypnosMachine.obligations and
    after (
      HypnosMachine.lastSleepAction = ActWakeToActive and
      HypnosMachine.powerState = Active and
      Eu868DutyDebt in HypnosMachine.obligations and
      ActiveTimer in HypnosMachine.obligations
    )
  )
}

pred WitnessNrf5xDeepSleepExternalWake {
  HypnosMachine.family = Nrf5x and
  eventually (
    HypnosMachine.powerState = DeepSleep and
    no HypnosMachine.obligations and
    UnconditionalExternalPin in HypnosMachine.wakeSources and
    after (
      HypnosMachine.lastSleepAction = ActWakeToActive and
      HypnosMachine.powerState = Active
    )
  )
}

pred WitnessActiveWithAwakePeripheralsAndRails {
  eventually (
    HypnosMachine.powerState = Active and
    some HypnosMachine.awakePeripherals and
    some HypnosMachine.energizedRails and
    after eventually (
      HypnosMachine.powerState = WarmSleep and
      no HypnosMachine.awakePeripherals and
      no HypnosMachine.energizedRails
    )
  )
}

pred WitnessPinUnusedSharedAndRealPinsDisjoint {
  eventually (
    some disj c1, c2, c3, c4: PinClient |
      c1.(PinTable.clientPin) = PinUnused and
      c2.(PinTable.clientPin) = PinUnused and
      c3.(PinTable.clientPin) != PinUnused and
      c4.(PinTable.clientPin) != PinUnused and
      c3.(PinTable.clientPin) != c4.(PinTable.clientPin)
  )
}

--------------------------------------------------------------------------------
-- Verification Commands
--------------------------------------------------------------------------------

-- Part A: Flash & BootLog checks (UNSAT) and witnesses (SAT)
check GoldenNeverErased             for 4 but 1..10 steps
check AlwaysOneValidReadableSector  for 4 but 1..10 steps
check PayloadBeforeHeaderCommit     for 4 but 1..10 steps
check NoPrematureInactiveReclaim    for 4 but 1..10 steps
check AtMostOneCommitPerHealthyBoot for 4 but 1..10 steps

run WitnessTornWritePreservesActive      for 4 but 1..10 steps
run WitnessRollbackAndFailedSectorCleanup for 4 but 1..9 steps
run WitnessTwoHealthyBootsTwoCommits     for 4 but 1..11 steps

-- Part B: Hypnos DeepSleep, Dormancy & Pin Disjointness checks (UNSAT) and witnesses (SAT)
check WakeCapableDeepSleepGating    for 4 but 1..8 steps
check NoLeakingPeripheralInSleep    for 4 but 1..8 steps
check PinReservationDisjointness    for 4 but 1..6 steps

run WitnessNrf5xWarmSleepWithDutyDebt        for 4 but 1..6 steps
run WitnessEsp32DeepSleepWithRtcFast         for 4 but 1..6 steps
run WitnessNrf5xDeepSleepExternalWake        for 4 but 1..5 steps
run WitnessActiveWithAwakePeripheralsAndRails for 4 but 1..7 steps
run WitnessPinUnusedSharedAndRealPinsDisjoint for 4 but 1..6 steps

-- Part C. A bank may contain independently valid blocks from different sleeps.
-- A recovery selects the entire declared schema from one published generation.
sig Stamp {}
one sig CheckpointBank {
  required: some RetainedObligation,
  published: lone Stamp,
  validRecord: RetainedObligation -> lone Stamp
}

pred AcceptCheckpoint {
  one CheckpointBank.published
  CheckpointBank.required in CheckpointBank.validRecord.(CheckpointBank.published)
}

assert CompleteCheckpoint {
  AcceptCheckpoint implies (
    all r: CheckpointBank.required |
      one r.(CheckpointBank.validRecord) and
      r.(CheckpointBank.validRecord) = CheckpointBank.published
  )
}

pred WitnessCompleteCheckpoint {
  AcceptCheckpoint
  some disj a, b: CheckpointBank.required | a != b
  some r: RetainedObligation - CheckpointBank.required |
    some r.(CheckpointBank.validRecord) - CheckpointBank.published
}

check CompleteCheckpoint for 4 but 1..4 steps
run WitnessCompleteCheckpoint for 4 but 1..4 steps
