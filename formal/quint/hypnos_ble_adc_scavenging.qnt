// HYP-10: Hypnos + Rodie BLE wake-slot scavenging, ESP32-C3 `NoLightSleep`-guarded SAR ADC,
// decoupled switched-divider guard (`DividerGuard`), panel-start forced-awake overlap, and
// droop-free idle-window OCV battery sampling.
//
// Models the real `ScavengeSession` (`SleepLock` + `LeaseSlot` + `WakeScheduler` +
// `BatterySamplerPolicy` + `IdleSleepTracker`) & `HypnosRunner` loop (`xteink-x4` & `od-nrf`):
// 1. Any SAR ADC conversion (`AdcLadder`, `AdcSwitchedPin`, or `AdcBatteryOcv`) MUST hold a
//    `NoLightSleep` lock (`WakeLock` / `SleepLevel::Light`) so ESP32-C3 auto light-sleep
//    cannot power down the digital/APB domain mid-conversion.
// 2. `DividerGuard` (`dividerEnabled`) is decoupled from quiet-window OCV policy: switched-divider
//    ADC reads (`AdcSwitchedPin`) may execute under heavy load as long as `NoLightSleep` is held
//    and never leak `dividerEnabled` on finish/sleep, whereas OCV battery sampling (`AdcBatteryOcv`)
//    additionally enforces `BatterySamplerPolicy` (`!heavyLoadActive && droopHoldoffTicks == 0`)
//    and live BLE guard headroom (`bleHeadroom >= REQ_BLE_HEADROOM`).
// 3. BLE wake slots (`WakeBleSlot`) and panel-start/refresh waits (`WakePanelStart`) provide
//    forced-awake scavenging windows for resistor-ladder / pin ADC reads and overlapped `RC_CAL`,
//    re-checking live BLE guard headroom before `PostWake` hooks (`HookWdt` exempt; `HookBattery`
//    ages priority up to `MAX_AGED_PRIO = 254` with saturating clamp).
module hypnos_ble_adc_scavenging {
  type PowerState = CpuAwake | LightSleep | DeepSleep
  type WakePhaseMode = WakeNone | WakeBleSlot | WakePanelStart | WakeIdleTimer
  type AdcTask = AdcNone | AdcLadder | AdcSwitchedPin | AdcBatteryOcv

  type ScavengeAction =
    | ActInit
    | ActTickSettled
    | ActBleConnect
    | ActBleDisconnectOpportunity
    | ActBeginPanelStartForcedWake
    | ActEndPanelLoad
    | ActStartExtLoad
    | ActEndExtLoad
    | ActEnterBleSlotOpportunity
    | ActEnterIdleTimerWake
    | ActStartLadderAdcWithOverlapRcCal
    | ActStartLadderAdcBusyNoRcCal
    | ActFinishLadderAdcShrinkHeadroom
    | ActFinishLadderAdcKeepHeadroom
    | ActBeginSwitchedAdc
    | ActFinishSwitchedAdc
    | ActRunExemptWdtTightHeadroom
    | ActSkipBatteryTightBleHeadroom
    | ActSkipBatteryLoadDroopHoldoff
    | ActBeginIdleBatteryDividerSettle
    | ActAbortBatteryAdcCleanly
    | ActFinishIdleBatterySample
    | ActReturnToLightSleep
    | ActEnterTimedDeepSleep

  pure val POST_LOAD_HOLDOFF = 1
  pure val MAX_AGED_PRIO = 254
  // Starts at 253 so two tight-headroom skips prove both increment (`253 -> 254`)
  // and saturating clamp (`254 -> 254`) in the checked-in witness trace.
  pure val BASE_BATT_PRIO = 253
  pure val REQ_BLE_HEADROOM = 2
  pure val IDLE_DEEP_SLEEP_TICKS = 2

  var power: PowerState
  var wakeMode: WakePhaseMode
  var adcTask: AdcTask
  var noLightSleepLocks: int
  var noDeepSleepLocks: int
  var dividerEnabled: bool
  var bleConnected: bool
  var bleHeadroom: int
  var panelLoadActive: bool
  var extLoadActive: bool
  var droopHoldoffTicks: int
  var battDue: bool
  var battPrio: int
  var wdtFed: bool
  var idleTicks: int
  var lastAction: ScavengeAction

  pure def heavyLoad(p: bool, e: bool): bool = p or e

  pure def canSampleOcv(loadOn: bool, holdoff: int): bool =
    not(loadOn) and holdoff == 0

  pure def agePriority(p: int): int =
    if (p + 1 > MAX_AGED_PRIO) MAX_AGED_PRIO else p + 1

  action init = all {
    power' = LightSleep,
    wakeMode' = WakeNone,
    adcTask' = AdcNone,
    noLightSleepLocks' = 0,
    noDeepSleepLocks' = 0,
    dividerEnabled' = false,
    bleConnected' = false,
    bleHeadroom' = 3,
    panelLoadActive' = false,
    extLoadActive' = false,
    droopHoldoffTicks' = 0,
    battDue' = true,
    battPrio' = BASE_BATT_PRIO,
    wdtFed' = false,
    idleTicks' = 0,
    lastAction' = ActInit,
  }

  action tickSettled = {
    val loadOn = heavyLoad(panelLoadActive, extLoadActive)
    all {
      power == LightSleep,
      adcTask == AdcNone,
      power' = power,
      wakeMode' = wakeMode,
      adcTask' = adcTask,
      noLightSleepLocks' = noLightSleepLocks,
      noDeepSleepLocks' = noDeepSleepLocks,
      dividerEnabled' = dividerEnabled,
      bleConnected' = bleConnected,
      bleHeadroom' = 3,
      panelLoadActive' = panelLoadActive,
      extLoadActive' = extLoadActive,
      droopHoldoffTicks' = if (not(loadOn) and droopHoldoffTicks > 0) droopHoldoffTicks - 1 else droopHoldoffTicks,
      battDue' = true,
      battPrio' = battPrio,
      wdtFed' = wdtFed,
      idleTicks' = if (not(bleConnected) and not(loadOn) and idleTicks < IDLE_DEEP_SLEEP_TICKS) idleTicks + 1 else idleTicks,
      lastAction' = ActTickSettled,
    }
  }

  action bleConnect = all {
    power == LightSleep,
    not(bleConnected),
    power' = LightSleep,
    wakeMode' = WakeNone,
    adcTask' = AdcNone,
    noLightSleepLocks' = 0,
    noDeepSleepLocks' = noDeepSleepLocks + 1,
    dividerEnabled' = false,
    bleConnected' = true,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = 0,
    lastAction' = ActBleConnect,
  }

  action bleDisconnectOpportunity(headroom: int): bool = all {
    power == LightSleep,
    bleConnected,
    noDeepSleepLocks > 0,
    power' = CpuAwake,
    wakeMode' = WakeBleSlot,
    adcTask' = AdcNone,
    noLightSleepLocks' = 1,
    noDeepSleepLocks' = noDeepSleepLocks - 1,
    dividerEnabled' = false,
    bleConnected' = false,
    bleHeadroom' = headroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = false,
    idleTicks' = 0,
    lastAction' = ActBleDisconnectOpportunity,
  }

  action enterBleSlotOpportunity(headroom: int): bool = all {
    power == LightSleep,
    wakeMode == WakeNone,
    power' = CpuAwake,
    wakeMode' = WakeBleSlot,
    adcTask' = AdcNone,
    noLightSleepLocks' = 1,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = headroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = false,
    idleTicks' = idleTicks,
    lastAction' = ActEnterBleSlotOpportunity,
  }

  action beginPanelStartForcedWake(headroom: int): bool = all {
    power == LightSleep,
    wakeMode == WakeNone,
    not(panelLoadActive),
    power' = CpuAwake,
    wakeMode' = WakePanelStart,
    adcTask' = AdcNone,
    noLightSleepLocks' = 1,
    noDeepSleepLocks' = noDeepSleepLocks + 1,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = headroom,
    panelLoadActive' = true,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = POST_LOAD_HOLDOFF,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = false,
    idleTicks' = 0,
    lastAction' = ActBeginPanelStartForcedWake,
  }

  action endPanelLoad = all {
    panelLoadActive,
    adcTask == AdcNone,
    noDeepSleepLocks > 0,
    power' = power,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks,
    noDeepSleepLocks' = noDeepSleepLocks - 1,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = false,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = POST_LOAD_HOLDOFF,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = 0,
    lastAction' = ActEndPanelLoad,
  }

  action startExtLoad = all {
    not(extLoadActive),
    power != DeepSleep,
    adcTask == AdcNone,
    power' = power,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = true,
    droopHoldoffTicks' = POST_LOAD_HOLDOFF,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = 0,
    lastAction' = ActStartExtLoad,
  }

  action endExtLoad = all {
    extLoadActive,
    power != DeepSleep,
    adcTask == AdcNone,
    power' = power,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = false,
    droopHoldoffTicks' = POST_LOAD_HOLDOFF,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = 0,
    lastAction' = ActEndExtLoad,
  }

  action enterIdleTimerWake(headroom: int): bool = all {
    power == LightSleep,
    wakeMode == WakeNone,
    not(heavyLoad(panelLoadActive, extLoadActive)),
    power' = CpuAwake,
    wakeMode' = WakeIdleTimer,
    adcTask' = AdcNone,
    noLightSleepLocks' = 1,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = headroom,
    panelLoadActive' = false,
    extLoadActive' = false,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = false,
    idleTicks' = idleTicks,
    lastAction' = ActEnterIdleTimerWake,
  }

  action startLadderAdc: bool = {
    val canOverlapRc = not(heavyLoad(panelLoadActive, extLoadActive)) and bleHeadroom >= REQ_BLE_HEADROOM
    all {
      power == CpuAwake,
      wakeMode != WakeNone,
      adcTask == AdcNone,
      power' = CpuAwake,
      wakeMode' = wakeMode,
      adcTask' = AdcLadder,
      noLightSleepLocks' = noLightSleepLocks + 1,
      noDeepSleepLocks' = noDeepSleepLocks,
      dividerEnabled' = false,
      bleConnected' = bleConnected,
      bleHeadroom' = bleHeadroom,
      panelLoadActive' = panelLoadActive,
      extLoadActive' = extLoadActive,
      droopHoldoffTicks' = droopHoldoffTicks,
      battDue' = battDue,
      battPrio' = battPrio,
      wdtFed' = wdtFed,
      idleTicks' = idleTicks,
      lastAction' = if (canOverlapRc) ActStartLadderAdcWithOverlapRcCal else ActStartLadderAdcBusyNoRcCal,
    }
  }

  action finishLadderAdc(shrinkHeadroom: bool): bool = all {
    power == CpuAwake,
    adcTask == AdcLadder,
    noLightSleepLocks >= 2,
    power' = CpuAwake,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks - 1,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = if (shrinkHeadroom) 1 else bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = if (shrinkHeadroom) ActFinishLadderAdcShrinkHeadroom else ActFinishLadderAdcKeepHeadroom,
  }

  // Decoupled switched-divider ADC read (`DividerGuard` / `run_divider_adc_guarded`):
  // allowed outside quiet windows (even under heavy load!), requiring ONLY `NoLightSleep`
  // and never updating settled OCV battery estimates.
  action beginSwitchedAdc = all {
    power == CpuAwake,
    wakeMode != WakeNone,
    adcTask == AdcNone,
    power' = CpuAwake,
    wakeMode' = wakeMode,
    adcTask' = AdcSwitchedPin,
    noLightSleepLocks' = noLightSleepLocks + 1,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = true,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = ActBeginSwitchedAdc,
  }

  action finishSwitchedAdc = all {
    power == CpuAwake,
    adcTask == AdcSwitchedPin,
    dividerEnabled,
    noLightSleepLocks >= 2,
    power' = CpuAwake,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks - 1,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = ActFinishSwitchedAdc,
  }

  action runExemptWdt = all {
    power == CpuAwake,
    adcTask == AdcNone,
    not(wdtFed),
    bleHeadroom < REQ_BLE_HEADROOM,
    power' = CpuAwake,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = true,
    idleTicks' = idleTicks,
    lastAction' = ActRunExemptWdtTightHeadroom,
  }

  action skipBatteryTightHeadroom = all {
    power == CpuAwake,
    adcTask == AdcNone,
    battDue,
    bleHeadroom < REQ_BLE_HEADROOM,
    power' = CpuAwake,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = false,
    battPrio' = agePriority(battPrio),
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = ActSkipBatteryTightBleHeadroom,
  }

  action skipBatteryLoadDroop = all {
    power == CpuAwake,
    adcTask == AdcNone,
    battDue,
    bleHeadroom >= REQ_BLE_HEADROOM,
    not(canSampleOcv(heavyLoad(panelLoadActive, extLoadActive), droopHoldoffTicks)),
    power' = CpuAwake,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = false,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = ActSkipBatteryLoadDroopHoldoff,
  }

  action beginBatteryDividerSettle = all {
    power == CpuAwake,
    adcTask == AdcNone,
    battDue,
    bleHeadroom >= REQ_BLE_HEADROOM,
    canSampleOcv(heavyLoad(panelLoadActive, extLoadActive), droopHoldoffTicks),
    power' = CpuAwake,
    wakeMode' = wakeMode,
    adcTask' = AdcBatteryOcv,
    noLightSleepLocks' = noLightSleepLocks + 1,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = true,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = false,
    extLoadActive' = false,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = false,
    battPrio' = BASE_BATT_PRIO,
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = ActBeginIdleBatteryDividerSettle,
  }

  action abortBatteryAdcCleanly = all {
    power == CpuAwake,
    adcTask == AdcBatteryOcv,
    dividerEnabled,
    noLightSleepLocks >= 2,
    power' = CpuAwake,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks - 1,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = true,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = ActAbortBatteryAdcCleanly,
  }

  action finishIdleBatterySample = all {
    power == CpuAwake,
    adcTask == AdcBatteryOcv,
    dividerEnabled,
    noLightSleepLocks >= 2,
    not(heavyLoad(panelLoadActive, extLoadActive)),
    power' = CpuAwake,
    wakeMode' = wakeMode,
    adcTask' = AdcNone,
    noLightSleepLocks' = noLightSleepLocks - 1,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = false,
    extLoadActive' = false,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = false,
    battPrio' = BASE_BATT_PRIO,
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = ActFinishIdleBatterySample,
  }

  action returnToLightSleep = all {
    power == CpuAwake,
    adcTask == AdcNone,
    not(dividerEnabled),
    noLightSleepLocks == 1,
    power' = LightSleep,
    wakeMode' = WakeNone,
    adcTask' = AdcNone,
    noLightSleepLocks' = 0,
    noDeepSleepLocks' = noDeepSleepLocks,
    dividerEnabled' = false,
    bleConnected' = bleConnected,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = panelLoadActive,
    extLoadActive' = extLoadActive,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = battDue,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = ActReturnToLightSleep,
  }

  action enterTimedDeepSleep = all {
    power == LightSleep,
    adcTask == AdcNone,
    not(dividerEnabled),
    noLightSleepLocks == 0,
    noDeepSleepLocks == 0,
    not(bleConnected),
    not(heavyLoad(panelLoadActive, extLoadActive)),
    idleTicks >= IDLE_DEEP_SLEEP_TICKS,
    power' = DeepSleep,
    wakeMode' = WakeNone,
    adcTask' = AdcNone,
    noLightSleepLocks' = 0,
    noDeepSleepLocks' = 0,
    dividerEnabled' = false,
    bleConnected' = false,
    bleHeadroom' = bleHeadroom,
    panelLoadActive' = false,
    extLoadActive' = false,
    droopHoldoffTicks' = droopHoldoffTicks,
    battDue' = false,
    battPrio' = battPrio,
    wdtFed' = wdtFed,
    idleTicks' = idleTicks,
    lastAction' = ActEnterTimedDeepSleep,
  }

  action step = any {
    tickSettled,
    bleConnect,
    { nondet headroom = oneOf(Set(1, 3)); bleDisconnectOpportunity(headroom) },
    { nondet headroom = oneOf(Set(1, 3)); beginPanelStartForcedWake(headroom) },
    endPanelLoad,
    startExtLoad,
    endExtLoad,
    { nondet headroom = oneOf(Set(1, 3)); enterBleSlotOpportunity(headroom) },
    { nondet headroom = oneOf(Set(1, 3)); enterIdleTimerWake(headroom) },
    startLadderAdc,
    { nondet shrink = oneOf(Set(true, false)); finishLadderAdc(shrink) },
    beginSwitchedAdc,
    finishSwitchedAdc,
    runExemptWdt,
    skipBatteryTightHeadroom,
    skipBatteryLoadDroop,
    beginBatteryDividerSettle,
    abortBatteryAdcCleanly,
    finishIdleBatterySample,
    returnToLightSleep,
    enterTimedDeepSleep,
  }

  // ESP32-C3 SAR ADC safety: ADC is NEVER active unless CPU is forced awake with `NoLightSleep` held.
  val inv_adc_holds_no_light_sleep =
    (adcTask != AdcNone) implies (power == CpuAwake and noLightSleepLocks >= 2)

  // Exact sleep-lock refcount balance across runner, ADC, BLE connection, and panel load.
  val inv_lock_refcount_exact = all {
    noLightSleepLocks == (if (power == CpuAwake) 1 else 0) + (if (adcTask != AdcNone) 1 else 0),
    noDeepSleepLocks == (if (bleConnected) 1 else 0) + (if (panelLoadActive) 1 else 0),
  }

  // `< 1 uA` divider hygiene: switched divider is ONLY enabled while `DividerGuard` is active
  // (`AdcSwitchedPin` or `AdcBatteryOcv`), never leaking on finish, abort, or sleep.
  val inv_divider_never_leaks =
    dividerEnabled == (adcTask == AdcSwitchedPin or adcTask == AdcBatteryOcv)

  // LightSleep & DeepSleep never enter with an active ADC conversion, divider, or light-sleep lock.
  val inv_sleep_locks_respected = all {
    (power != CpuAwake) implies (noLightSleepLocks == 0 and adcTask == AdcNone and not(dividerEnabled) and wakeMode == WakeNone),
    (power == DeepSleep) implies (noDeepSleepLocks == 0 and not(bleConnected) and not(heavyLoad(panelLoadActive, extLoadActive)) and idleTicks >= IDLE_DEEP_SLEEP_TICKS),
  }

  // Non-exempt hooks (`RC_CAL` overlap and `HOOK_BATTERY` OCV) never launch under tight BLE headroom.
  val inv_ble_headroom_protected = all {
    Set(ActStartLadderAdcWithOverlapRcCal, ActBeginIdleBatteryDividerSettle).contains(lastAction)
      implies (bleHeadroom >= REQ_BLE_HEADROOM),
    BASE_BATT_PRIO <= battPrio and battPrio <= MAX_AGED_PRIO,
  }

  // OCV battery sampling is strictly immune to active panel/external load and post-load droop holdoff.
  val inv_ocv_droop_immunity =
    Set(ActBeginIdleBatteryDividerSettle, ActFinishIdleBatterySample).contains(lastAction) implies (
      not(heavyLoad(panelLoadActive, extLoadActive)) and droopHoldoffTicks == 0
    )

  // Overlapped RC calibration never measures while EITHER panel or external load is active.
  val inv_rc_cal_clean_window =
    (lastAction == ActStartLadderAdcWithOverlapRcCal) implies not(heavyLoad(panelLoadActive, extLoadActive))

  val inv_all = all {
    inv_adc_holds_no_light_sleep,
    inv_lock_refcount_exact,
    inv_divider_never_leaks,
    inv_sleep_locks_respected,
    inv_ble_headroom_protected,
    inv_ocv_droop_immunity,
    inv_rc_cal_clean_window,
  }

  temporal fairAdcGuardRelease = (
    always(eventually(
      adcTask == AdcNone
      or lastAction == ActFinishLadderAdcShrinkHeadroom
      or lastAction == ActFinishLadderAdcKeepHeadroom
      or lastAction == ActFinishSwitchedAdc
      or lastAction == ActFinishIdleBatterySample
      or lastAction == ActAbortBatteryAdcCleanly
    ))
  ) implies always(adcTask != AdcNone implies eventually(adcTask == AdcNone and not(dividerEnabled)))

  run fullCoverageWitness = init
    // 1. Overlapping external load + panel-start / EPD init: neither load can prematurely
    //    clear the other; scavenge ladder ADC + decoupled `DividerGuard` under `NoLightSleep`,
    //    then drop back to `LightSleep` WHILE loads are still in flight!
    .then(startExtLoad)
    .then(beginPanelStartForcedWake(3))
    .then(endExtLoad)
    .then(startLadderAdc)
    .then(finishLadderAdc(false))
    .then(beginSwitchedAdc)
    .then(finishSwitchedAdc)
    .then(skipBatteryLoadDroop)
    .then(startExtLoad)
    .then(returnToLightSleep)
    .then(endPanelLoad)
    .then(tickSettled)
    .then(endExtLoad)
    // 2. BLE connection + disconnect opportunity: ladder ADC overlaps `HOOK_RC_CAL`, then
    //    shrunk BLE headroom runs exempt `HOOK_WDT` and skips/ages `HOOK_BATTERY` up to 254 clamp!
    .then(bleConnect)
    .then(bleDisconnectOpportunity(3))
    .then(startLadderAdc)
    .then(finishLadderAdc(true))
    .then(runExemptWdt)
    .then(returnToLightSleep)
    .then(tickSettled)
    .then(enterBleSlotOpportunity(1))
    .then(skipBatteryTightHeadroom)
    .then(returnToLightSleep)
    .then(tickSettled)
    .then(enterBleSlotOpportunity(1))
    .then(skipBatteryTightHeadroom)
    .then(returnToLightSleep)
    // 3. Periodic idle-window wake after post-load holdoff has settled (`droopHoldoffTicks == 0`):
    //    exercise mid-settle abort cleanup (`batt_en` off!), then clean OCV sample -> DeepSleep!
    .then(tickSettled)
    .then(enterIdleTimerWake(3))
    .then(beginBatteryDividerSettle)
    .then(abortBatteryAdcCleanly)
    .then(beginBatteryDividerSettle)
    .then(finishIdleBatterySample)
    .then(returnToLightSleep)
    .then(enterTimedDeepSleep)
    .expect(power == DeepSleep and not(dividerEnabled) and not(panelLoadActive) and not(extLoadActive))
}
