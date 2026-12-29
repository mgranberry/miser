//! Zero-wildcard Quint ITF conformance replay for `formal/quint/hypnos_ble_adc_scavenging.qnt`
//! driving production `miser::scavenge::ScavengeSession` over real `SleepLock`, `LeaseSlot`,
//! `WakeScheduler<3>`, `BatterySamplerPolicy`, and `IdleSleepTracker`.

#![forbid(unsafe_code)]

mod common;

use common::itf::{assert_all_actions_covered, ExpectStep, ItfTrace};
use miser::scavenge::{
    AdcGuard, AdcTask, BatterySkipReason, DividerGuard, OcvGuard, PowerState, ScavengeConfig,
    ScavengeSession, WakeSource,
};
use miser::sleep_lock::SleepLock;
use std::collections::BTreeSet;

const EXPECTED_VARS: &[&str] = &[
    "power",
    "wakeMode",
    "adcTask",
    "noLightSleepLocks",
    "noDeepSleepLocks",
    "dividerEnabled",
    "bleConnected",
    "bleHeadroom",
    "panelLoadActive",
    "extLoadActive",
    "droopHoldoffTicks",
    "battDue",
    "battPrio",
    "wdtFed",
    "idleTicks",
    "lastAction",
];

const EXPECTED_ACTIONS: &[&str] = &[
    "ActInit",
    "ActTickSettled",
    "ActBleConnect",
    "ActBleDisconnectOpportunity",
    "ActBeginPanelStartForcedWake",
    "ActEndPanelLoad",
    "ActStartExtLoad",
    "ActEndExtLoad",
    "ActEnterBleSlotOpportunity",
    "ActEnterIdleTimerWake",
    "ActStartLadderAdcWithOverlapRcCal",
    "ActStartLadderAdcBusyNoRcCal",
    "ActFinishLadderAdcShrinkHeadroom",
    "ActFinishLadderAdcKeepHeadroom",
    "ActBeginSwitchedAdc",
    "ActFinishSwitchedAdc",
    "ActRunExemptWdtTightHeadroom",
    "ActSkipBatteryTightBleHeadroom",
    "ActSkipBatteryLoadDroopHoldoff",
    "ActBeginIdleBatteryDividerSettle",
    "ActAbortBatteryAdcCleanly",
    "ActFinishIdleBatterySample",
    "ActReturnToLightSleep",
    "ActEnterTimedDeepSleep",
];

const US_PER_UNIT: u32 = 1;

fn parse_power(tag: &str) -> PowerState {
    match tag {
        "CpuAwake" => PowerState::CpuAwake,
        "LightSleep" => PowerState::LightSleep,
        "DeepSleep" => PowerState::DeepSleep,
        other => panic!("unknown Quint PowerState `{other}`"),
    }
}

fn parse_wake_mode(tag: &str) -> WakeSource {
    match tag {
        "WakeNone" => WakeSource::None,
        "WakeBleSlot" => WakeSource::BleSlot,
        "WakePanelStart" => WakeSource::PanelStart,
        "WakeIdleTimer" => WakeSource::IdleTimer,
        other => panic!("unknown Quint WakePhaseMode `{other}`"),
    }
}

fn parse_adc_task(tag: &str) -> AdcTask {
    match tag {
        "AdcNone" => AdcTask::None,
        "AdcLadder" => AdcTask::Ladder,
        "AdcSwitchedPin" => AdcTask::SwitchedPin,
        "AdcBatteryOcv" => AdcTask::BatteryOcv,
        other => panic!("unknown Quint AdcTask `{other}`"),
    }
}

#[test]
fn hypnos_ble_adc_scavenging_itf_conformance_replay() {
    let trace = ItfTrace::load_checked_in("hypnos_ble_adc_scavenging.itf.json");
    trace.assert_vars(EXPECTED_VARS);

    let lock = SleepLock::new();
    let cfg = ScavengeConfig {
        tick_ms: 1_000,
        post_load_holdoff_ticks: 1,
        base_batt_prio: 253,
        req_ble_headroom_us: 2 * US_PER_UNIT,
        idle_deep_sleep_ticks: 2,
        batt_ema_shift: 2,
    };
    let mut session = ScavengeSession::new(&lock, cfg);
    let mut ladder_guard: Option<AdcGuard<'_>> = None;
    let mut divider_guard: Option<DividerGuard<'_>> = None;
    let mut ocv_guard: Option<OcvGuard<'_>> = None;
    let mut ext_seq: u16 = 0;
    let mut visited = BTreeSet::new();

    for (step, st) in trace.states.iter().enumerate() {
        let action = st.field("lastAction").as_tag();
        visited.insert(action.to_string());
        let expect = ExpectStep::new(&trace.name, step, action);

        let headroom_us = st.field("bleHeadroom").as_u32() * US_PER_UNIT;

        match action {
            "ActInit" => assert_eq!(step, 0),
            "ActTickSettled" => {
                assert!(
                    session.tick_settled(headroom_us),
                    "step {step}: tick_settled failed"
                );
            }
            "ActBleConnect" => {
                assert!(
                    session.on_ble_connect().expect("lock capacity"),
                    "step {step}: on_ble_connect failed"
                );
            }
            "ActBleDisconnectOpportunity" => {
                assert!(
                    session
                        .on_ble_disconnect_opportunity(headroom_us)
                        .expect("lock capacity"),
                    "step {step}: on_ble_disconnect_opportunity failed"
                );
            }
            "ActBeginPanelStartForcedWake" => {
                assert!(
                    session
                        .begin_panel_start(headroom_us)
                        .expect("lock capacity"),
                    "step {step}: begin_panel_start failed"
                );
            }
            "ActEndPanelLoad" => {
                assert!(
                    session.end_panel_load(),
                    "step {step}: end_panel_load failed"
                );
            }
            "ActStartExtLoad" => {
                ext_seq = ext_seq.wrapping_add(1);
                session.sync_external_load(true, ext_seq);
            }
            "ActEndExtLoad" => {
                ext_seq = ext_seq.wrapping_add(1);
                session.sync_external_load(false, ext_seq);
            }
            "ActEnterBleSlotOpportunity" => {
                assert!(
                    session.enter_ble_slot(headroom_us).expect("lock capacity"),
                    "step {step}: enter_ble_slot failed"
                );
            }
            "ActEnterIdleTimerWake" => {
                assert!(
                    session
                        .enter_idle_timer(headroom_us)
                        .expect("lock capacity"),
                    "step {step}: enter_idle_timer failed"
                );
            }
            "ActStartLadderAdcWithOverlapRcCal" => {
                let g = session
                    .begin_ladder_adc()
                    .expect("lock capacity")
                    .expect("ladder adc guard");
                assert!(
                    g.overlap_rc_cal(),
                    "step {step}: expected overlap_rc_cal == true"
                );
                ladder_guard = Some(g);
            }
            "ActStartLadderAdcBusyNoRcCal" => {
                let g = session
                    .begin_ladder_adc()
                    .expect("lock capacity")
                    .expect("ladder adc guard");
                assert!(
                    !g.overlap_rc_cal(),
                    "step {step}: expected overlap_rc_cal == false"
                );
                ladder_guard = Some(g);
            }
            "ActFinishLadderAdcShrinkHeadroom" | "ActFinishLadderAdcKeepHeadroom" => {
                let g = ladder_guard.take().expect("active ladder guard");
                session.finish_ladder_adc(g, headroom_us).unwrap();
            }
            "ActBeginSwitchedAdc" => {
                let g = session
                    .begin_switched_adc()
                    .expect("lock capacity")
                    .expect("divider guard");
                divider_guard = Some(g);
            }
            "ActFinishSwitchedAdc" => {
                let g = divider_guard.take().expect("active divider guard");
                session.finish_switched_adc(g).unwrap();
            }
            "ActRunExemptWdtTightHeadroom" => {
                assert!(
                    session.run_exempt_wdt(),
                    "step {step}: run_exempt_wdt failed"
                );
            }
            "ActSkipBatteryTightBleHeadroom" => {
                assert_eq!(
                    session.try_begin_battery_ocv().unwrap_err(),
                    BatterySkipReason::TightBleHeadroom,
                    "step {step}: expected TightBleHeadroom"
                );
            }
            "ActSkipBatteryLoadDroopHoldoff" => {
                assert_eq!(
                    session.try_begin_battery_ocv().unwrap_err(),
                    BatterySkipReason::LoadDroopHoldoff,
                    "step {step}: expected LoadDroopHoldoff"
                );
            }
            "ActBeginIdleBatteryDividerSettle" => {
                let g = session
                    .try_begin_battery_ocv()
                    .expect("expected OcvGuard in quiet idle window");
                ocv_guard = Some(g);
            }
            "ActAbortBatteryAdcCleanly" => {
                let g = ocv_guard.take().expect("active OcvGuard");
                session.abort_battery_ocv(g).unwrap();
            }
            "ActFinishIdleBatterySample" => {
                let g = ocv_guard.take().expect("active OcvGuard");
                let mv = session.finish_battery_ocv(g, 3_950).unwrap();
                assert!(mv.is_some(), "step {step}: expected settled OCV reading");
            }
            "ActReturnToLightSleep" => {
                assert!(
                    session.return_to_light_sleep(),
                    "step {step}: return_to_light_sleep failed"
                );
            }
            "ActEnterTimedDeepSleep" => {
                assert!(
                    session.try_enter_deep_sleep(),
                    "step {step}: try_enter_deep_sleep failed"
                );
            }
            other => panic!("unhandled Quint action in hypnos_ble_adc_scavenging: `{other}`"),
        }

        // Verify every single Quint state variable against real `ScavengeSession`.
        assert_eq!(
            session.power(),
            parse_power(st.field("power").as_tag()),
            "step {step} ({action}): power"
        );
        assert_eq!(
            session.wake_source(),
            parse_wake_mode(st.field("wakeMode").as_tag()),
            "step {step} ({action}): wakeMode"
        );
        assert_eq!(
            session.adc_task(),
            parse_adc_task(st.field("adcTask").as_tag()),
            "step {step} ({action}): adcTask"
        );
        assert_eq!(
            u32::from(session.no_light_sleep_locks()),
            st.field("noLightSleepLocks").as_u32(),
            "step {step} ({action}): noLightSleepLocks"
        );
        assert_eq!(
            u32::from(session.no_deep_sleep_locks()),
            st.field("noDeepSleepLocks").as_u32(),
            "step {step} ({action}): noDeepSleepLocks"
        );
        assert_eq!(
            session.divider_enabled(),
            st.field("dividerEnabled").as_bool(),
            "step {step} ({action}): dividerEnabled"
        );
        assert_eq!(
            session.ble_connected(),
            st.field("bleConnected").as_bool(),
            "step {step} ({action}): bleConnected"
        );
        assert_eq!(
            session.ble_headroom_us() / US_PER_UNIT,
            st.field("bleHeadroom").as_u32(),
            "step {step} ({action}): bleHeadroom"
        );
        assert_eq!(
            session.panel_load_active(),
            st.field("panelLoadActive").as_bool(),
            "step {step} ({action}): panelLoadActive"
        );
        assert_eq!(
            session.external_load_active(),
            st.field("extLoadActive").as_bool(),
            "step {step} ({action}): extLoadActive"
        );
        assert_eq!(
            session.heavy_load_active(),
            st.field("panelLoadActive").as_bool() || st.field("extLoadActive").as_bool(),
            "step {step} ({action}): heavyLoadActive"
        );
        assert_eq!(
            session.droop_holdoff_ticks(),
            st.field("droopHoldoffTicks").as_u8(),
            "step {step} ({action}): droopHoldoffTicks"
        );
        assert_eq!(
            session.batt_due(),
            st.field("battDue").as_bool(),
            "step {step} ({action}): battDue"
        );
        assert_eq!(
            session.batt_prio(),
            st.field("battPrio").as_u8(),
            "step {step} ({action}): battPrio"
        );
        assert_eq!(
            session.wdt_fed(),
            st.field("wdtFed").as_bool(),
            "step {step} ({action}): wdtFed"
        );
        assert_eq!(
            session.idle_ticks(),
            st.field("idleTicks").as_u8(),
            "step {step} ({action}): idleTicks"
        );

        expect.verified();
    }

    assert!(ladder_guard.is_none());
    assert!(divider_guard.is_none());
    assert!(ocv_guard.is_none());
    assert!(session.teardown());
    assert_all_actions_covered(&trace.name, &visited, EXPECTED_ACTIONS);
}

/// Supplemental deterministic coverage for `ScavengeSession` rejection paths,
/// cooperative `sync_external_load`, and `teardown` cleanup.
#[test]
fn hypnos_ble_adc_scavenging_itf_negative_and_cooperative_paths() {
    let lock = SleepLock::new();
    let mut s = ScavengeSession::new(&lock, ScavengeConfig::DEFAULT);

    // Negative preconditions while in LightSleep.
    assert!(!s.end_panel_load());
    assert!(s.begin_ladder_adc().unwrap().is_none());
    assert!(s.begin_switched_adc().unwrap().is_none());
    assert!(!s.run_exempt_wdt());
    assert_eq!(
        s.try_begin_battery_ocv().unwrap_err(),
        BatterySkipReason::NotAwake
    );
    assert!(!s.return_to_light_sleep());
    assert!(!s.try_enter_deep_sleep());
    assert!(s.can_sample_ocv());
    assert!(s.battery().can_sample(0));
    assert!(s.scheduler().is_due(0, 0));

    // Cooperative external load sync + clean teardown.
    s.sync_external_load(true, 1);
    assert!(!s.can_sample_ocv());
    s.sync_external_load(true, 1); // idempotent
    assert!(s.enter_ble_slot(3_000).unwrap());
    assert!(!s.tick_settled(3_000)); // cannot tick while awake
    assert!(!s.on_ble_connect().unwrap());
    assert!(!s.on_ble_disconnect_opportunity(3_000).unwrap());
    assert!(!s.enter_ble_slot(3_000).unwrap());
    assert!(!s.begin_panel_start(3_000).unwrap());
    assert!(!s.enter_idle_timer(3_000).unwrap());

    let g = s.begin_switched_adc().unwrap().unwrap();
    assert!(s.begin_ladder_adc().unwrap().is_none());
    assert!(s.begin_switched_adc().unwrap().is_none());
    s.finish_switched_adc(g).unwrap();

    s.sync_external_load(false, 1);
    assert!(!s.heavy_load_active());
    assert_eq!(s.droop_holdoff_ticks(), 1);
    assert!(s.return_to_light_sleep());
    assert!(s.on_ble_connect().unwrap());
    assert!(s.teardown());
    assert_eq!(s.no_light_sleep_locks(), 0);
    assert_eq!(s.no_deep_sleep_locks(), 0);
}
