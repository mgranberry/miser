extern crate std;

use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll, Waker};
use embassy_futures::block_on;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant};
use embedded_storage::nor_flash::{
    ErrorType, NorFlash as SyncNorFlash, NorFlashError, NorFlashErrorKind,
    ReadNorFlash as SyncReadNorFlash,
};
use embedded_storage_async::nor_flash::{
    NorFlash as AsyncNorFlash, ReadNorFlash as AsyncReadNorFlash,
};
use miser::battery::BatteryChemistry;
use miser::sleep_lock::SleepLock;
use miser::storage::{
    ConfigLoadChoice, InMemoryNorFlash, PersistentConfigStore, StorageError, SECTOR_SIZE,
    SLOT_HEADER_LEN, STORE_SECTORS,
};
use miser::wake_hooks::{HookSpec, WakePhase};

use crate::claim::SharedClaimWindow;
use crate::flash::{AsyncNorFlashAdapter, AsyncPersistentConfigStore, SyncNorFlashAdapter};
use crate::runner::{
    run_divider_adc_guarded, scavenge_while_awake, wait_for_deep_sleep_window, HypnosRunner,
};
use miser::handoff::{Boot, Ready};
use miser::rtc_margin::{Confidence, Coverage, RtcMarginEstimator, RtcPolicy};

fn boot_records() -> (RtcMarginEstimator,) {
    (RtcMarginEstimator::new(RtcPolicy {
        coverage: Coverage::P99,
        confidence: Confidence::C95,
    }),)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct MockErr;
impl NorFlashError for MockErr {
    fn kind(&self) -> NorFlashErrorKind {
        NorFlashErrorKind::Other
    }
}

struct MockFlash<const SECTORS: usize> {
    bytes: std::vec::Vec<u8>,
    write_calls: usize,
    tear_after_ops: Option<usize>,
}

impl<const SECTORS: usize> MockFlash<SECTORS> {
    fn new() -> Self {
        Self {
            bytes: std::vec![0xFFu8; SECTORS * SECTOR_SIZE],
            write_calls: 0,
            tear_after_ops: None,
        }
    }

    fn check_tear(&mut self) -> Result<(), MockErr> {
        match self.tear_after_ops {
            None => Ok(()),
            Some(0) => Err(MockErr),
            Some(n) => {
                self.tear_after_ops = Some(n - 1);
                Ok(())
            }
        }
    }
}

impl<const SECTORS: usize> ErrorType for MockFlash<SECTORS> {
    type Error = MockErr;
}

impl<const SECTORS: usize> SyncReadNorFlash for MockFlash<SECTORS> {
    const READ_SIZE: usize = 1;
    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        let start = offset as usize;
        let end = start.checked_add(bytes.len()).ok_or(MockErr)?;
        if end > self.bytes.len() {
            return Err(MockErr);
        }
        bytes.copy_from_slice(&self.bytes[start..end]);
        Ok(())
    }
    fn capacity(&self) -> usize {
        self.bytes.len()
    }
}

impl<const SECTORS: usize> SyncNorFlash for MockFlash<SECTORS> {
    const WRITE_SIZE: usize = 4;
    const ERASE_SIZE: usize = SECTOR_SIZE;
    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        let f = from as usize;
        let t = to as usize;
        if f > t
            || t > self.bytes.len()
            || !f.is_multiple_of(SECTOR_SIZE)
            || !t.is_multiple_of(SECTOR_SIZE)
        {
            return Err(MockErr);
        }
        self.check_tear()?;
        self.bytes[f..t].fill(0xFF);
        Ok(())
    }
    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        let start = offset as usize;
        let end = start.checked_add(bytes.len()).ok_or(MockErr)?;
        if end > self.bytes.len() || !start.is_multiple_of(4) || !bytes.len().is_multiple_of(4) {
            return Err(MockErr);
        }
        self.check_tear()?;
        self.write_calls += 1;
        for (dst, &src) in self.bytes[start..end].iter_mut().zip(bytes) {
            *dst &= src;
        }
        Ok(())
    }
}

impl<const SECTORS: usize> AsyncReadNorFlash for MockFlash<SECTORS> {
    const READ_SIZE: usize = 1;
    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        SyncReadNorFlash::read(self, offset, bytes)
    }
    fn capacity(&self) -> usize {
        self.bytes.len()
    }
}

impl<const SECTORS: usize> AsyncNorFlash for MockFlash<SECTORS> {
    const WRITE_SIZE: usize = 4;
    const ERASE_SIZE: usize = SECTOR_SIZE;
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        SyncNorFlash::erase(self, from, to)
    }
    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        SyncNorFlash::write(self, offset, bytes)
    }
}

#[test]
fn shared_claim_window_fences_stale_tokens_across_cancel() {
    let win: SharedClaimWindow<NoopRawMutex> = SharedClaimWindow::new();
    assert!(!win.is_active());
    let t1 = win.begin().unwrap();
    assert!(win.is_active() && win.is_current(&t1));
    assert!(win.begin().is_none());
    assert_eq!(win.active_token(), Some(t1.raw()));
    win.cancel();
    let t2 = win.begin().unwrap();
    assert!(!win.complete(t1));
    assert!(win.is_active());
    assert!(win.complete(t2));
    assert!(!win.is_active());
    win.reset();
    assert_eq!(win.active_token(), None);
}

#[test]
fn hypnos_runner_executes_overlap_and_post_wake_and_releases_sleep_lock() {
    let mut runner = HypnosRunner::<4>::new(2_000, 1_000);
    assert!(runner.register(HookSpec {
        id: 0,
        priority: 200,
        phase: WakePhase::Overlap,
        interval_ms: 100,
        budget_us: 400,
        min_radio_headroom_us: 1_000,
        max_overruns: 2,
    }));
    assert!(runner.register(HookSpec {
        id: 1,
        priority: 150,
        phase: WakePhase::PostWake,
        interval_ms: 100,
        budget_us: 500,
        min_radio_headroom_us: 1_000,
        max_overruns: 2,
    }));
    assert!(runner.register(HookSpec {
        id: 2,
        priority: 100,
        phase: WakePhase::PostWake,
        interval_ms: 100,
        budget_us: 500,
        min_radio_headroom_us: 1_000,
        max_overruns: 2,
    }));

    let mut lock = SleepLock::new();
    let mut records = boot_records();
    let mut bank = [];
    let mut ready = Ready::boot(&mut lock, &mut records, &mut bank, Boot::Reset).unwrap();
    let awake = ready.awake();
    let lock = awake.access.lock();
    let mut ran = std::vec::Vec::new();
    let report = block_on(runner.run_forced_wake(
        &awake.access,
        Some(Instant::now() + Duration::from_secs(10)),
        0,
        async { 42u32 },
        |id| {
            ran.push(id);
            async move { id != 0 }
        },
    ))
    .expect("forced wake");
    assert_eq!(report.mandatory_output, 42);
    assert_eq!(report.overlap_executed, 0);
    assert_eq!(report.overlap_deferred, 1);
    assert_eq!(report.post_wake_executed, 2);
    assert_eq!(report.post_wake_deferred, 0);
    assert_eq!(ran, std::vec![0, 1, 2]);
    assert!(lock.can_deep_sleep() && lock.can_light_sleep());

    // Tight deadline defers non-exempt post-wake hooks cleanly while keeping lock released.
    runner.defer(1);
    let report2 = block_on(runner.run_forced_wake(
        &awake.access,
        Some(Instant::now() + Duration::from_micros(500)),
        0,
        async { 7u32 },
        |_| async { true },
    ))
    .expect("forced wake tight");
    assert_eq!(report2.mandatory_output, 7);
    assert_eq!(report2.post_wake_executed, 0);
    assert!(lock.can_deep_sleep());

    // Dropping an in-flight forced wake future still releases SleepLock.
    let mut fut = std::boxed::Box::pin(runner.run_forced_wake(
        &awake.access,
        None,
        0,
        core::future::pending::<()>(),
        |_| async { true },
    ));
    let waker = Waker::noop();
    let mut cx = Context::from_waker(waker);
    assert!(matches!(Pin::as_mut(&mut fut).poll(&mut cx), Poll::Pending));
    assert!(!lock.can_light_sleep());
    drop(fut);
    assert!(lock.can_light_sleep() && lock.can_deep_sleep());

    assert!(block_on(wait_for_deep_sleep_window(
        lock,
        Duration::from_millis(5),
    )));
}

#[test]
fn sync_and_async_nor_flash_adapters_preserve_neighbors_and_rollback() {
    // Sync adapter: unaligned 100-byte write batches the aligned middle in <= 3 write() calls.
    let mut adapter = SyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
    assert_eq!(
        miser::storage::NorFlashRegion::sector_count(&adapter),
        STORE_SECTORS
    );
    let payload_100 = [0x5Au8; 100];
    assert!(
        miser::storage::NorFlashRegion::program_bytes(&mut adapter, 0, 1, &payload_100).is_ok()
    );
    let mut readback = [0u8; 104];
    miser::storage::NorFlashRegion::read(&adapter, 0, 0, &mut readback).unwrap();
    assert_eq!(readback[0], 0xFF);
    assert_eq!(&readback[1..101], &payload_100);
    assert_eq!(&readback[101..104], &[0xFF, 0xFF, 0xFF]);
    let raw_flash = adapter.into_inner();
    assert_eq!(raw_flash.write_calls, 3);

    // Unaligned base offset fails closed.
    assert_eq!(
        SyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 128).err(),
        Some(StorageError::Unaligned)
    );
    // Too-small region fails closed.
    assert_eq!(
        SyncNorFlashAdapter::new(MockFlash::<2>::new(), 0).err(),
        Some(StorageError::OutOfBounds)
    );

    // Async store roundtrip + rollback on boot streak >= 3.
    block_on(async {
        let mut flash = AsyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
        let mut store = AsyncPersistentConfigStore::open(&mut flash).await.unwrap();
        store.record_boot_start(&mut flash).await.unwrap();
        let mut buf = [0xAAu8; 64];
        assert_eq!(
            store.load_active(&mut flash, &mut buf).await,
            ConfigLoadChoice::CompiledDefaults
        );
        assert!(buf.iter().all(|&b| b == 0));

        store.mark_boot_healthy(&mut flash).await.unwrap();
        let v1 = [0x11u8; 24];
        let mut verify = [0u8; 24 + SLOT_HEADER_LEN];
        assert_eq!(
            store
                .commit_config(&mut flash, BatteryChemistry::LiIon, 3_900, &v1, &mut verify)
                .await
                .unwrap(),
            (0, 1)
        );
        // Second commit in same boot fails closed.
        assert_eq!(
            store
                .commit_config(&mut flash, BatteryChemistry::LiIon, 3_900, &v1, &mut verify)
                .await,
            Err(StorageError::AlreadyCommittedThisBoot)
        );

        // Second healthy boot commits v2 to slot B (seq=2).
        let mut store2 = AsyncPersistentConfigStore::open(&mut flash).await.unwrap();
        store2.record_boot_start(&mut flash).await.unwrap();
        assert!(matches!(
            store2.load_active(&mut flash, &mut buf).await,
            ConfigLoadChoice::Primary {
                sector: 0,
                seq: 1,
                len: 24
            }
        ));
        store2.mark_boot_healthy(&mut flash).await.unwrap();
        let v2 = [0x22u8; 16];
        let mut verify2 = [0u8; 16 + SLOT_HEADER_LEN];
        assert_eq!(
            store2
                .commit_config(
                    &mut flash,
                    BatteryChemistry::LiIon,
                    3_900,
                    &v2,
                    &mut verify2
                )
                .await
                .unwrap(),
            (1, 2)
        );

        // Three unconfirmed boots trigger rollback to slot A (seq=1).
        for _ in 0..3 {
            let mut boot = AsyncPersistentConfigStore::open(&mut flash).await.unwrap();
            boot.record_boot_start(&mut flash).await.unwrap();
        }
        let mut store_rb = AsyncPersistentConfigStore::open(&mut flash).await.unwrap();
        assert!(matches!(
            store_rb.load_active(&mut flash, &mut buf).await,
            ConfigLoadChoice::Rollback {
                sector: 0,
                seq: 1,
                len: 24
            }
        ));
        assert_eq!(&buf[..24], &v1);
    });

    // Confirm sync PersistentConfigStore works end-to-end directly over SyncNorFlashAdapter!
    let mut sync_flash = SyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
    let mut sync_store = PersistentConfigStore::open(&mut sync_flash).unwrap();
    sync_store.record_boot_start(&mut sync_flash).unwrap();
    sync_store.mark_boot_healthy(&mut sync_flash).unwrap();
    let mut sync_verify = [0u8; 32];
    assert_eq!(
        sync_store
            .commit_config(
                &mut sync_flash,
                BatteryChemistry::LiIon,
                3_900,
                &[0x33u8; 12],
                &mut sync_verify,
            )
            .unwrap(),
        (0, 1)
    );
    let _ = InMemoryNorFlash::<STORE_SECTORS>::new();
}

#[test]
fn sync_and_async_config_stores_stay_in_lockstep_across_every_torn_cut_and_crash_loop() {
    let v1 = [0x42u8; 37];
    let v2_unaligned = [0x99u8; 75];

    // 1. Lockstep torn-write sweep across EVERY flash op cut (both empty [] crc==0xFFFF and 75B unaligned).
    for candidate_v2 in [&[][..], &v2_unaligned[..]] {
        for cut in 0..8usize {
            let mut sync_raw = MockFlash::<STORE_SECTORS>::new();
            let mut async_raw = MockFlash::<STORE_SECTORS>::new();

            // Healthy Boot 1 commits v1 to Sector A.
            let mut sync_ad = SyncNorFlashAdapter::new(sync_raw, 0).unwrap();
            let mut sync_st = PersistentConfigStore::open(&mut sync_ad).unwrap();
            sync_st.record_boot_start(&mut sync_ad).unwrap();
            sync_st.mark_boot_healthy(&mut sync_ad).unwrap();
            let mut verify_s = [0u8; 128];
            assert_eq!(
                sync_st
                    .commit_config(
                        &mut sync_ad,
                        BatteryChemistry::LiIon,
                        3_900,
                        &v1,
                        &mut verify_s
                    )
                    .unwrap(),
                (0, 1)
            );
            sync_raw = sync_ad.into_inner();

            async_raw = block_on(async {
                let mut async_ad = AsyncNorFlashAdapter::new(async_raw, 0).unwrap();
                let mut async_st = AsyncPersistentConfigStore::open(&mut async_ad)
                    .await
                    .unwrap();
                async_st.record_boot_start(&mut async_ad).await.unwrap();
                async_st.mark_boot_healthy(&mut async_ad).await.unwrap();
                let mut verify_a = [0u8; 128];
                assert_eq!(
                    async_st
                        .commit_config(
                            &mut async_ad,
                            BatteryChemistry::LiIon,
                            3_900,
                            &v1,
                            &mut verify_a
                        )
                        .await
                        .unwrap(),
                    (0, 1)
                );
                async_ad.into_inner()
            });
            assert_eq!(sync_raw.bytes, async_raw.bytes);

            // Healthy Boot 2 attempts commit_config(candidate_v2) with power tear after `cut` flash ops.
            let mut sync_ad = SyncNorFlashAdapter::new(sync_raw, 0).unwrap();
            let mut sync_st2 = PersistentConfigStore::open(&mut sync_ad).unwrap();
            sync_st2.record_boot_start(&mut sync_ad).unwrap();
            sync_st2.mark_boot_healthy(&mut sync_ad).unwrap();
            sync_raw = sync_ad.into_inner();
            sync_raw.tear_after_ops = Some(cut);
            let mut sync_ad = SyncNorFlashAdapter::new(sync_raw, 0).unwrap();
            let sync_res = sync_st2.commit_config(
                &mut sync_ad,
                BatteryChemistry::LiIon,
                3_900,
                candidate_v2,
                &mut verify_s,
            );
            sync_raw = sync_ad.into_inner();
            sync_raw.tear_after_ops = None;

            let (async_res, async_raw) = block_on(async {
                let mut async_ad = AsyncNorFlashAdapter::new(async_raw, 0).unwrap();
                let mut async_st2 = AsyncPersistentConfigStore::open(&mut async_ad)
                    .await
                    .unwrap();
                async_st2.record_boot_start(&mut async_ad).await.unwrap();
                async_st2.mark_boot_healthy(&mut async_ad).await.unwrap();
                let mut raw = async_ad.into_inner();
                raw.tear_after_ops = Some(cut);
                let mut async_ad = AsyncNorFlashAdapter::new(raw, 0).unwrap();
                let mut verify_a = [0u8; 128];
                let res = async_st2
                    .commit_config(
                        &mut async_ad,
                        BatteryChemistry::LiIon,
                        3_900,
                        candidate_v2,
                        &mut verify_a,
                    )
                    .await;
                let mut raw = async_ad.into_inner();
                raw.tear_after_ops = None;
                (res, raw)
            });

            assert_eq!(sync_res, async_res);
            assert_eq!(sync_raw.bytes, async_raw.bytes);

            // Boot 3 recovery load MUST match bit-for-bit and always load either intact v1 or intact v2!
            let mut sync_ad = SyncNorFlashAdapter::new(sync_raw, 0).unwrap();
            let mut sync_rec = PersistentConfigStore::open(&mut sync_ad).unwrap();
            let mut out_s = [0u8; 128];
            let choice_s = sync_rec.load_active(&sync_ad, &mut out_s);

            let (choice_a, out_a) = block_on(async {
                let mut async_ad = AsyncNorFlashAdapter::new(async_raw, 0).unwrap();
                let mut async_rec = AsyncPersistentConfigStore::open(&mut async_ad)
                    .await
                    .unwrap();
                let mut out = [0u8; 128];
                let choice = async_rec.load_active(&mut async_ad, &mut out).await;
                assert_eq!(sync_rec.boot_streak(), async_rec.boot_streak());
                assert_eq!(sync_rec.failed_sectors(), async_rec.failed_sectors());
                (choice, out)
            });

            assert_eq!(choice_s, choice_a);
            assert_eq!(out_s, out_a);
            if sync_res.is_err() {
                assert_eq!(
                    choice_s,
                    ConfigLoadChoice::Primary {
                        sector: 0,
                        seq: 1,
                        len: v1.len(),
                    }
                );
                assert_eq!(&out_s[..v1.len()], &v1);
            } else {
                assert_eq!(
                    choice_s,
                    ConfigLoadChoice::Primary {
                        sector: 1,
                        seq: 2,
                        len: candidate_v2.len(),
                    }
                );
                assert_eq!(&out_s[..candidate_v2.len()], candidate_v2);
            }
        }
    }

    // 2. Lockstep 7-boot crash-loop progression (Primary -> Rollback at 3 -> Defaults + reclaim at 6).
    let mut sync_ad = SyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
    let mut async_ad = AsyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();

    // Populate Slot A (seq 1) and Slot B (seq 2) in both stores.
    for (payload, expected_slot, expected_seq) in
        [(&v1[..], 0usize, 1u32), (&v2_unaligned[..], 1usize, 2u32)]
    {
        let mut st_s = PersistentConfigStore::open(&mut sync_ad).unwrap();
        st_s.record_boot_start(&mut sync_ad).unwrap();
        st_s.mark_boot_healthy(&mut sync_ad).unwrap();
        let mut ver_s = [0u8; 128];
        assert_eq!(
            st_s.commit_config(
                &mut sync_ad,
                BatteryChemistry::LiIon,
                3_900,
                payload,
                &mut ver_s
            )
            .unwrap(),
            (expected_slot, expected_seq)
        );
        block_on(async {
            let mut st_a = AsyncPersistentConfigStore::open(&mut async_ad)
                .await
                .unwrap();
            st_a.record_boot_start(&mut async_ad).await.unwrap();
            st_a.mark_boot_healthy(&mut async_ad).await.unwrap();
            let mut ver_a = [0u8; 128];
            assert_eq!(
                st_a.commit_config(
                    &mut async_ad,
                    BatteryChemistry::LiIon,
                    3_900,
                    payload,
                    &mut ver_a
                )
                .await
                .unwrap(),
                (expected_slot, expected_seq)
            );
        });
    }

    for crash_boot in 1..=6u16 {
        let mut st_s = PersistentConfigStore::open(&mut sync_ad).unwrap();
        assert_eq!(st_s.record_boot_start(&mut sync_ad).unwrap(), crash_boot);
        let mut out_s = [0u8; 128];
        let choice_s = st_s.load_active(&sync_ad, &mut out_s);

        block_on(async {
            let mut st_a = AsyncPersistentConfigStore::open(&mut async_ad)
                .await
                .unwrap();
            assert_eq!(
                st_a.record_boot_start(&mut async_ad).await.unwrap(),
                crash_boot
            );
            let mut out_a = [0u8; 128];
            let choice_a = st_a.load_active(&mut async_ad, &mut out_a).await;
            assert_eq!(choice_s, choice_a);
            assert_eq!(out_s, out_a);
            assert_eq!(st_s.failed_sectors(), st_a.failed_sectors());

            if crash_boot == 6 {
                assert_eq!(choice_s, ConfigLoadChoice::CompiledDefaults);
                // Recovering on boot 6 erases BOTH poisoned sectors identically.
                st_s.mark_boot_healthy(&mut sync_ad).unwrap();
                st_a.mark_boot_healthy(&mut async_ad).await.unwrap();
            }
        });
    }
    assert_eq!(sync_ad.into_inner().bytes, async_ad.into_inner().bytes);
}

#[test]
fn hypnos_runner_standalone_due_and_sleep_and_service_respect_headroom_and_release_lock() {
    let mut lock = SleepLock::new();
    let mut runner = HypnosRunner::<4>::new(20_000, 1_000);
    // Hook 1: periodic maintenance hook (e.g. RC cal) due every 15 ms, needs 5 ms headroom.
    assert!(runner.register(HookSpec {
        id: 1,
        priority: 1,
        phase: WakePhase::PostWake,
        interval_ms: 15,
        budget_us: 2_000,
        min_radio_headroom_us: 5_000,
        max_overruns: 3,
    }));
    // Hook 2: deferred one-shot hook requiring 50 ms headroom (will defer when deadline is near).
    assert!(runner.register(HookSpec {
        id: 2,
        priority: 2,
        phase: WakePhase::Overlap,
        interval_ms: 0,
        budget_us: 2_000,
        min_radio_headroom_us: 50_000,
        max_overruns: 3,
    }));
    assert!(runner.defer(2));

    let mut records = boot_records();
    let mut bank = [];
    let mut ready = Ready::boot(&mut lock, &mut records, &mut bank, Boot::Reset).unwrap();
    let awake = ready.awake();
    let lock = awake.access.lock();
    // 1. Direct standalone wake with tight 10 ms deadline: hook 1 runs, hook 2 defers.
    let mut ran = std::vec::Vec::new();
    let tight_deadline = Instant::now() + Duration::from_millis(10);
    let rep = block_on(
        runner.run_standalone_due(&awake.access, Some(tight_deadline), 0, |id| {
            ran.push(id);
            async { true }
        }),
    )
    .expect("standalone due");
    assert_eq!(rep.executed, 1);
    assert_eq!(ran, std::vec![1]);
    assert!(lock.can_deep_sleep());

    // 2. sleep_and_service_until over 40 ms: services hook 1 early without busy-spinning.
    let mut serviced = std::vec::Vec::new();
    let deadline = Instant::now() + Duration::from_millis(40);
    let (exec_cnt, _def_cnt) =
        block_on(
            runner.sleep_and_service_until(&awake.access, deadline, 0, |id| {
                serviced.push(id);
                async { true }
            }),
        )
        .expect("sleep_and_service_until");
    assert!(exec_cnt >= 1, "expected at least one early standalone wake");
    assert!(serviced.contains(&1));
    assert!(Instant::now() >= deadline);
    assert!(lock.can_deep_sleep());
}

#[test]
fn async_flash_write_tx_commit_abort_and_typed_commit() {
    use miser::storage::{SectorIdx, SlotGeneration};

    block_on(async {
        let mut flash = AsyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
        let mut store = AsyncPersistentConfigStore::open(&mut flash).await.unwrap();
        store.record_boot_start(&mut flash).await.unwrap();
        store.mark_boot_healthy(&mut flash).await.unwrap();

        let tx_abort = store
            .begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, b"abort")
            .await
            .unwrap();
        assert_eq!(tx_abort.target_sector(), SectorIdx::SECTOR_A);
        assert_eq!(tx_abort.next_generation(), SlotGeneration::new(1).unwrap());
        tx_abort.abort_and_quarantine().await.unwrap();
        assert!(!store.committed_this_boot());

        let mut verify = [0u8; 32];
        let mut tx_ok = store
            .begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, b"async-v1")
            .await
            .unwrap();
        tx_ok.write_payload(b"async-v1").await.unwrap();
        let (sec, gen) = tx_ok
            .commit_after_payload(b"async-v1", &mut verify)
            .await
            .unwrap();
        assert_eq!(sec, SectorIdx::SECTOR_A);
        assert_eq!(gen, SlotGeneration::new(1).unwrap());
        assert!(store.committed_this_boot());

        // Second healthy boot exercises commit_config_typed -> Sector B, gen 2.
        let mut store2 = AsyncPersistentConfigStore::open(&mut flash).await.unwrap();
        store2.record_boot_start(&mut flash).await.unwrap();
        store2.mark_boot_healthy(&mut flash).await.unwrap();
        let (sec2, gen2) = store2
            .commit_config_typed(
                &mut flash,
                BatteryChemistry::LiIon,
                3_900,
                b"async-v2",
                &mut verify,
            )
            .await
            .unwrap();
        assert_eq!(sec2, SectorIdx::SECTOR_B);
        assert_eq!(gen2, SlotGeneration::new(2).unwrap());
    });
}

#[test]
#[should_panic(
    expected = "AsyncFlashWriteTx dropped without explicit commit_after_payload() or abort_and_quarantine()!"
)]
fn async_flash_write_tx_silent_drop_trips_drop_bomb() {
    block_on(async {
        let mut flash = AsyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
        let mut store = AsyncPersistentConfigStore::open(&mut flash).await.unwrap();
        store.record_boot_start(&mut flash).await.unwrap();
        store.mark_boot_healthy(&mut flash).await.unwrap();
        let _tx = store
            .begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, b"leaked")
            .await
            .unwrap();
    });
}

/// Async NOR flash wrapper that yields `Poll::Pending` once on a configured operation,
/// allowing deterministic future-cancellation testing across `.await` suspension points.
struct PendingOnceFlash<F> {
    inner: F,
    pending_program_header: bool,
    pending_erase: bool,
}

impl<F> PendingOnceFlash<F> {
    fn new(inner: F) -> Self {
        Self {
            inner,
            pending_program_header: false,
            pending_erase: false,
        }
    }
}

struct YieldOnce {
    yielded: bool,
}

impl core::future::Future for YieldOnce {
    type Output = ();
    fn poll(
        mut self: core::pin::Pin<&mut Self>,
        cx: &mut core::task::Context<'_>,
    ) -> core::task::Poll<()> {
        if !self.yielded {
            self.yielded = true;
            cx.waker().wake_by_ref();
            core::task::Poll::Pending
        } else {
            core::task::Poll::Ready(())
        }
    }
}

impl<F: crate::flash::AsyncNorFlashRegion> crate::flash::AsyncNorFlashRegion
    for PendingOnceFlash<F>
{
    fn sector_count(&self) -> usize {
        self.inner.sector_count()
    }

    fn read(&mut self, sector: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError> {
        self.inner.read(sector, offset, out)
    }

    async fn program_word(
        &mut self,
        sector: usize,
        offset: usize,
        word: u32,
    ) -> Result<(), StorageError> {
        self.inner.program_word(sector, offset, word).await
    }

    async fn erase_sector(&mut self, sector: usize) -> Result<(), StorageError> {
        if self.pending_erase {
            YieldOnce { yielded: false }.await;
        }
        self.inner.erase_sector(sector).await
    }

    async fn program_bytes(
        &mut self,
        sector: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), StorageError> {
        if self.pending_program_header && offset == 0 {
            self.pending_program_header = false;
            YieldOnce { yielded: false }.await;
        }
        self.inner.program_bytes(sector, offset, data).await
    }
}

#[test]
#[should_panic(
    expected = "AsyncFlashWriteTx dropped without explicit commit_after_payload() or abort_and_quarantine()!"
)]
fn async_flash_write_tx_cancelled_commit_pending_trips_drop_bomb() {
    use core::future::Future;
    use core::task::{Context, Poll, Waker};

    let inner = AsyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
    let mut flash = PendingOnceFlash::new(inner);
    let mut store = block_on(AsyncPersistentConfigStore::open(&mut flash)).unwrap();
    block_on(store.record_boot_start(&mut flash)).unwrap();
    block_on(store.mark_boot_healthy(&mut flash)).unwrap();

    // Arm single Pending on header write (offset == 0) inside commit_after_payload().
    flash.pending_program_header = true;

    let payload = b"cancel-commit";
    let mut tx =
        block_on(store.begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, payload)).unwrap();
    block_on(tx.write_payload(payload)).unwrap();

    let mut verify = [0u8; 32];
    let mut fut = core::pin::pin!(tx.commit_after_payload(payload, &mut verify));
    let waker = Waker::noop();
    let mut cx = Context::from_waker(waker);
    assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
    // Dropping `fut` while suspended at `.await` MUST trip the drop-bomb.
}

#[test]
#[should_panic(
    expected = "AsyncFlashWriteTx dropped without explicit commit_after_payload() or abort_and_quarantine()!"
)]
fn async_flash_write_tx_cancelled_abort_pending_trips_drop_bomb() {
    use core::future::Future;
    use core::task::{Context, Poll, Waker};

    let inner = AsyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
    let mut flash = PendingOnceFlash::new(inner);
    let mut store = block_on(AsyncPersistentConfigStore::open(&mut flash)).unwrap();
    block_on(store.record_boot_start(&mut flash)).unwrap();
    block_on(store.mark_boot_healthy(&mut flash)).unwrap();

    // Yield once on every erase_sector(); block_on drives begin_commit's erase to completion,
    // then manual poll of abort_and_quarantine() suspends on Poll::Pending.
    flash.pending_erase = true;

    let payload = b"cancel-abort";
    let tx =
        block_on(store.begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, payload)).unwrap();

    let mut fut = core::pin::pin!(tx.abort_and_quarantine());
    let waker = Waker::noop();
    let mut cx = Context::from_waker(waker);
    assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
    // Dropping `fut` while suspended at `.await` MUST trip the drop-bomb.
}

#[test]
#[should_panic(
    expected = "AsyncFlashWriteTx dropped without explicit commit_after_payload() or abort_and_quarantine()!"
)]
fn async_flash_write_tx_cancelled_quarantine_erase_pending_trips_drop_bomb() {
    use core::future::Future;
    use core::task::{Context, Poll, Waker};

    let inner = AsyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
    let mut flash = PendingOnceFlash::new(inner);
    let mut store = block_on(AsyncPersistentConfigStore::open(&mut flash)).unwrap();
    block_on(store.record_boot_start(&mut flash)).unwrap();
    block_on(store.mark_boot_healthy(&mut flash)).unwrap();

    // Yield once on every erase_sector(); begin_commit drives its erase via block_on,
    // then commit_after_payload without write_payload() enters the error-path quarantine
    // erase_sector().await and suspends on Poll::Pending.
    flash.pending_erase = true;

    let payload = b"cancel-quarantine";
    let tx =
        block_on(store.begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, payload)).unwrap();

    let mut verify = [0u8; 32];
    let mut fut = core::pin::pin!(tx.commit_after_payload(payload, &mut verify));
    let waker = Waker::noop();
    let mut cx = Context::from_waker(waker);
    assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
    // Dropping `fut` while suspended in error-path quarantine MUST trip the drop-bomb.
}

#[test]
fn async_flash_write_tx_pending_then_completed_disarms_cleanly() {
    let inner = AsyncNorFlashAdapter::new(MockFlash::<STORE_SECTORS>::new(), 0).unwrap();
    let mut flash = PendingOnceFlash::new(inner);
    let mut store = block_on(AsyncPersistentConfigStore::open(&mut flash)).unwrap();
    block_on(store.record_boot_start(&mut flash)).unwrap();
    block_on(store.mark_boot_healthy(&mut flash)).unwrap();

    // Yield Pending on both erase and header program, then poll to completion via block_on.
    flash.pending_erase = true;
    flash.pending_program_header = true;

    let tx_abort =
        block_on(store.begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, b"ok-abort"))
            .unwrap();
    block_on(tx_abort.abort_and_quarantine()).unwrap();
    assert!(!store.committed_this_boot());

    let mut verify = [0u8; 32];
    let mut tx_ok =
        block_on(store.begin_commit(&mut flash, BatteryChemistry::LiIon, 3_900, b"ok-commit"))
            .unwrap();
    block_on(tx_ok.write_payload(b"ok-commit")).unwrap();
    let (sec, gen) = block_on(tx_ok.commit_after_payload(b"ok-commit", &mut verify)).unwrap();
    assert_eq!(sec, miser::storage::SectorIdx::SECTOR_A);
    assert_eq!(gen, miser::storage::SlotGeneration::new(1).unwrap());
    assert!(store.committed_this_boot());
}

#[test]
fn hypnos_runner_live_headroom_ages_skipped_hook_and_divider_guard_cleans_up_on_cancel() {
    use core::cell::Cell;
    use miser::wake_hooks::MAX_AGED_PRIORITY;

    let mut lock = SleepLock::new();
    let mut records = boot_records();
    let mut bank = [0u32; 8];
    let mut ready = Ready::boot(&mut lock, &mut records, &mut bank, Boot::Reset).unwrap();

    let mut runner: HypnosRunner<4> = HypnosRunner::new(0, 0);
    // Hook 0: exempt WDT (min_radio_headroom_us = 0)
    assert!(runner.register(HookSpec {
        id: 0,
        priority: u8::MAX,
        phase: WakePhase::PostWake,
        interval_ms: 1_000,
        budget_us: 50,
        min_radio_headroom_us: 0,
        max_overruns: 0,
    }));
    // Hook 1: battery OCV starting at 253 -> should age to 254 on live headroom skip without inflating runs!
    assert!(runner.register(HookSpec {
        id: 1,
        priority: 253,
        phase: WakePhase::PostWake,
        interval_ms: 1_000,
        budget_us: 300,
        min_radio_headroom_us: 2_000,
        max_overruns: 0,
    }));

    assert!(runner.register(HookSpec {
        id: 2,
        priority: 160,
        phase: WakePhase::Overlap,
        interval_ms: 1_000,
        budget_us: 250,
        min_radio_headroom_us: 2_000,
        max_overruns: 0,
    }));

    // Live BLE headroom starts at 3_000 us during planning, then shrinks to 500 us before the first overlap hook.
    let calls = Cell::new(0u8);
    let ran_wdt = Cell::new(false);
    let ran_batt = Cell::new(false);
    {
        let awake = ready.awake();
        let rep = block_on(runner.run_forced_wake_live(
            &awake.access,
            || {
                let c = calls.get();
                calls.set(c + 1);
                if c == 0 {
                    Some(3_000)
                } else {
                    Some(500)
                }
            },
            0,
            async { 7u8 },
            |id| {
                let ran_wdt = &ran_wdt;
                let ran_batt = &ran_batt;
                async move {
                    if id == 0 {
                        ran_wdt.set(true);
                    } else if id == 1 {
                        ran_batt.set(true);
                    }
                    true
                }
            },
        ))
        .unwrap();
        assert_eq!(rep.mandatory_output, 7);
        assert_eq!(rep.overlap_executed, 0);
        assert_eq!(rep.overlap_deferred, 1);
        let stats = runner.scheduler().stats(2).unwrap();
        assert_eq!((stats.runs, stats.skipped_headroom), (0, 1));
        assert_eq!(rep.post_wake_executed, 1);
        assert_eq!(rep.post_wake_deferred, 1);
    }
    assert!(ran_wdt.get() && !ran_batt.get());
    let batt_stats = runner.scheduler().stats(1).unwrap();
    assert_eq!(batt_stats.runs, 0);
    assert_eq!(batt_stats.skipped_headroom, 1);
    assert_eq!(
        runner.scheduler().effective_priority(1),
        Some(MAX_AGED_PRIORITY)
    );

    // Verify `run_divider_adc_guarded` turns divider OFF and releases NoLightSleep even if cancelled mid-read!
    let divider_on_state = Cell::new(false);
    struct NeverReady;
    impl Future for NeverReady {
        type Output = u16;
        fn poll(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<u16> {
            Poll::Pending
        }
    }
    {
        let awake = ready.awake();
        {
            let mut fut = core::pin::pin!(run_divider_adc_guarded(
                &awake.access,
                Duration::from_ticks(0),
                |on| divider_on_state.set(on),
                NeverReady,
            ));
            let waker = Waker::noop();
            let mut cx = Context::from_waker(waker);
            assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
            assert!(divider_on_state.get());
            assert_eq!(awake.access.lock().active_light_guards(), 1);
            // Future dropped/cancelled here mid-conversion!
        }
        assert!(!divider_on_state.get());
        assert_eq!(awake.access.lock().active_light_guards(), 0);
    }

    // Verify `scavenge_while_awake` cooperatively stuffs button-press ADC scans into an
    // EPD panel-initialization `.await` window:
    // - Holds `NoLightSleep` (`!can_light_sleep()`) ONLY during each ADC conversion,
    // - Allows `LightSleep` (`can_light_sleep() && !can_deep_sleep()`) during the panel wait
    //   between ADC samples, and
    // - Stops immediately when panel init completes!
    let button_reads = Cell::new(0u16);
    {
        let awake = ready.awake();
        let lock_ref = awake.access.lock();
        let panel_init = async {
            embassy_time::Timer::after(Duration::from_millis(6)).await;
            // Between ADC samples, LightSleep MUST be permitted while DeepSleep is blocked!
            assert!(lock_ref.can_light_sleep());
            assert!(!lock_ref.can_deep_sleep());
            embassy_time::Timer::after(Duration::from_millis(6)).await;
            42u8
        };
        let (panel_out, samples) = block_on(scavenge_while_awake(
            &awake.access,
            Duration::from_millis(4),
            panel_init,
            || {
                let button_reads = &button_reads;
                async move {
                    // During the ADC conversion itself, `NoLightSleep` MUST be gated!
                    assert!(!lock_ref.can_light_sleep());
                    assert_eq!(lock_ref.active_light_guards(), 1);
                    assert_eq!(lock_ref.active_deep_guards(), 1);
                    button_reads.set(button_reads.get() + 1);
                }
            },
        ))
        .unwrap();
        assert_eq!(panel_out, 42);
        assert!(samples >= 2 && samples == button_reads.get());
        assert!(lock_ref.can_deep_sleep());
    }
}

#[test]
fn hypnos_runner_battery_ocv_revalidates_live_load_across_await_wrap_and_cancel() {
    use crate::runner::run_battery_ocv_guarded;
    use core::cell::Cell;
    use miser::battery::BatterySamplerPolicy;

    let mut lock = SleepLock::new();
    let mut records = boot_records();
    let mut bank = [0u32; 8];
    let mut ready = Ready::boot(&mut lock, &mut records, &mut bank, Boot::Reset).unwrap();
    let awake = ready.awake();

    let load_active = Cell::new(false);
    let load_seq = Cell::new(u16::MAX);
    let divider_on = Cell::new(false);
    let read_invoked = Cell::new(false);

    // 1. TX starts and finishes (wrapping `u16::MAX -> 0`) during `read_mv.await`:
    //    must reject contaminated sample without touching EMA or cadence, and arm holdoff.
    let mut sampler = BatterySamplerPolicy::new(50, 100, 2);
    sampler.seed_idle_sample(4_000, u16::MAX);
    let res = block_on(run_battery_ocv_guarded(
        &awake.access,
        &mut sampler,
        || (load_active.get(), load_seq.get()),
        Duration::from_millis(1),
        |on| divider_on.set(on),
        async {
            read_invoked.set(true);
            // Simulate a brief TX starting & finishing mid-conversion (wrapping u16::MAX -> 0).
            load_seq.set(load_seq.get().wrapping_add(1));
            Some(3_500)
        },
    ))
    .unwrap();
    assert_eq!(res, None, "contaminated OCV sample must be rejected");
    assert!(read_invoked.get());
    assert!(!divider_on.get());
    assert!(awake.access.lock().can_light_sleep());
    assert_eq!(
        sampler.ema_mv(),
        Some(4_000),
        "EMA must not be contaminated"
    );
    assert!(
        !sampler.droop_settled(embassy_time::Instant::now().as_millis()),
        "post-load droop holdoff must be armed after mid-conversion TX"
    );

    // 2. TX starts during `settle_delay`: must abort BEFORE invoking `read_mv`.
    let mut sampler2 = BatterySamplerPolicy::new(50, 100, 2);
    sampler2.seed_idle_sample(4_020, 10);
    load_active.set(false);
    load_seq.set(10);
    read_invoked.set(false);
    let res2 = block_on(async {
        let sample_fut = run_battery_ocv_guarded(
            &awake.access,
            &mut sampler2,
            || (load_active.get(), load_seq.get()),
            Duration::from_millis(6),
            |on| divider_on.set(on),
            async {
                read_invoked.set(true);
                Some(3_400)
            },
        );
        let interfere_fut = async {
            embassy_time::Timer::after(Duration::from_millis(2)).await;
            load_active.set(true);
            load_seq.set(11);
        };
        let (out, ()) = embassy_futures::join::join(sample_fut, interfere_fut).await;
        out
    })
    .unwrap();
    assert_eq!(res2, None);
    assert!(
        !read_invoked.get(),
        "read_mv must not run if load starts during settle"
    );
    assert!(!divider_on.get());
    assert!(awake.access.lock().can_light_sleep());
    assert_eq!(sampler2.ema_mv(), Some(4_020));

    // 3. Cancellation mid-settle: divider turns off, lock released, sampler untouched.
    let mut sampler3 = BatterySamplerPolicy::new(50, 100, 2);
    load_active.set(false);
    load_seq.set(0);
    block_on(async {
        let sample_fut = run_battery_ocv_guarded(
            &awake.access,
            &mut sampler3,
            || (load_active.get(), load_seq.get()),
            Duration::from_millis(20),
            |on| divider_on.set(on),
            async { Some(3_900) },
        );
        let cancel_fut = embassy_time::Timer::after(Duration::from_millis(2));
        let _ = embassy_futures::select::select(sample_fut, cancel_fut).await;
    });
    assert!(!divider_on.get(), "divider must turn off on cancellation");
    assert!(awake.access.lock().can_light_sleep());
    assert_eq!(sampler3.ema_mv(), None);

    // 4. Clean quiet sample succeeds with a plain `&mut bool` (no `Cell`/`RefCell`) and updates EMA.
    let mut plain_divider_pin = false;
    let res4 = block_on(run_battery_ocv_guarded(
        &awake.access,
        &mut sampler3,
        || (load_active.get(), load_seq.get()),
        Duration::from_millis(1),
        |on| plain_divider_pin = on,
        async { Some(3_980) },
    ))
    .unwrap();
    assert_eq!(res4, Some(3_980));
    assert_eq!(sampler3.ema_mv(), Some(3_980));
    assert!(!plain_divider_pin);
    assert!(awake.access.lock().can_light_sleep());
}

#[test]
#[cfg(panic = "unwind")]
fn divider_enable_unwind_switches_off_once_before_unlock() {
    let mut lock = SleepLock::new();
    let mut ready = Ready::boot_stateless(&mut lock);
    let access = ready.awake();
    let mut calls = std::vec::Vec::new();
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        block_on(crate::runner::run_divider_adc_guarded(
            &access,
            Duration::from_ticks(0),
            |on| {
                calls.push((on, access.lock().active_light_guards()));
                if on {
                    panic!("pin raised before driver failure");
                }
            },
            async {},
        ))
    }));
    assert!(result.is_err());
    assert_eq!(calls, [(true, 1), (false, 1)]);
    assert!(access.lock().can_light_sleep());
}

#[test]
fn sleep_pin_planner_prevents_button_contention_fet_glitch_and_vrtc_wipe() {
    use miser::pins::PinNumber;
    use miser::sleep_plan::{InputPull, WakePinKind};

    use crate::sleep_planner::{
        ExpanderHoldPin, LeaseBit, LeaseMask, OutputSleepPolicy, PinDeclaration, PinElectricalRole,
        SleepPinPlanError, SleepPinPlanner,
    };

    let gnss_vrtc_lease = LeaseBit::new(0).unwrap();
    let k1_button = PinNumber::new(21).unwrap();
    let p0_14_fet = PinNumber::new(14).unwrap();
    let p0_08_vrtc = PinNumber::new(8).unwrap();
    let unused_pin = PinNumber::new(12).unwrap();
    let high_hiz_pin = PinNumber::new(70).unwrap();

    let mut planner = SleepPinPlanner::<8>::new();
    let btn_decl =
        PinDeclaration::mcu_input_pull_up(k1_button, Some(WakePinKind::UnconditionalExternal));
    assert_eq!(btn_decl.role(), PinElectricalRole::InputPullUp);
    planner.declare(btn_decl).unwrap();
    planner
        .declare(PinDeclaration::mcu_output(
            p0_14_fet,
            false,
            OutputSleepPolicy::Deassert,
        ))
        .unwrap();
    planner
        .declare(PinDeclaration::mcu_output(
            p0_08_vrtc,
            true,
            OutputSleepPolicy::AssertWhileLeased(gnss_vrtc_lease),
        ))
        .unwrap();
    planner
        .declare(PinDeclaration::mcu_hiz(unused_pin))
        .unwrap();
    planner
        .declare(PinDeclaration::mcu_hiz(high_hiz_pin))
        .unwrap();
    planner
        .declare(PinDeclaration::expander_output(
            0,
            1,
            false,
            OutputSleepPolicy::Deassert,
        ))
        .unwrap();

    // Duplicate pin declaration rejected without mutation.
    assert_eq!(
        planner.declare(PinDeclaration::mcu_output(
            k1_button,
            true,
            OutputSleepPolicy::KeepAsserted
        )),
        Err(SleepPinPlanError::DuplicateMcuPin(21))
    );

    // Invalid PIN_UNUSED power-latch pins rejected fail-closed.
    assert_eq!(
        planner.set_power_latch(miser::sleep_plan::PowerLatchMode::HoldPin {
            enable_pin: miser::pins::PIN_UNUSED,
            button_pin: None,
        }),
        Err(SleepPinPlanError::InvalidLatchPin(miser::pins::PIN_UNUSED))
    );
    assert_eq!(
        planner.set_power_latch(miser::sleep_plan::PowerLatchMode::HoldPin {
            enable_pin: 30,
            button_pin: Some(miser::pins::PIN_UNUSED),
        }),
        Err(SleepPinPlanError::InvalidLatchPin(miser::pins::PIN_UNUSED))
    );
    assert_eq!(
        planner.set_power_latch(miser::sleep_plan::PowerLatchMode::Dff {
            data_pin: 30,
            clock_pin: miser::pins::PIN_UNUSED,
        }),
        Err(SleepPinPlanError::InvalidLatchPin(miser::pins::PIN_UNUSED))
    );

    // ExpanderOutput with ReleaseHiZ is rejected instead of silently disappearing.
    assert_eq!(
        planner.declare(PinDeclaration::expander_output(
            0,
            2,
            false,
            OutputSleepPolicy::ReleaseHiZ,
        )),
        Err(SleepPinPlanError::UnsupportedExpanderHiZ {
            expander: 0,
            bit: 2,
        })
    );

    // Without GNSS lease: P0.14 active-low FET deasserts HIGH, P0.08 VRTC deasserts LOW,
    // GPIO21 is an input pull-up wake (never in sleep_holds), expander active-low CS deasserts HIGH.
    let unleased = planner.build(LeaseMask::EMPTY).unwrap();
    let holds = unleased.mcu_plan().sleep_holds();
    assert_eq!(holds.len(), 2);
    assert_eq!(holds[0].unwrap().pin, 14);
    assert!(holds[0].unwrap().high);
    assert_eq!(holds[1].unwrap().pin, 8);
    assert!(!holds[1].unwrap().high);
    assert_eq!(unleased.mcu_plan().wake_inputs().len(), 1);
    let wake = unleased.mcu_plan().wake_inputs()[0].unwrap();
    assert_eq!(wake.pin, 21);
    assert_eq!(wake.pull, InputPull::Up);
    assert!(wake.inverted);
    assert_eq!(
        unleased.expander_holds()[0],
        Some(ExpanderHoldPin {
            expander: 0,
            bit: 1,
            high: true,
        })
    );
    assert_ne!(unleased.hiz_mask() & (1u64 << 12), 0);
    assert!(unleased.is_hiz(unused_pin));
    assert!(unleased.is_hiz(high_hiz_pin));

    // With GNSS lease active: P0.08 VRTC stays HIGH!
    let leased = planner
        .build(LeaseMask::EMPTY.with(gnss_vrtc_lease))
        .unwrap();
    assert!(leased.mcu_plan().sleep_holds()[1].unwrap().high);
}

#[test]
fn expander_shadow_and_shared_spi_cs_guard_mutual_exclusion_and_fault_recovery() {
    use crate::spi_cs::{CsError, ExpanderBus, ExpanderError, ExpanderPin, ExpanderShadow};

    struct MockI2c {
        ports: [u8; 2],
        fail_on_call: Option<usize>,
        calls: usize,
    }
    impl ExpanderBus for MockI2c {
        type Error = &'static str;
        fn write_port(&mut self, port: usize, value: u8) -> Result<(), Self::Error> {
            let idx = self.calls;
            self.calls += 1;
            if self.fail_on_call == Some(idx) {
                return Err("i2c-nack");
            }
            self.ports[port] = value;
            Ok(())
        }
    }

    let ex_lora_cs = ExpanderPin::new(0, 1).unwrap();
    let ex_lcd_cs = ExpanderPin::new(0, 2).unwrap();
    let backlight = ExpanderPin::new(1, 0).unwrap();
    let cs_mask = [ex_lora_cs.mask() | ex_lcd_cs.mask(), 0];

    // Calls: 0,1 = init; 2 = set_pin(true); 3 = set_pin(false, FAIL);
    //        4 = acquire_cs(lora); 5 = release(lora, ok).
    let bus = MockI2c {
        ports: [0, 0],
        fail_on_call: Some(3),
        calls: 0,
    };
    let mut shadow = ExpanderShadow::init(bus, [0, 0], cs_mask).unwrap();
    assert_eq!(shadow.bus().ports[0], cs_mask[0]);
    assert_eq!(shadow.shadow_port(0), Some(cs_mask[0]));

    // Cannot twiddle CS pins via set_pin.
    assert_eq!(
        shadow.set_pin(ex_lora_cs, false),
        Err(ExpanderError::CsPinRequiresGuard)
    );

    // Non-CS pin works and rolls back on I2C error.
    shadow.set_pin(backlight, true).unwrap();
    assert_eq!(shadow.bus().ports[1], 1);
    assert_eq!(
        shadow.set_pin(backlight, false),
        Err(ExpanderError::Bus("i2c-nack"))
    );
    assert_eq!(shadow.shadow_port(1), Some(1));
    assert_eq!(shadow.bus().ports[1], 1);

    // Ambiguous acquire_cs I2C failure latches BusFault and blocks BOTH acquire_cs and set_pin.
    let acq_fail_bus = MockI2c {
        ports: [0, 0],
        fail_on_call: Some(2), // 0,1 = init; 2 = acquire_cs(lora) fails
        calls: 0,
    };
    let mut acq_shadow = ExpanderShadow::init(acq_fail_bus, [0, 0], cs_mask).unwrap();
    let mut spi = 0u32;
    assert!(matches!(
        acq_shadow.acquire_cs(&mut spi, ex_lora_cs),
        Err(CsError::Bus("i2c-nack"))
    ));
    assert!(acq_shadow.is_faulted());
    assert!(matches!(
        acq_shadow.acquire_cs(&mut spi, ex_lcd_cs),
        Err(CsError::BusFaulted)
    ));
    assert_eq!(
        acq_shadow.set_pin(backlight, true),
        Err(ExpanderError::BusFaulted)
    );
    acq_shadow.recover_all_cs_high().unwrap();
    assert!(!acq_shadow.is_faulted());
    assert_eq!(acq_shadow.bus().ports[0] & cs_mask[0], cs_mask[0]);

    // Acquire LoRa CS, fail release -> BusFault blocks LCD CS & set_pin until recovery.
    let rel_fail_bus = MockI2c {
        ports: [0, 0],
        fail_on_call: Some(3), // 0,1 = init; 2 = acquire_cs; 3 = release fails
        calls: 0,
    };
    let mut rel_shadow = ExpanderShadow::init(rel_fail_bus, [0, 0], cs_mask).unwrap();
    let mut g = rel_shadow.acquire_cs(&mut spi, ex_lora_cs).unwrap();
    *g.spi_mut() += 1;
    assert_eq!(g.release(), Err("i2c-nack"));
    assert!(rel_shadow.is_faulted());
    assert_eq!(rel_shadow.shadow_port(0), Some(rel_shadow.bus().ports[0]));

    assert!(matches!(
        rel_shadow.acquire_cs(&mut spi, ex_lcd_cs),
        Err(CsError::BusFaulted)
    ));
    assert_eq!(
        rel_shadow.set_pin(backlight, true),
        Err(ExpanderError::BusFaulted)
    );
    rel_shadow.recover_all_cs_high().unwrap();
    assert!(!rel_shadow.is_faulted());
    assert_eq!(rel_shadow.bus().ports[0] & cs_mask[0], cs_mask[0]);

    // Now LCD CS can be acquired and released cleanly.
    let g2 = rel_shadow.acquire_cs(&mut spi, ex_lcd_cs).unwrap();
    g2.release().unwrap();
    assert_eq!(rel_shadow.bus().ports[0] & cs_mask[0], cs_mask[0]);
}

#[test]
#[should_panic(expected = "SharedSpiCsGuard dropped without calling release")]
fn shared_spi_cs_guard_drop_without_release_trips_linear_bomb() {
    use crate::spi_cs::{ExpanderBus, ExpanderPin, ExpanderShadow};

    struct OkBus([u8; 1]);
    impl ExpanderBus for OkBus {
        type Error = ();
        fn write_port(&mut self, port: usize, value: u8) -> Result<(), ()> {
            self.0[port] = value;
            Ok(())
        }
    }
    let cs = ExpanderPin::new(0, 0).unwrap();
    let mut spi = ();
    let mut shadow = ExpanderShadow::init(OkBus([0]), [0], [cs.mask()]).unwrap();
    let _leaked = shadow.acquire_cs(&mut spi, cs).unwrap();
}
