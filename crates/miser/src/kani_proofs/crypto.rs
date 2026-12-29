//! Bounded CBMC (`cargo kani`) proofs for `miser::crypto`:
//! - NIST SP 800-90B RCT + APT continuous health monitor & fail-closed buffer scrubbing
//! - Consuming `UnverifiedCrypto<E> -> VerifiedCrypto<E>` boot-KAT typestate

use crate::crypto::{
    CryptoSelfTest, EntropyError, EntropyHealthError, EntropySource, HealthCheckedEntropy,
    HealthTestConfig, HealthTestConfigError, NistHealthMonitor, RawEntropySource, UnverifiedCrypto,
};

struct SymbolicTrng {
    startup_remaining: u16,
    bytes: [u8; 4],
    fail_source: bool,
}

impl RawEntropySource for SymbolicTrng {
    type Error = u8;

    fn fill_raw_bytes(&mut self, dest: &mut [u8]) -> Result<(), u8> {
        if self.startup_remaining > 0 {
            let mut i = 0usize;
            while i < dest.len() {
                // Deterministic 4-byte repeating pattern (0, 1, 2, 3) passes W=4, RCT=3, APT=3
                // and leaves apt_window_seen == 0 and rct_last == Some(3) after 1024 samples.
                dest[i] = (i & 3) as u8;
                i += 1;
            }
            self.startup_remaining = self.startup_remaining.saturating_sub(dest.len() as u16);
            return Ok(());
        }
        if self.fail_source {
            // Simulate partial write before hardware fault to verify scrubbing.
            if !dest.is_empty() {
                dest[0] = 0xAA;
            }
            return Err(0x55);
        }
        let mut i = 0usize;
        while i < dest.len() {
            dest[i] = self.bytes[i];
            i += 1;
        }
        Ok(())
    }
}

struct SymbolicKatEngine {
    pass: bool,
    runs: u8,
}

impl CryptoSelfTest for SymbolicKatEngine {
    type Error = u8;

    fn run_boot_kats(&mut self) -> Result<(), u8> {
        self.runs += 1;
        if self.pass {
            Ok(())
        } else {
            Err(0xEE)
        }
    }
}

/// Proof: SP 800-90B §4.3 startup gate — `fill_bytes()` fails closed with
/// `StartupTestNotRun` (and scrubs `dest`) before startup completion,
/// `run_startup_test_samples` enforces the hard `MIN_STARTUP_SAMPLES` (1024)
/// floor, and completing startup unlocks `fill_bytes()`.
#[kani::proof]
#[kani::unwind(6)]
fn proof_nist_startup_floor_and_pre_startup_gate() {
    let Ok(cfg) = HealthTestConfig::new(3, 4, 3) else {
        panic!("static valid config");
    };
    let mut rng = HealthCheckedEntropy::new(
        SymbolicTrng {
            startup_remaining: 4,
            bytes: [10, 20, 30, 40],
            fail_source: false,
        },
        cfg,
    );

    // 1. fill_bytes() MUST fail closed and scrub dest before startup test completes.
    assert!(!rng.is_startup_passed());
    let mut pre_buf: [u8; 4] = kani::any();
    assert!(
        rng.fill_bytes(&mut pre_buf)
            == Err(EntropyError::HealthFault(
                EntropyHealthError::StartupTestNotRun
            ))
    );
    let w: usize = kani::any();
    kani::assume(w < 4);
    assert!(pre_buf[w] == 0);
    kani::cover!(true, "fill_bytes rejected and scrubbed before startup test");

    // 2. Public API MUST reject any sample_count < 1024 (independent NIST SP 800-90B §4.3 oracle).
    let short_req: u16 = kani::any();
    kani::assume(short_req < 1024);
    assert!(
        rng.run_startup_test_samples(short_req)
            == Err(EntropyError::HealthFault(
                EntropyHealthError::InsufficientStartupSamples
            ))
    );
    assert!(!rng.is_startup_passed());
    kani::cover!(
        short_req == 1023,
        "1023-sample startup test rejected by 1024 floor"
    );

    // 3. Completing startup unlocks fill_bytes().
    assert!(rng.run_startup_test_with_floor(4, 4) == Ok(()));
    assert!(rng.is_startup_passed());
    let mut post_buf = [0u8; 4];
    assert!(rng.fill_bytes(&mut post_buf) == Ok(()));
    assert!(post_buf[w] == [10, 20, 30, 40][w]);
    kani::cover!(true, "fill_bytes accepted after startup test");
}

/// Proof: SP 800-90B §4.3 startup revocation — a failed `run_startup_test_samples`
/// rerun after startup passed revokes `is_startup_passed` and causes `fill_bytes()`
/// to fail closed (scrubbing `dest`); re-passing re-authorizes output and
/// `reset_health()` re-arms `StartupTestNotRun`.
#[kani::proof]
#[kani::unwind(6)]
fn proof_nist_startup_revocation_on_failed_rerun_and_reset() {
    let Ok(cfg) = HealthTestConfig::new(3, 4, 3) else {
        panic!("static valid config");
    };
    let mut rng = HealthCheckedEntropy::new(
        SymbolicTrng {
            startup_remaining: 4,
            bytes: [10, 20, 30, 40],
            fail_source: false,
        },
        cfg,
    );
    let w: usize = kani::any();
    kani::assume(w < 4);

    // Start in an authorized post-startup state.
    assert!(rng.run_startup_test_with_floor(4, 4) == Ok(()));
    assert!(rng.is_startup_passed());

    // 1. A subsequent failing run_startup_test_samples() revokes startup authorization
    //    and causes fill_bytes() to fail closed with StartupTestNotRun and scrub dest.
    let rerun_short: u16 = kani::any();
    kani::assume(rerun_short < 1024);
    assert!(
        rng.run_startup_test_samples(rerun_short)
            == Err(EntropyError::HealthFault(
                EntropyHealthError::InsufficientStartupSamples
            ))
    );
    assert!(!rng.is_startup_passed());
    let mut after_failed_rerun: [u8; 4] = kani::any();
    assert!(
        rng.fill_bytes(&mut after_failed_rerun)
            == Err(EntropyError::HealthFault(
                EntropyHealthError::StartupTestNotRun
            ))
    );
    assert!(after_failed_rerun[w] == 0);
    kani::cover!(
        rerun_short == 1023,
        "failed startup rerun revokes is_startup_passed and blocks fill_bytes"
    );

    // 2. Re-passing startup re-authorizes output; reset_health() re-arms the gate.
    assert!(rng.run_startup_test_with_floor(4, 4) == Ok(()));
    assert!(rng.is_startup_passed());
    rng.reset_health();
    assert!(!rng.is_startup_passed());
    let mut after_reset: [u8; 4] = kani::any();
    assert!(
        rng.fill_bytes(&mut after_reset)
            == Err(EntropyError::HealthFault(
                EntropyHealthError::StartupTestNotRun
            ))
    );
    assert!(after_reset[w] == 0);
    kani::cover!(true, "reset_health re-arms StartupTestNotRun gate");
}

/// Proof: `HealthTestConfig::new` bounds, exact NIST SP 800-90B RCT + APT
/// trigger boundaries after startup completion, latched fail-closed behavior,
/// and destination scrubbing on every error path.
#[kani::proof]
#[kani::unwind(6)]
fn proof_nist_health_monitor_rct_apt_latch_and_scrub() {
    // 1. Independent config validation oracle.
    let rc: u16 = kani::any();
    let aw: u16 = kani::any();
    let ac: u16 = kani::any();
    let cfg_res = HealthTestConfig::new(rc, aw, ac);
    if rc < 2 {
        assert!(cfg_res == Err(HealthTestConfigError::InvalidRctCutoff));
    } else if aw < 2 {
        assert!(cfg_res == Err(HealthTestConfigError::InvalidAptWindow));
    } else if ac < 2 || ac > aw {
        assert!(cfg_res == Err(HealthTestConfigError::InvalidAptCutoff));
    } else {
        let Ok(c) = cfg_res else {
            panic!("valid config must succeed");
        };
        assert!(c.rct_cutoff() == rc && c.apt_window() == aw && c.apt_cutoff() == ac);
    }
    kani::cover!(
        cfg_res == Err(HealthTestConfigError::InvalidAptCutoff),
        "invalid APT cutoff rejected"
    );

    // 2. Exact RCT + APT oracle over a 4-byte stream after startup completion
    //    (continuing from rct_last == Some(3), rct_run == 1 after the 4-byte 0..3 startup stream).
    let Ok(cfg) = HealthTestConfig::new(3, 4, 3) else {
        panic!("static valid config");
    };
    let samples: [u8; 4] = kani::any();
    let fail_source: bool = kani::any();
    let mut dest: [u8; 4] = kani::any();
    let mut rng = HealthCheckedEntropy::new(
        SymbolicTrng {
            startup_remaining: 4,
            bytes: samples,
            fail_source,
        },
        cfg,
    );
    assert!(rng.run_startup_test_with_floor(4, 4) == Ok(()));
    assert!(rng.is_startup_passed());
    assert!(rng.monitor().apt_window_seen() == 0);

    let res = rng.fill_bytes(&mut dest);

    let rct_trip_prev01 = samples[0] == 3 && samples[1] == 3;
    let rct_trip_012 = samples[0] == samples[1] && samples[1] == samples[2];
    let rct_trip_123 = samples[1] == samples[2] && samples[2] == samples[3];
    let mut apt_matches = 1u8;
    if samples[1] == samples[0] {
        apt_matches += 1;
    }
    if samples[2] == samples[0] {
        apt_matches += 1;
    }
    if samples[3] == samples[0] {
        apt_matches += 1;
    }
    let apt_trip = apt_matches >= 3;

    if fail_source {
        assert!(res == Err(EntropyError::Source(0x55)));
        let w: usize = kani::any();
        kani::assume(w < 4);
        assert!(dest[w] == 0);
        kani::cover!(true, "source error scrubbed destination");
    } else if rct_trip_prev01 || rct_trip_012 || rct_trip_123 {
        assert!(
            res == Err(EntropyError::HealthFault(
                EntropyHealthError::RepetitionCountExceeded
            ))
        );
        let w: usize = kani::any();
        kani::assume(w < 4);
        assert!(dest[w] == 0);
        assert!(!rng.is_healthy());
        kani::cover!(true, "RCT tripped and scrubbed destination");
    } else if apt_trip {
        assert!(
            res == Err(EntropyError::HealthFault(
                EntropyHealthError::AdaptiveProportionExceeded
            ))
        );
        let w: usize = kani::any();
        kani::assume(w < 4);
        assert!(dest[w] == 0);
        assert!(!rng.is_healthy());
        kani::cover!(true, "APT tripped and scrubbed destination");
    } else {
        assert!(res == Ok(()));
        let w: usize = kani::any();
        kani::assume(w < 4);
        assert!(dest[w] == samples[w]);
        assert!(rng.monitor().apt_window_seen() == 0);
        kani::cover!(true, "healthy 4-byte draw passed after startup test");
    }

    // 3. Latched fault stays fail-closed until reset_health().
    if !rng.is_healthy() {
        let mut next_buf = [0xFFu8; 4];
        let second = rng.fill_bytes(&mut next_buf);
        assert!(matches!(second, Err(EntropyError::HealthFault(_))));
        let w: usize = kani::any();
        kani::assume(w < 4);
        assert!(next_buf[w] == 0);
        rng.reset_health();
        assert!(rng.is_healthy());
        assert!(!rng.is_startup_passed());
        kani::cover!(true, "latched fault stayed closed and recovered on reset");
    }

    // 4. Direct NistHealthMonitor reset clears counters.
    let mut mon = NistHealthMonitor::new(cfg);
    assert!(mon.feed_sample(7) == Ok(()));
    mon.reset();
    assert!(mon.rct_run_count() == 0 && mon.apt_window_seen() == 0 && mon.apt_match_count() == 0);
}

/// Proof: `UnverifiedCrypto::verify_kats` executes KATs exactly once and promotes to
/// `VerifiedCrypto<E>` iff `run_boot_kats()` returns `Ok(())`.
#[kani::proof]
fn proof_verified_crypto_typestate_fail_closed() {
    let pass: bool = kani::any();
    let unverified = UnverifiedCrypto::new(SymbolicKatEngine { pass, runs: 0 });
    let res = unverified.verify_kats();
    if pass {
        let Ok(verified) = res else {
            panic!("passing KAT must yield VerifiedCrypto");
        };
        assert!(verified.engine().runs == 1);
        kani::cover!(true, "KAT pass yields VerifiedCrypto");
    } else {
        let Err(err) = res else {
            panic!("failing KAT must not yield VerifiedCrypto");
        };
        assert!(*err.error() == 0xEE);
        kani::cover!(true, "KAT failure rejects promotion");
    }
}
