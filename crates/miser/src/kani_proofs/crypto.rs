//! Bounded CBMC (`cargo kani`) proofs for `miser::crypto`:
//! - NIST SP 800-90B RCT + APT continuous health monitor & fail-closed buffer scrubbing
//! - Consuming `UnverifiedCrypto<E> -> VerifiedCrypto<E>` boot-KAT typestate

use crate::crypto::{
    CryptoSelfTest, EntropyError, EntropyHealthError, EntropySource, HealthCheckedEntropy,
    HealthTestConfig, HealthTestConfigError, NistHealthMonitor, RawEntropySource, UnverifiedCrypto,
};

struct SymbolicTrng {
    bytes: [u8; 4],
    fail_source: bool,
}

impl RawEntropySource for SymbolicTrng {
    type Error = u8;

    fn fill_raw_bytes(&mut self, dest: &mut [u8]) -> Result<(), u8> {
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

/// Proof: `HealthTestConfig::new` bounds, NIST SP 800-90B RCT + APT exact trigger
/// boundaries, latched fail-closed behavior across subsequent calls, and mandatory
/// destination buffer scrubbing on every error path.
#[kani::proof]
#[kani::unwind(8)]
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

    // 2. Exact RCT + APT oracle over a 4-byte stream with rct_cutoff=3, apt_window=4, apt_cutoff=3.
    let Ok(cfg) = HealthTestConfig::new(3, 4, 3) else {
        panic!("static valid config");
    };
    let samples: [u8; 4] = kani::any();
    let fail_source: bool = kani::any();
    let mut dest: [u8; 4] = kani::any();
    let mut rng = HealthCheckedEntropy::new(
        SymbolicTrng {
            bytes: samples,
            fail_source,
        },
        cfg,
    );

    let res = rng.fill_bytes(&mut dest);

    // Independent oracle for 4-byte stream (W=4, RCT_C=3, APT_C=3):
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
        // Destination MUST be scrubbed to zero on hardware error!
        let w: usize = kani::any();
        kani::assume(w < 4);
        assert!(dest[w] == 0);
        kani::cover!(true, "source error scrubbed destination");
    } else if rct_trip_012 {
        // RCT runs before APT on sample[2]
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
    } else if rct_trip_123 {
        assert!(
            res == Err(EntropyError::HealthFault(
                EntropyHealthError::RepetitionCountExceeded
            ))
        );
        let w: usize = kani::any();
        kani::assume(w < 4);
        assert!(dest[w] == 0);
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
        // Window of length 4 completed cleanly and reset for next window.
        assert!(rng.monitor().apt_window_seen() == 0);
        kani::cover!(true, "healthy 4-byte draw passed and rolled APT window");
    }

    // 3. Latched fault MUST stay fail-closed across subsequent calls until reset_health().
    if !rng.is_healthy() {
        let mut next_buf = [0xFFu8; 4];
        let second = rng.fill_bytes(&mut next_buf);
        assert!(matches!(second, Err(EntropyError::HealthFault(_))));
        let w: usize = kani::any();
        kani::assume(w < 4);
        assert!(next_buf[w] == 0);
        rng.reset_health();
        assert!(rng.is_healthy());
        kani::cover!(true, "latched fault stayed closed and recovered on reset");
    }

    // 4. Startup health test MUST fail closed when sample_count < apt_window (e.g. 0..4),
    //    and succeeds only after screening at least one complete APT window (4 samples).
    let req_samples: u16 = kani::any();
    kani::assume(req_samples <= 4);
    let mut startup_rng = HealthCheckedEntropy::new(
        SymbolicTrng {
            bytes: [1, 2, 3, 4],
            fail_source: false,
        },
        cfg,
    );
    let startup_res = startup_rng.run_startup_test_samples(req_samples);
    if req_samples < 4 {
        assert!(
            startup_res
                == Err(EntropyError::HealthFault(
                    EntropyHealthError::InsufficientStartupSamples
                ))
        );
        kani::cover!(
            req_samples == 0,
            "zero-sample startup test rejected fail-closed"
        );
    } else {
        assert!(startup_res == Ok(()));
        assert!(startup_rng.monitor().apt_window_seen() == 0);
        kani::cover!(true, "full-APT-window startup test accepted");
    }

    // 5. Direct NistHealthMonitor reset clears counters.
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
