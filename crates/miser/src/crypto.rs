//! NIST SP 800-90B continuous TRNG health tests (RCT + APT) and consuming
//! `UnverifiedCrypto<E> -> VerifiedCrypto<E>` boot-KAT typestate.
//!
//! All health-test arithmetic is strictly integer-only (`u16`/`u8`, zero floats,
//! zero 64-bit division), fail-closed on fault, and scrubs destination buffers on
//! any error so partial or unverified entropy is never exposed to callers.

/// Minimum consecutive startup samples mandated by NIST SP 800-90B §4.3.
pub const MIN_STARTUP_SAMPLES: u16 = 1024;

/// NIST SP 800-90B continuous health test failure classification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EntropyHealthError {
    /// Repetition Count Test (SP 800-90B §4.4.1): consecutive identical samples
    /// reached or exceeded `rct_cutoff`.
    RepetitionCountExceeded,
    /// Adaptive Proportion Test (SP 800-90B §4.4.2): occurrences of the window
    /// reference sample reached or exceeded `apt_cutoff` within `apt_window`.
    AdaptiveProportionExceeded,
    /// Startup health test (SP 800-90B §4.3) requested fewer samples than
    /// `max(MIN_STARTUP_SAMPLES, config.apt_window())`.
    InsufficientStartupSamples,
    /// Startup health test (SP 800-90B §4.3) has not completed since
    /// initialization or [`HealthCheckedEntropy::reset_health`].
    StartupTestNotRun,
}

/// Failure returned by [`HealthCheckedEntropy`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EntropyError<E> {
    /// Underlying raw TRNG hardware/driver returned an error.
    Source(E),
    /// Continuous health test latched a fault (fail-closed until explicit reset).
    HealthFault(EntropyHealthError),
}

/// Configuration validation error for [`HealthTestConfig`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HealthTestConfigError {
    /// `rct_cutoff` must be at least 2 (a cutoff of 0 or 1 would reject every first sample).
    InvalidRctCutoff,
    /// `apt_window` must be at least 2.
    InvalidAptWindow,
    /// `apt_cutoff` must satisfy `2 <= apt_cutoff <= apt_window`.
    InvalidAptCutoff,
}

/// Validated integer parameters for NIST SP 800-90B RCT (§4.4.1) and APT (§4.4.2).
///
/// Construct via [`HealthTestConfig::new`] or the standard presets
/// ([`Self::NIST_NON_BINARY_DEFAULT`], [`Self::NIST_BINARY_DEFAULT`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HealthTestConfig {
    rct_cutoff: u16,
    apt_window: u16,
    apt_cutoff: u16,
}

impl HealthTestConfig {
    /// Conservative SP 800-90B byte-oriented (non-binary, `W = 512`) preset for
    /// 8-bit TRNG samples with `H >= 1` bit/sample (`alpha = 2^-20`):
    /// `rct_cutoff = 21`, `apt_window = 512`, `apt_cutoff = 325`.
    pub const NIST_NON_BINARY_DEFAULT: Self = Self {
        rct_cutoff: 21,
        apt_window: 512,
        apt_cutoff: 325,
    };

    /// Conservative SP 800-90B binary (`W = 1024`) preset (`H >= 1` bit/sample,
    /// `alpha = 2^-20`): `rct_cutoff = 21`, `apt_window = 1024`, `apt_cutoff = 589`.
    pub const NIST_BINARY_DEFAULT: Self = Self {
        rct_cutoff: 21,
        apt_window: 1024,
        apt_cutoff: 589,
    };

    /// Validate and construct a [`HealthTestConfig`].
    ///
    /// Enforces `rct_cutoff >= 2`, `apt_window >= 2`, and `2 <= apt_cutoff <= apt_window`.
    pub const fn new(
        rct_cutoff: u16,
        apt_window: u16,
        apt_cutoff: u16,
    ) -> Result<Self, HealthTestConfigError> {
        if rct_cutoff < 2 {
            return Err(HealthTestConfigError::InvalidRctCutoff);
        }
        if apt_window < 2 {
            return Err(HealthTestConfigError::InvalidAptWindow);
        }
        if apt_cutoff < 2 || apt_cutoff > apt_window {
            return Err(HealthTestConfigError::InvalidAptCutoff);
        }
        Ok(Self {
            rct_cutoff,
            apt_window,
            apt_cutoff,
        })
    }

    #[inline]
    pub const fn rct_cutoff(&self) -> u16 {
        self.rct_cutoff
    }

    #[inline]
    pub const fn apt_window(&self) -> u16 {
        self.apt_window
    }

    #[inline]
    pub const fn apt_cutoff(&self) -> u16 {
        self.apt_cutoff
    }
}

/// Pure, integer-only NIST SP 800-90B continuous health monitor running both
/// Repetition Count Test (RCT) and Adaptive Proportion Test (APT).
///
/// Faults are **latched fail-closed**: once either test trips, every subsequent
/// [`Self::feed_sample`] returns `Err(latched_fault)` until [`Self::reset`] is
/// called explicitly after hardware re-initialization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NistHealthMonitor {
    config: HealthTestConfig,
    rct_last: Option<u8>,
    rct_run: u16,
    apt_ref: Option<u8>,
    apt_seen: u16,
    apt_matches: u16,
    fault: Option<EntropyHealthError>,
}

impl NistHealthMonitor {
    /// Create a fresh monitor with the given validated [`HealthTestConfig`].
    pub const fn new(config: HealthTestConfig) -> Self {
        Self {
            config,
            rct_last: None,
            rct_run: 0,
            apt_ref: None,
            apt_seen: 0,
            apt_matches: 0,
            fault: None,
        }
    }

    #[inline]
    pub const fn config(&self) -> HealthTestConfig {
        self.config
    }

    #[inline]
    pub const fn fault(&self) -> Option<EntropyHealthError> {
        self.fault
    }

    #[inline]
    pub const fn is_healthy(&self) -> bool {
        self.fault.is_none()
    }

    #[inline]
    pub const fn rct_run_count(&self) -> u16 {
        self.rct_run
    }

    #[inline]
    pub const fn apt_window_seen(&self) -> u16 {
        self.apt_seen
    }

    #[inline]
    pub const fn apt_match_count(&self) -> u16 {
        self.apt_matches
    }

    /// Reset all RCT/APT counters and clear any latched fault.
    ///
    /// Call only after resetting/re-initializing the underlying TRNG hardware.
    pub fn reset(&mut self) {
        self.rct_last = None;
        self.rct_run = 0;
        self.apt_ref = None;
        self.apt_seen = 0;
        self.apt_matches = 0;
        self.fault = None;
    }

    /// Feed a single raw noise sample through both RCT and APT.
    pub fn feed_sample(&mut self, sample: u8) -> Result<(), EntropyHealthError> {
        if let Some(latched) = self.fault {
            return Err(latched);
        }
        self.step_rct(sample)?;
        self.step_apt(sample)?;
        Ok(())
    }

    /// Feed a slice of raw noise samples, stopping immediately on the first fault.
    pub fn feed_slice(&mut self, samples: &[u8]) -> Result<(), EntropyHealthError> {
        let mut i = 0usize;
        while i < samples.len() {
            self.feed_sample(samples[i])?;
            i += 1;
        }
        Ok(())
    }

    fn step_rct(&mut self, sample: u8) -> Result<(), EntropyHealthError> {
        match self.rct_last {
            Some(prev) if prev == sample => {
                self.rct_run = self.rct_run.saturating_add(1);
                if self.rct_run >= self.config.rct_cutoff {
                    let err = EntropyHealthError::RepetitionCountExceeded;
                    self.fault = Some(err);
                    return Err(err);
                }
            }
            _ => {
                self.rct_last = Some(sample);
                self.rct_run = 1;
            }
        }
        Ok(())
    }

    fn step_apt(&mut self, sample: u8) -> Result<(), EntropyHealthError> {
        let Some(reference) = self.apt_ref else {
            self.apt_ref = Some(sample);
            self.apt_seen = 1;
            self.apt_matches = 1;
            return Ok(());
        };
        self.apt_seen = self.apt_seen.saturating_add(1);
        if sample == reference {
            self.apt_matches = self.apt_matches.saturating_add(1);
            if self.apt_matches >= self.config.apt_cutoff {
                let err = EntropyHealthError::AdaptiveProportionExceeded;
                self.fault = Some(err);
                return Err(err);
            }
        }
        if self.apt_seen >= self.config.apt_window {
            self.apt_ref = None;
            self.apt_seen = 0;
            self.apt_matches = 0;
        }
        Ok(())
    }
}

/// Low-level hardware TRNG backend returning raw, unscreened entropy bytes.
pub trait RawEntropySource {
    type Error;

    /// Fill `dest` with raw bytes from the hardware noise source.
    fn fill_raw_bytes(&mut self, dest: &mut [u8]) -> Result<(), Self::Error>;
}

/// Health-checked entropy source safe for cryptographic key/nonce generation.
pub trait EntropySource {
    type Error;

    /// Fill `dest` with health-checked entropy bytes.
    ///
    /// Implementations MUST fail closed and scrub `dest` on any error.
    fn fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), Self::Error>;
}

/// Wraps a [`RawEntropySource`] with a continuous [`NistHealthMonitor`].
///
/// Fail-closed: any hardware error or RCT/APT fault immediately zeroes `dest`
/// and returns `Err(...)`. Health faults stay latched until [`Self::reset_health`]
/// is explicitly invoked after hardware recovery.
///
/// ```compile_fail,E0277
/// use miser::crypto::{HealthCheckedEntropy, HealthTestConfig, RawEntropySource};
/// #[derive(Clone)]
/// struct DummyTrng;
/// impl RawEntropySource for DummyTrng {
///     type Error = ();
///     fn fill_raw_bytes(&mut self, dest: &mut [u8]) -> Result<(), ()> {
///         dest.fill(0xA5);
///         Ok(())
///     }
/// }
/// fn require_clone<T: Clone>(_: T) {}
/// let h = HealthCheckedEntropy::new(DummyTrng, HealthTestConfig::NIST_NON_BINARY_DEFAULT);
/// require_clone(h);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::crypto::{EntropySource, HealthCheckedEntropy, HealthTestConfig, RawEntropySource};
/// struct CounterTrng(u8);
/// impl RawEntropySource for CounterTrng {
///     type Error = ();
///     fn fill_raw_bytes(&mut self, dest: &mut [u8]) -> Result<(), ()> {
///         for b in dest.iter_mut() {
///             *b = self.0;
///             self.0 = self.0.wrapping_add(1);
///         }
///         Ok(())
///     }
/// }
/// let mut rng = HealthCheckedEntropy::new(CounterTrng(1), HealthTestConfig::NIST_NON_BINARY_DEFAULT);
/// rng.run_startup_test().unwrap();
/// let mut out = [0u8; 8];
/// rng.fill_bytes(&mut out).unwrap();
/// assert_eq!(out, [1, 2, 3, 4, 5, 6, 7, 8]);
/// ```
pub struct HealthCheckedEntropy<R> {
    raw: R,
    monitor: NistHealthMonitor,
    startup_passed: bool,
}

impl<R> HealthCheckedEntropy<R> {
    /// Wrap `raw` with a fresh [`NistHealthMonitor`].
    ///
    /// [`EntropySource::fill_bytes`] fails closed with
    /// [`EntropyHealthError::StartupTestNotRun`] until
    /// [`Self::run_startup_test`] succeeds.
    pub const fn new(raw: R, config: HealthTestConfig) -> Self {
        Self {
            raw,
            monitor: NistHealthMonitor::new(config),
            startup_passed: false,
        }
    }

    #[inline]
    pub const fn monitor(&self) -> &NistHealthMonitor {
        &self.monitor
    }

    #[inline]
    pub const fn is_healthy(&self) -> bool {
        self.monitor.is_healthy()
    }

    /// Returns `true` only after [`Self::run_startup_test`] (or
    /// [`Self::run_startup_test_samples`] with at least
    /// `max(MIN_STARTUP_SAMPLES, apt_window)`) has succeeded since init or reset.
    #[inline]
    pub const fn is_startup_passed(&self) -> bool {
        self.startup_passed
    }

    /// Explicitly reset the latched health monitor after TRNG hardware recovery.
    ///
    /// Also clears `startup_passed`, requiring a fresh [`Self::run_startup_test`]
    /// before [`EntropySource::fill_bytes`] will release entropy again.
    pub fn reset_health(&mut self) {
        self.monitor.reset();
        self.startup_passed = false;
    }

    /// Consume the wrapper and recover the underlying raw TRNG.
    pub fn into_raw(self) -> R {
        self.raw
    }
}

impl<R: RawEntropySource> HealthCheckedEntropy<R> {
    /// Execute the NIST SP 800-90B §4.3 startup health test over at least
    /// `max(MIN_STARTUP_SAMPLES (1024), config.apt_window())` consecutive raw
    /// samples, discarding all startup output after scrubbing the stack scratch buffer.
    pub fn run_startup_test(&mut self) -> Result<(), EntropyError<R::Error>> {
        let min_samples = MIN_STARTUP_SAMPLES.max(self.monitor.config().apt_window());
        self.run_startup_test_samples(min_samples)
    }

    /// Execute a startup health test over `sample_count` raw samples in bounded
    /// 32-byte stack chunks.
    ///
    /// Clears `startup_passed` on entry so any failed re-run (including
    /// `InsufficientStartupSamples` or a mid-run hardware/health fault) revokes
    /// operational entropy output until a subsequent startup test succeeds.
    ///
    /// Fails closed with [`EntropyHealthError::InsufficientStartupSamples`] if
    /// `sample_count < max(MIN_STARTUP_SAMPLES (1024), config.apt_window())` so
    /// startup screening can never bypass the NIST SP 800-90B §4.3 floor.
    pub fn run_startup_test_samples(
        &mut self,
        sample_count: u16,
    ) -> Result<(), EntropyError<R::Error>> {
        let min_samples = MIN_STARTUP_SAMPLES.max(self.monitor.config().apt_window());
        self.run_startup_test_inner(sample_count, min_samples)
    }

    #[cfg(kani)]
    pub(crate) fn run_startup_test_with_floor(
        &mut self,
        sample_count: u16,
        min_samples: u16,
    ) -> Result<(), EntropyError<R::Error>> {
        self.run_startup_test_inner(sample_count, min_samples)
    }

    fn run_startup_test_inner(
        &mut self,
        mut sample_count: u16,
        min_samples: u16,
    ) -> Result<(), EntropyError<R::Error>> {
        self.startup_passed = false;
        if sample_count < min_samples {
            return Err(EntropyError::HealthFault(
                EntropyHealthError::InsufficientStartupSamples,
            ));
        }
        let used = if sample_count < 32 {
            sample_count as usize
        } else {
            32
        };
        let mut scratch = [0u8; 32];
        let mut result = Ok(());
        while sample_count > 0 {
            let chunk = if sample_count < 32 {
                sample_count as usize
            } else {
                32
            };
            if let Err(err) = self.fill_bytes_unchecked_startup(&mut scratch[..chunk]) {
                result = Err(err);
                break;
            }
            sample_count -= chunk as u16;
        }
        scrub_bytes(&mut scratch[..used]);
        if result.is_ok() {
            self.startup_passed = true;
        }
        result
    }

    fn fill_bytes_unchecked_startup(
        &mut self,
        dest: &mut [u8],
    ) -> Result<(), EntropyError<R::Error>> {
        if let Some(latched) = self.monitor.fault() {
            scrub_bytes(dest);
            return Err(EntropyError::HealthFault(latched));
        }
        if let Err(err) = self.raw.fill_raw_bytes(dest) {
            scrub_bytes(dest);
            return Err(EntropyError::Source(err));
        }
        if let Err(fault) = self.monitor.feed_slice(dest) {
            scrub_bytes(dest);
            return Err(EntropyError::HealthFault(fault));
        }
        Ok(())
    }
}

impl<R: RawEntropySource> EntropySource for HealthCheckedEntropy<R> {
    type Error = EntropyError<R::Error>;

    fn fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), Self::Error> {
        if !self.startup_passed {
            scrub_bytes(dest);
            return Err(EntropyError::HealthFault(
                EntropyHealthError::StartupTestNotRun,
            ));
        }
        self.fill_bytes_unchecked_startup(dest)
    }
}

/// Best-effort safe-Rust zeroing under `#![forbid(unsafe_code)]` with zero external
/// dependencies.
///
/// **Security note:** `core::hint::black_box` is a compiler optimization hint, not a
/// formal guarantee against dead-store elimination (DSE). For sensitive cryptographic
/// key material, perform hardware-backed or `volatile` zeroization at the HAL /
/// family crate boundary.
#[inline]
fn scrub_bytes(buf: &mut [u8]) {
    let mut i = 0usize;
    while i < buf.len() {
        buf[i] = 0;
        i += 1;
    }
    core::hint::black_box(buf);
}

/// Hardware or software crypto provider capable of executing power-on NIST/FIPS
/// Known-Answer Tests (KATs) before operational use.
pub trait CryptoSelfTest {
    type Error;

    /// Run power-on Known-Answer Tests (AES/SHA/AEAD/TRNG).
    /// Must return `Ok(())` only when every KAT matches its pinned reference vector.
    fn run_boot_kats(&mut self) -> Result<(), Self::Error>;
}

/// Failure returned when [`UnverifiedCrypto::verify_kats`] rejects a crypto engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CryptoKatError<E> {
    error: E,
}

impl<E> CryptoKatError<E> {
    #[inline]
    pub const fn error(&self) -> &E {
        &self.error
    }

    #[inline]
    pub fn into_inner(self) -> E {
        self.error
    }
}

/// Unverified crypto engine wrapper before boot Known-Answer Tests have passed.
///
/// Deliberately exposes **no** access to the inner engine `E` and implements
/// neither `Clone` nor `Copy`. The only way to obtain an operational
/// [`VerifiedCrypto<E>`] is via the consuming [`Self::verify_kats`] transition.
///
/// ```compile_fail
/// use miser::crypto::UnverifiedCrypto;
/// struct MockEngine(u8);
/// let unverified = UnverifiedCrypto::new(MockEngine(7));
/// // Cannot access the inner engine before KAT verification:
/// let _ = unverified.engine();
/// ```
///
/// ```compile_fail,E0277
/// use miser::crypto::UnverifiedCrypto;
/// #[derive(Clone)]
/// struct MockEngine;
/// fn require_clone<T: Clone>(_: T) {}
/// let unverified = UnverifiedCrypto::new(MockEngine);
/// require_clone(unverified);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::crypto::{CryptoSelfTest, UnverifiedCrypto};
/// struct MockEngine(u8);
/// impl CryptoSelfTest for MockEngine {
///     type Error = ();
///     fn run_boot_kats(&mut self) -> Result<(), ()> {
///         self.0 = 42;
///         Ok(())
///     }
/// }
/// let verified = UnverifiedCrypto::new(MockEngine(0)).verify_kats().unwrap();
/// assert_eq!(verified.engine().0, 42);
/// ```
#[must_use = "call verify_kats() to promote UnverifiedCrypto into VerifiedCrypto"]
pub struct UnverifiedCrypto<E> {
    engine: E,
}

impl<E> UnverifiedCrypto<E> {
    /// Wrap an unverified crypto engine at boot.
    pub const fn new(engine: E) -> Self {
        Self { engine }
    }

    /// Consume `self`, execute boot KATs on the wrapped engine, and return a
    /// non-transferable [`VerifiedCrypto<E>`] on success.
    ///
    /// On KAT failure, the engine is consumed and dropped so it cannot be used.
    pub fn verify_kats(mut self) -> Result<VerifiedCrypto<E>, CryptoKatError<E::Error>>
    where
        E: CryptoSelfTest,
    {
        match self.engine.run_boot_kats() {
            Ok(()) => Ok(VerifiedCrypto {
                engine: self.engine,
            }),
            Err(error) => Err(CryptoKatError { error }),
        }
    }
}

/// Non-transferable typestate proof that boot KATs passed on this exact engine `E`.
///
/// - Private `engine` field prevents forging without [`UnverifiedCrypto::verify_kats`].
/// - Zero `verified: bool` flags; the type itself is the proof.
/// - `!Clone` and `!Copy`, and owns `E` directly so verification of one engine
///   cannot be transferred to a different unverified instance.
///
/// ```compile_fail,E0451
/// use miser::crypto::VerifiedCrypto;
/// struct MockEngine;
/// // Cannot construct VerifiedCrypto directly (private field):
/// let _forged = VerifiedCrypto { engine: MockEngine };
/// ```
///
/// ```compile_fail,E0277
/// use miser::crypto::{CryptoSelfTest, UnverifiedCrypto, VerifiedCrypto};
/// #[derive(Clone)]
/// struct MockEngine;
/// impl CryptoSelfTest for MockEngine {
///     type Error = ();
///     fn run_boot_kats(&mut self) -> Result<(), ()> { Ok(()) }
/// }
/// fn require_clone<T: Clone>(_: T) {}
/// let verified: VerifiedCrypto<MockEngine> = UnverifiedCrypto::new(MockEngine).verify_kats().unwrap();
/// require_clone(verified);
/// ```
///
/// ```compile_fail,E0599
/// use miser::crypto::{CryptoSelfTest, UnverifiedCrypto};
/// struct MockEngine(u8);
/// impl CryptoSelfTest for MockEngine {
///     type Error = ();
///     fn run_boot_kats(&mut self) -> Result<(), ()> { Ok(()) }
/// }
/// let mut verified = UnverifiedCrypto::new(MockEngine(1)).verify_kats().unwrap();
/// // Cannot obtain `&mut E` to swap in an unverified engine:
/// *verified.engine_mut() = MockEngine(0);
/// ```
///
/// Compiling twin:
/// ```
/// use miser::crypto::{CryptoSelfTest, UnverifiedCrypto, VerifiedCrypto};
/// struct MockEngine { kat_runs: u8 }
/// impl CryptoSelfTest for MockEngine {
///     type Error = &'static str;
///     fn run_boot_kats(&mut self) -> Result<(), Self::Error> {
///         self.kat_runs += 1;
///         Ok(())
///     }
/// }
/// fn use_verified(crypto: &VerifiedCrypto<MockEngine>) -> u8 {
///     crypto.engine().kat_runs
/// }
/// let verified = UnverifiedCrypto::new(MockEngine { kat_runs: 0 }).verify_kats().unwrap();
/// assert_eq!(use_verified(&verified), 1);
/// let raw = verified.into_inner();
/// assert_eq!(raw.kat_runs, 1);
/// ```
#[must_use = "VerifiedCrypto holds the KAT-verified engine"]
pub struct VerifiedCrypto<E> {
    engine: E,
}

impl<E> VerifiedCrypto<E> {
    /// Immutable access to the KAT-verified engine.
    #[inline]
    pub const fn engine(&self) -> &E {
        &self.engine
    }

    /// Consume the verification witness and return the underlying engine `E`.
    ///
    /// Destroying `VerifiedCrypto<E>` ensures the verification proof cannot be
    /// reused or transferred to another engine instance.
    #[inline]
    pub fn into_inner(self) -> E {
        self.engine
    }
}

impl<E: EntropySource> EntropySource for VerifiedCrypto<E> {
    type Error = E::Error;

    #[inline]
    fn fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), Self::Error> {
        self.engine.fill_bytes(dest)
    }
}
