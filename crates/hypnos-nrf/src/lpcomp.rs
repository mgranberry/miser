//! Low-power nRF52840 `LPCOMP` (`~0.5 µA`) wake trigger implementing
//! [`miser::sleep_plan::AnalogWakeTrigger`].

use core::future::poll_fn;
use core::task::Poll;

use embassy_nrf::interrupt::typelevel::{Binding, Handler, Interrupt, COMP_LPCOMP};
use embassy_nrf::pac;
use embassy_nrf::pac::lpcomp::vals::{Anadetect, Enable, PselPsel, Refsel};
use embassy_sync::waitqueue::AtomicWaker;
use miser::sleep_plan::AnalogWakeTrigger;

use crate::adc::pin_to_ain;

static LPCOMP_WAKER: AtomicWaker = AtomicWaker::new();

/// Interrupt handler for nRF52840 `COMP_LPCOMP` downward-crossing wake events.
pub struct InterruptHandler {
    _private: (),
}

impl Handler<COMP_LPCOMP> for InterruptHandler {
    unsafe fn on_interrupt() {
        let lp = pac::LPCOMP;
        if lp.events_down().read() != 0 {
            lp.intenclr().write(|w| w.set_down(true));
            LPCOMP_WAKER.wake();
        }
    }
}

/// Low-power analog comparator (`~0.5 µA`) wake trigger for resistor-ladder
/// button inputs in both System ON and System OFF sleep.
pub struct LpcompWake {
    ain: u8,
    refsel: Refsel,
}

impl LpcompWake {
    /// Create an `LPCOMP` wake trigger on `pin` (`AIN0..=AIN7`) with the given reference threshold.
    pub fn new_for_pin(
        pin: u8,
        refsel: Refsel,
        _irq: impl Binding<COMP_LPCOMP, InterruptHandler>,
    ) -> Option<Self> {
        let ain = pin_to_ain(pin)?;
        COMP_LPCOMP::unpend();
        // SAFETY: `Binding` proves `InterruptHandler` is bound to `COMP_LPCOMP`, and
        // `on_interrupt` only touches `LPCOMP.EVENTS_DOWN`/`INTENCLR` and `AtomicWaker`.
        unsafe { COMP_LPCOMP::enable() };
        Some(Self { ain, refsel })
    }

    /// Create an `LPCOMP` wake trigger configured for resistor-ladder button wake
    /// (`REFSEL = 7/8 VDD`, `ANADETECT = Down`, 50 mV hysteresis).
    pub fn new_ladder_default(
        pin: u8,
        irq: impl Binding<COMP_LPCOMP, InterruptHandler>,
    ) -> Option<Self> {
        Self::new_for_pin(pin, Refsel::Ref78vdd, irq)
    }

    fn start_configured(&self) {
        let lp = pac::LPCOMP;
        lp.enable().write(|w| w.set_enable(Enable::Disabled));
        lp.psel()
            .write(|w| w.set_psel(PselPsel::from_bits(self.ain)));
        lp.refsel().write(|w| w.set_refsel(self.refsel));
        lp.anadetect().write(|w| w.set_anadetect(Anadetect::Down));
        lp.hyst().write(|w| w.set_hyst(true));
        lp.events_ready().write_value(0);
        lp.events_down().write_value(0);
        lp.enable().write(|w| w.set_enable(Enable::Enabled));
        lp.tasks_start().write_value(1);
        let mut spins = 0u32;
        while lp.events_ready().read() == 0 && spins < 100_000 {
            spins += 1;
            core::hint::spin_loop();
        }
        lp.events_down().write_value(0);
    }

    /// Stop and disable `LPCOMP` (e.g. before sampling the same pin with `SAADC`).
    pub fn stop(&mut self) {
        let lp = pac::LPCOMP;
        lp.intenclr().write(|w| w.set_down(true));
        lp.tasks_stop().write_value(1);
        lp.enable().write(|w| w.set_enable(Enable::Disabled));
    }
}

impl AnalogWakeTrigger for LpcompWake {
    async fn wait_for_trigger(&mut self) {
        self.start_configured();
        let lp = pac::LPCOMP;
        poll_fn(|cx| {
            LPCOMP_WAKER.register(cx.waker());
            if lp.events_down().read() != 0 {
                lp.events_down().write_value(0);
                lp.intenclr().write(|w| w.set_down(true));
                return Poll::Ready(());
            }
            lp.intenset().write(|w| w.set_down(true));
            if lp.events_down().read() != 0 {
                lp.events_down().write_value(0);
                lp.intenclr().write(|w| w.set_down(true));
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
    }

    fn arm_deep_sleep_wake(&mut self) {
        self.start_configured();
        pac::LPCOMP.intenclr().write(|w| w.set_down(true));
    }
}
