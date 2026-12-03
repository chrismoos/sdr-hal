//! The receiver of a split radio, shared with a loop delay measurement on the TX half.

use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use num_complex::Complex32;

use crate::{RadioRx, RxReadResult, error::Error};

const RETUNE_TIMEOUT: Duration = Duration::from_secs(1);

pub(crate) struct SharedRx {
    /// Held for the length of a read.
    radio: Mutex<Box<dyn RadioRx>>,
    control: Mutex<Control>,
    sample_rate_hz: f64,
    tick_rate: u64,
}

#[derive(Default)]
struct Control {
    frequency_hz: Option<f64>,
    active: bool,
    retune: Option<Retune>,
    tap: Option<Sender<TapBlock>>,
}

struct Retune {
    frequency_hz: f64,
    done: Sender<Result<(), Error>>,
}

struct TapBlock {
    samples: Vec<Complex32>,
    time_ticks: u64,
    overflow: bool,
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

impl SharedRx {
    pub(crate) fn new(radio: Box<dyn RadioRx>) -> Self {
        Self {
            sample_rate_hz: radio.rx_sample_rate_hz(),
            tick_rate: radio.tick_rate(),
            radio: Mutex::new(radio),
            control: Mutex::default(),
        }
    }

    pub(crate) fn radio(&self) -> MutexGuard<'_, Box<dyn RadioRx>> {
        lock(&self.radio)
    }

    pub(crate) fn sample_rate_hz(&self) -> f64 {
        self.sample_rate_hz
    }

    pub(crate) fn tick_rate(&self) -> u64 {
        self.tick_rate
    }

    pub(crate) fn is_active(&self) -> bool {
        lock(&self.control).active
    }

    pub(crate) fn frequency_hz(&self) -> Option<f64> {
        lock(&self.control).frequency_hz
    }

    pub(crate) fn read(
        &self,
        buf: &mut [Complex32],
        read: impl FnOnce(&mut dyn RadioRx, &mut [Complex32]) -> Result<RxReadResult, Error>,
    ) -> Result<RxReadResult, Error> {
        let mut radio = lock(&self.radio);
        let (retune, tapped) = {
            let mut control = lock(&self.control);
            (control.retune.take(), control.tap.is_some())
        };
        if let Some(retune) = retune {
            let _ = retune
                .done
                .send(radio.set_rx_frequency(retune.frequency_hz));
        }
        let result = read(radio.as_mut(), buf)?;
        if tapped && let Some(tap) = lock(&self.control).tap.as_ref() {
            let _ = tap.send(TapBlock {
                samples: buf[..result.samples_read.min(buf.len())].to_vec(),
                time_ticks: result.time_ticks,
                overflow: result.overflow,
            });
        }
        Ok(result)
    }

    pub(crate) fn activate(&self, time_ticks: Option<u64>) -> Result<(), Error> {
        lock(&self.radio).rx_activate(time_ticks)?;
        lock(&self.control).active = true;
        Ok(())
    }

    pub(crate) fn stop(&self) -> Result<(), Error> {
        lock(&self.radio).stop()?;
        lock(&self.control).active = false;
        Ok(())
    }

    pub(crate) fn set_frequency(&self, frequency_hz: f64) -> Result<(), Error> {
        lock(&self.radio).set_rx_frequency(frequency_hz)?;
        lock(&self.control).frequency_hz = Some(frequency_hz);
        Ok(())
    }
}

/// Reads copies of the blocks the application reads.
pub(crate) struct TapRx<'a> {
    shared: &'a SharedRx,
    blocks: Option<Receiver<TapBlock>>,
    held: Option<TapBlock>,
    held_offset: usize,
}

impl<'a> TapRx<'a> {
    pub(crate) fn new(shared: &'a SharedRx) -> Self {
        Self {
            shared,
            blocks: None,
            held: None,
            held_offset: 0,
        }
    }

    fn not_read() -> Error {
        Error::from("the application stopped reading RX during the measurement")
    }
}

impl Drop for TapRx<'_> {
    fn drop(&mut self) {
        let mut control = lock(&self.shared.control);
        control.tap = None;
        if let Some(frequency_hz) = control.frequency_hz {
            control.retune = Some(Retune {
                frequency_hz,
                done: channel().0,
            });
        }
    }
}

impl RadioRx for TapRx<'_> {
    fn rx_sample_rate_hz(&self) -> f64 {
        self.shared.sample_rate_hz
    }
    fn tick_rate(&self) -> u64 {
        self.shared.tick_rate
    }
    fn get_hardware_time(&self) -> Result<u64, Error> {
        lock(&self.shared.radio).get_hardware_time()
    }
    fn rx_read(&mut self, buf: &mut [Complex32], timeout_us: i64) -> Result<RxReadResult, Error> {
        if self.held.is_none() {
            let blocks = self.blocks.as_ref().ok_or_else(Self::not_read)?;
            let timeout = Duration::from_micros(timeout_us.max(0) as u64);
            self.held = Some(blocks.recv_timeout(timeout).map_err(|_| Self::not_read())?);
            self.held_offset = 0;
        }
        let Some(block) = self.held.as_ref() else {
            return Err(Self::not_read());
        };
        let offset = self.held_offset;
        let count = buf.len().min(block.samples.len() - offset);
        buf[..count].copy_from_slice(&block.samples[offset..offset + count]);
        let offset_ticks =
            (offset as f64 * self.shared.tick_rate as f64 / self.shared.sample_rate_hz) as u64;
        let result = RxReadResult {
            samples_read: count,
            time_ticks: block.time_ticks + offset_ticks,
            overflow: block.overflow && offset == 0,
        };
        self.held_offset += count;
        if self.held_offset >= block.samples.len() {
            self.held = None;
        }
        Ok(result)
    }
    fn rx_activate(&mut self, _time_ticks: Option<u64>) -> Result<(), Error> {
        let (sender, receiver) = channel();
        lock(&self.shared.control).tap = Some(sender);
        self.blocks = Some(receiver);
        self.held = None;
        Ok(())
    }
    fn stop(&mut self) -> Result<(), Error> {
        lock(&self.shared.control).tap = None;
        self.blocks = None;
        self.held = None;
        Ok(())
    }
    fn set_rx_frequency(&mut self, frequency_hz: f64) -> Result<(), Error> {
        let (done, applied) = channel();
        lock(&self.shared.control).retune = Some(Retune { frequency_hz, done });
        applied
            .recv_timeout(RETUNE_TIMEOUT)
            .map_err(|_| Self::not_read())?
    }
}
