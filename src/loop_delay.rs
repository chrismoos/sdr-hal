//! Measures the TX-to-RX loop delay of a radio by scheduling a chirp on TX and
//! finding it in the RX stream. The radio needs a path from TX to RX.

use std::time::Duration;

use num_complex::Complex32;

use crate::error::Error;
use crate::{DeviceTime, RadioRx, RadioTx, Schedule, TxCapability, TxMetadata};

const NANOS_PER_SECOND: f64 = 1e9;
const CHIRP_BANDWIDTH_FRACTION: f64 = 0.45;
const RX_BLOCK_SAMPLES: usize = 8192;
const RX_READ_TIMEOUT_US: i64 = 500_000;
const PRIMING_READS: usize = 4;
const MAX_ROUND_BLOCKS: usize = 4096;
const TRIM_MIN_ROUNDS: usize = 4;
/// Rounds further than this from the median are dropped.
const OUTLIER_SAMPLES: f64 = 2.0;
/// Floor on the outlier distance at high sample rates.
const OUTLIER_MIN_NS: f64 = 200.0;
const CALIBRATION_MIN_ROUNDS: usize = 3;
const CALIBRATION_MAX_STDDEV_NS: f64 = 100.0;
/// Spread limit at low sample rates.
const CALIBRATION_MAX_STDDEV_SAMPLES: f64 = 1.0;
/// Low so the radio transmits no more power than the measurement needs.
const CALIBRATION_START_GAIN_DB: f64 = 10.0;
const CALIBRATION_GAIN_STEP_DB: f64 = 20.0;
const GAIN_PROBE_ROUNDS: usize = 2;
const GAIN_PROBE_MIN_SNR_DB: f64 = 20.0;
/// Narrow enough to pass any configured analog bandwidth.
const CALIBRATION_CHIRP_BANDWIDTH_HZ: f64 = 1_000_000.0;
const CALIBRATION_SEARCH: Duration = Duration::from_micros(250);

fn calibration_settings() -> MeasureSettings {
    MeasureSettings {
        chirp_bandwidth_hz: Some(CALIBRATION_CHIRP_BANDWIDTH_HZ),
        search: CALIBRATION_SEARCH,
        ..MeasureSettings::default()
    }
}

/// Settings of a loop delay measurement.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct MeasureSettings {
    /// The lowest and highest rounds are dropped when four or more succeed.
    pub rounds: usize,
    /// Chirp length in samples.
    pub chirp_samples: usize,
    /// Must fit inside the analog bandwidth of TX and RX. `None` sweeps 45% of the
    /// sample rate.
    pub chirp_bandwidth_hz: Option<f64>,
    /// Silence after the chirp, so a USB device flushes the burst.
    pub pad_samples: usize,
    /// How far ahead of device time each chirp is scheduled.
    pub lead: Duration,
    /// How long RX is read after the scheduled time.
    pub listen: Duration,
    /// Searched on each side of the scheduled time.
    pub search: Duration,
    /// A round with a weaker correlation peak is dropped.
    pub min_snr_db: f64,
}

impl Default for MeasureSettings {
    fn default() -> Self {
        Self {
            rounds: 8,
            chirp_samples: 8192,
            chirp_bandwidth_hz: None,
            pad_samples: 8192,
            lead: Duration::from_millis(50),
            listen: Duration::from_millis(50),
            search: Duration::from_millis(1),
            min_snr_db: 6.0,
        }
    }
}

/// A measured loop delay.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct LoopDelay {
    /// Mean of the kept rounds.
    pub delay_ns: f64,
    /// Median of the kept rounds.
    pub median_ns: f64,
    /// Standard deviation of the kept rounds.
    pub stddev_ns: f64,
    /// Delay in nanoseconds and peak strength in dB of each round that found the chirp.
    pub rounds: Vec<(f64, f64)>,
    /// Rounds the statistics are taken over.
    pub kept_rounds: usize,
}

impl LoopDelay {
    /// Negative, as [`crate::RadioCalibration::rx_to_tx_delay_ns`] expects.
    pub fn rx_to_tx_delay_ns(&self) -> i64 {
        -self.delay_ns.round() as i64
    }
}

/// A windowed chirp with no DC part that sweeps 45% of the sample rate.
pub fn chirp(samples: usize, sample_rate_hz: f64) -> Vec<Complex32> {
    chirp_with_bandwidth(samples, sample_rate_hz, None)
}

fn chirp_with_bandwidth(
    samples: usize,
    sample_rate_hz: f64,
    bandwidth_hz: Option<f64>,
) -> Vec<Complex32> {
    let widest_hz = sample_rate_hz * CHIRP_BANDWIDTH_FRACTION;
    let bandwidth_hz = bandwidth_hz.map_or(widest_hz, |hz| hz.min(widest_hz));
    let sweep_hz_per_second = bandwidth_hz * sample_rate_hz / samples as f64;
    let start_hz = -bandwidth_hz / 2.0;
    let mut out: Vec<Complex32> = (0..samples)
        .map(|n| {
            let t = n as f64 / sample_rate_hz;
            let phase = std::f64::consts::TAU * (start_hz * t + 0.5 * sweep_hz_per_second * t * t);
            let window = if samples > 1 {
                0.5 - 0.5 * (std::f64::consts::TAU * n as f64 / (samples as f64 - 1.0)).cos()
            } else {
                1.0
            };
            Complex32::new((window * phase.cos()) as f32, (window * phase.sin()) as f32)
        })
        .collect();
    remove_dc(&mut out);
    out
}

fn remove_dc(samples: &mut [Complex32]) {
    if samples.is_empty() {
        return;
    }
    let (re, im) = samples.iter().fold((0.0f64, 0.0f64), |(re, im), sample| {
        (re + f64::from(sample.re), im + f64::from(sample.im))
    });
    let mean = Complex32::new(
        (re / samples.len() as f64) as f32,
        (im / samples.len() as f64) as f32,
    );
    for sample in samples {
        *sample -= mean;
    }
}

fn correlation(rx: &[Complex32], chirp: &[Complex32], offset: usize) -> f32 {
    rx[offset..offset + chirp.len()]
        .iter()
        .zip(chirp)
        .fold(Complex32::default(), |sum, (rx, chirp)| {
            sum + rx * chirp.conj()
        })
        .norm()
}

/// Where a chirp was found in a window of received samples.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChirpPeak {
    /// Position of the first chirp sample in the window.
    pub offset_samples: f64,
    /// Peak above the mean of the rest of the window, in dB of its standard deviation.
    pub snr_db: f64,
}

/// Removes the mean of `window` in place. Returns `None` when the window is shorter
/// than the chirp.
pub fn locate_chirp(window: &mut [Complex32], chirp: &[Complex32]) -> Option<ChirpPeak> {
    if chirp.is_empty() || window.len() < chirp.len() {
        return None;
    }
    remove_dc(window);
    let magnitudes: Vec<f32> = (0..=window.len() - chirp.len())
        .map(|offset| correlation(window, chirp, offset))
        .collect();
    let (peak, peak_magnitude) = magnitudes
        .iter()
        .copied()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(&b.1))?;

    // The chirp response is about one chirp wide, so it is left out of the noise.
    let low = peak.saturating_sub(chirp.len());
    let high = (peak + chirp.len()).min(magnitudes.len());
    let noise: Vec<f64> = magnitudes[..low]
        .iter()
        .chain(&magnitudes[high..])
        .map(|magnitude| f64::from(*magnitude))
        .collect();
    let (noise_mean, noise_std) = if noise.is_empty() {
        (0.0, 1.0)
    } else {
        let mean = noise.iter().sum::<f64>() / noise.len() as f64;
        let variance = noise.iter().map(|n| (n - mean).powi(2)).sum::<f64>() / noise.len() as f64;
        (mean, variance.sqrt().max(1e-9))
    };
    let z = (f64::from(peak_magnitude) - noise_mean) / noise_std;

    let mut offset_samples = peak as f64;
    if peak > 0 && peak + 1 < magnitudes.len() {
        let before = f64::from(magnitudes[peak - 1]);
        let at = f64::from(magnitudes[peak]);
        let after = f64::from(magnitudes[peak + 1]);
        let curvature = before - 2.0 * at + after;
        if curvature.abs() > 1e-9 {
            offset_samples += 0.5 * (before - after) / curvature;
        }
    }
    Some(ChirpPeak {
        offset_samples,
        snr_db: 20.0 * z.max(1e-9).log10(),
    })
}

fn duration_ticks(duration: Duration, tick_rate: u64) -> u64 {
    (duration.as_nanos() * u128::from(tick_rate) / 1_000_000_000) as u64
}

struct RoundCapture {
    window: Vec<Complex32>,
    /// Relative to the scheduled TX time.
    window_start_samples: f64,
}

fn capture_round(
    tx: &mut dyn RadioTx,
    rx: &mut dyn RadioRx,
    settings: &MeasureSettings,
    burst: &[Complex32],
    chirp_samples: usize,
    ends_bursts: bool,
) -> Result<Option<RoundCapture>, Error> {
    let tick_rate = tx.tick_rate();
    let sample_rate_hz = rx.rx_sample_rate_hz();
    let tx_tick = tx.get_hardware_time()? + duration_ticks(settings.lead, tick_rate);
    tx.write_all(
        burst,
        TxMetadata {
            schedule: Schedule::At(DeviceTime::from_ticks(tx_tick)),
            end_of_burst: ends_bursts,
        },
    )?;

    let search_samples = (settings.search.as_secs_f64() * sample_rate_hz).ceil() as usize;
    let search_ticks = duration_ticks(settings.search, tick_rate);
    let window_start_tick = tx_tick.saturating_sub(search_ticks);
    let window_samples = chirp_samples + 2 * search_samples;
    let end_tick = tx_tick + duration_ticks(settings.listen, tick_rate);

    let mut capture: Vec<Complex32> = Vec::new();
    let mut capture_tick = 0u64;
    let mut block = vec![Complex32::default(); RX_BLOCK_SAMPLES];
    for _ in 0..MAX_ROUND_BLOCKS {
        let read = rx.rx_read(&mut block, RX_READ_TIMEOUT_US)?;
        if read.overflow {
            // Samples were lost before this block.
            capture.clear();
        }
        if read.samples_read == 0 {
            continue;
        }
        let block_ticks = (read.samples_read as f64 * tick_rate as f64 / sample_rate_hz) as u64;
        if capture.is_empty() {
            if read.time_ticks + block_ticks < window_start_tick {
                continue;
            }
            capture_tick = read.time_ticks;
        }
        capture.extend_from_slice(&block[..read.samples_read]);
        let covered_ticks = (capture.len() as f64 * tick_rate as f64 / sample_rate_hz) as u64;
        if read.time_ticks >= end_tick
            || capture_tick + covered_ticks
                > window_start_tick
                    + (window_samples as f64 * tick_rate as f64 / sample_rate_hz) as u64
                    + block_ticks
        {
            break;
        }
    }
    if capture.is_empty() || capture_tick > window_start_tick {
        return Ok(None);
    }
    let ticks_to_samples = sample_rate_hz / tick_rate as f64;
    let window_offset = ((window_start_tick - capture_tick) as f64 * ticks_to_samples) as usize;
    if capture.len() < window_offset + window_samples {
        return Ok(None);
    }
    Ok(Some(RoundCapture {
        window: capture[window_offset..window_offset + window_samples].to_vec(),
        window_start_samples: window_offset as f64
            - (tx_tick - capture_tick) as f64 * ticks_to_samples,
    }))
}

/// TX and RX must be tuned to one frequency and count the same clock. RX is left
/// stopped and TX disabled.
pub fn measure(
    tx: &mut dyn RadioTx,
    rx: &mut dyn RadioRx,
    settings: &MeasureSettings,
) -> Result<LoopDelay, Error> {
    let capabilities = tx.capabilities();
    if !capabilities.supports(TxCapability::TimedSamples) {
        return Err(Error::unsupported("scheduling TX samples by timestamp"));
    }
    if tx.tick_rate() != rx.tick_rate() {
        return Err(Error::invalid_setting(format!(
            "TX counts {} ticks/s and RX {} ticks/s, and a loop delay needs one clock",
            tx.tick_rate(),
            rx.tick_rate()
        )));
    }
    let sample_rate_hz = rx.rx_sample_rate_hz();
    if (tx.tx_sample_rate_hz() - sample_rate_hz).abs() > f64::EPSILON * sample_rate_hz {
        return Err(Error::invalid_setting(format!(
            "TX runs at {} Hz and RX at {sample_rate_hz} Hz, and a loop delay needs one rate",
            tx.tx_sample_rate_hz()
        )));
    }
    let chirp = chirp_with_bandwidth(
        settings.chirp_samples,
        sample_rate_hz,
        settings.chirp_bandwidth_hz,
    );
    let mut burst = chirp.clone();
    burst.resize(chirp.len() + settings.pad_samples, Complex32::default());

    rx.rx_activate(None)?;
    let mut drain = vec![Complex32::default(); RX_BLOCK_SAMPLES];
    for _ in 0..PRIMING_READS {
        let _ = rx.rx_read(&mut drain, RX_READ_TIMEOUT_US);
    }
    tx.enable_transmit(true)?;

    let ends_bursts = capabilities.supports(TxCapability::BurstEnd);
    let mut captures: Vec<RoundCapture> = Vec::new();
    let mut failure = None;
    for _ in 0..settings.rounds {
        match capture_round(tx, rx, settings, &burst, chirp.len(), ends_bursts) {
            Ok(Some(capture)) => captures.push(capture),
            Ok(None) => {}
            Err(error) => {
                failure = Some(error);
                break;
            }
        }
    }
    // An enabled TX with nothing to send underflows on some devices.
    let disabled = tx.enable_transmit(false);
    rx.stop()?;
    if let Some(error) = failure {
        return Err(error);
    }
    disabled?;
    let rounds: Vec<(f64, f64)> = captures
        .into_iter()
        .filter_map(|mut capture| {
            let peak = locate_chirp(&mut capture.window, &chirp)?;
            (peak.snr_db >= settings.min_snr_db).then(|| {
                let delay_samples = capture.window_start_samples + peak.offset_samples;
                (
                    delay_samples * NANOS_PER_SECOND / sample_rate_hz,
                    peak.snr_db,
                )
            })
        })
        .collect();
    if rounds.is_empty() {
        return Err(Error::from(
            "no chirp was found in the received samples. The radio needs a path from TX to RX at the measurement frequency",
        ));
    }

    summarize(rounds, sample_rate_hz)
}

fn summarize(rounds: Vec<(f64, f64)>, sample_rate_hz: f64) -> Result<LoopDelay, Error> {
    let mut sorted: Vec<f64> = rounds.iter().map(|(delay_ns, _)| *delay_ns).collect();
    sorted.sort_by(f64::total_cmp);
    let middle = sorted.len() / 2;
    let median_all = if sorted.len().is_multiple_of(2) {
        (sorted[middle - 1] + sorted[middle]) / 2.0
    } else {
        sorted[middle]
    };
    let tolerance_ns = (OUTLIER_SAMPLES * NANOS_PER_SECOND / sample_rate_hz).max(OUTLIER_MIN_NS);
    let inliers: Vec<f64> = sorted
        .iter()
        .copied()
        .filter(|delay_ns| (delay_ns - median_all).abs() <= tolerance_ns)
        .collect();
    if inliers.len() * 2 <= sorted.len() {
        return Err(Error::from(format!(
            "only {} of {} rounds agree within {tolerance_ns:.0} ns of the median {median_all:.0} ns",
            inliers.len(),
            sorted.len()
        )));
    }
    let trim = usize::from(inliers.len() >= TRIM_MIN_ROUNDS);
    let kept = &inliers[trim..inliers.len() - trim];
    let delay_ns = kept.iter().sum::<f64>() / kept.len() as f64;
    let variance = kept.iter().map(|d| (d - delay_ns).powi(2)).sum::<f64>() / kept.len() as f64;
    Ok(LoopDelay {
        delay_ns,
        median_ns: kept[kept.len() / 2],
        stddev_ns: variance.sqrt(),
        kept_rounds: kept.len(),
        rounds,
    })
}

fn chirp_is_received(tx: &mut dyn RadioTx, rx: &mut dyn RadioRx) -> bool {
    let probe = MeasureSettings {
        rounds: GAIN_PROBE_ROUNDS,
        min_snr_db: GAIN_PROBE_MIN_SNR_DB,
        ..calibration_settings()
    };
    measure(tx, rx, &probe).is_ok_and(|delay| delay.rounds.len() == GAIN_PROBE_ROUNDS)
}

/// `tx_gain_db` is the configured TX gain, which is set again afterwards.
pub(crate) fn calibrate(
    tx: &mut dyn RadioTx,
    rx: &mut dyn RadioRx,
    tx_frequency_hz: f64,
    tx_gain_db: Option<f64>,
) -> Result<LoopDelay, Error> {
    rx.set_rx_frequency(tx_frequency_hz)
        .map_err(|error| Error::unsupported(&format!("tuning RX to the TX frequency ({error})")))?;
    let mut lowered = false;
    if let Some(configured_db) = tx_gain_db {
        let mut request_db = CALIBRATION_START_GAIN_DB.min(configured_db);
        while let Ok(gain_db) = tx.set_tx_gain(request_db) {
            lowered = true;
            if chirp_is_received(tx, rx) {
                log::info!("loop delay: measuring at TX gain {gain_db} dB");
                break;
            }
            if request_db >= configured_db {
                break;
            }
            request_db = (request_db + CALIBRATION_GAIN_STEP_DB).min(configured_db);
        }
    }
    let measured = measure(tx, rx, &calibration_settings());
    if let (true, Some(configured_db)) = (lowered, tx_gain_db) {
        tx.set_tx_gain(configured_db)?;
    }
    let delay = measured?;
    log::info!(
        "loop delay: rounds (ns, dB) {:?}",
        delay
            .rounds
            .iter()
            .map(|(delay_ns, snr_db)| (delay_ns.round() as i64, snr_db.round() as i64))
            .collect::<Vec<_>>()
    );
    if delay.kept_rounds < CALIBRATION_MIN_ROUNDS {
        return Err(Error::from(format!(
            "only {} of the {} rounds that found the chirp were kept",
            delay.kept_rounds,
            delay.rounds.len()
        )));
    }
    let max_stddev_ns = CALIBRATION_MAX_STDDEV_NS
        .max(CALIBRATION_MAX_STDDEV_SAMPLES * NANOS_PER_SECOND / tx.tx_sample_rate_hz());
    if delay.stddev_ns > max_stddev_ns {
        return Err(Error::from(format!(
            "the rounds spread {:.0} ns around {:.0} ns",
            delay.stddev_ns, delay.delay_ns
        )));
    }
    Ok(delay)
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};

    use super::*;
    use crate::{RxReadResult, TxCapabilities};

    const TICK_RATE: u64 = 39_321_600;
    const SAMPLE_RATE_HZ: f64 = 4_915_200.0;
    const TICKS_PER_SAMPLE: u64 = 8;
    const TX_FREQUENCY_HZ: f64 = 870_000_000.0;

    #[derive(Default)]
    struct Air {
        rx_sample: u64,
        sent: VecDeque<(u64, Complex32)>,
        gains_db: Vec<f64>,
        min_gain_db: f64,
        tx_enabled: bool,
        rx_frequencies_hz: Vec<f64>,
    }

    struct LoopTx {
        air: Arc<Mutex<Air>>,
        delay_samples: u64,
        timed: bool,
    }

    impl RadioTx for LoopTx {
        fn capabilities(&self) -> TxCapabilities {
            if self.timed {
                TxCapabilities::from([TxCapability::TimedSamples, TxCapability::BurstEnd])
            } else {
                TxCapabilities::default()
            }
        }
        fn write(&mut self, samples: &[Complex32], metadata: TxMetadata) -> Result<usize, Error> {
            let Schedule::At(time) = metadata.schedule else {
                return Err(Error::unsupported("untimed TX"));
            };
            let first = time.ticks() / TICKS_PER_SAMPLE + self.delay_samples;
            let mut air = self.air.lock().unwrap();
            if air
                .gains_db
                .last()
                .is_some_and(|gain| *gain < air.min_gain_db)
            {
                return Ok(samples.len());
            }
            air.sent.extend(
                samples
                    .iter()
                    .enumerate()
                    .map(|(index, sample)| (first + index as u64, *sample)),
            );
            Ok(samples.len())
        }
        fn end_burst(&mut self) -> Result<(), Error> {
            Ok(())
        }
        fn tx_sample_rate_hz(&self) -> f64 {
            SAMPLE_RATE_HZ
        }
        fn supports_timed_tx(&self) -> bool {
            self.timed
        }
        fn tick_rate(&self) -> u64 {
            TICK_RATE
        }
        fn get_hardware_time(&self) -> Result<u64, Error> {
            Ok(self.air.lock().unwrap().rx_sample * TICKS_PER_SAMPLE)
        }
        fn transmit(&mut self, _samples: &[Complex32]) -> Result<(), Error> {
            Err(Error::unsupported("untimed TX"))
        }
        fn enable_transmit(&mut self, enable: bool) -> Result<(), Error> {
            self.air.lock().unwrap().tx_enabled = enable;
            Ok(())
        }
        fn set_tx_frequency_hz(&mut self, _frequency_hz: f64) -> Result<(), Error> {
            Ok(())
        }
        fn set_tx_gain(&mut self, gain_db: f64) -> Result<f64, Error> {
            self.air.lock().unwrap().gains_db.push(gain_db);
            Ok(gain_db)
        }
    }

    struct LoopRx {
        air: Arc<Mutex<Air>>,
        connected: bool,
    }

    impl RadioRx for LoopRx {
        fn rx_sample_rate_hz(&self) -> f64 {
            SAMPLE_RATE_HZ
        }
        fn tick_rate(&self) -> u64 {
            TICK_RATE
        }
        fn get_hardware_time(&self) -> Result<u64, Error> {
            Ok(self.air.lock().unwrap().rx_sample * TICKS_PER_SAMPLE)
        }
        fn rx_read(
            &mut self,
            buf: &mut [Complex32],
            _timeout_us: i64,
        ) -> Result<RxReadResult, Error> {
            let mut air = self.air.lock().unwrap();
            let first = air.rx_sample;
            // A small ramp keeps the noise estimate away from zero.
            for (index, sample) in buf.iter_mut().enumerate() {
                let at = first + index as u64;
                *sample = Complex32::new(((at % 7) as f32 - 3.0) * 1e-4, 0.0);
            }
            while air.sent.front().is_some_and(|(at, _)| *at < first) {
                air.sent.pop_front();
            }
            if self.connected {
                for (at, sample) in &air.sent {
                    if let Some(slot) = buf.get_mut((at - first) as usize) {
                        *slot += sample;
                    }
                }
            }
            air.rx_sample += buf.len() as u64;
            Ok(RxReadResult {
                samples_read: buf.len(),
                time_ticks: first * TICKS_PER_SAMPLE,
                overflow: false,
            })
        }
        fn rx_activate(&mut self, _time_ticks: Option<u64>) -> Result<(), Error> {
            Ok(())
        }
        fn stop(&mut self) -> Result<(), Error> {
            Ok(())
        }
        fn set_rx_frequency(&mut self, frequency_hz: f64) -> Result<(), Error> {
            self.air
                .lock()
                .unwrap()
                .rx_frequencies_hz
                .push(frequency_hz);
            Ok(())
        }
    }

    fn loop_radio(delay_samples: u64, connected: bool, timed: bool) -> (LoopTx, LoopRx) {
        let air = Arc::new(Mutex::new(Air::default()));
        (
            LoopTx {
                air: Arc::clone(&air),
                delay_samples,
                timed,
            },
            LoopRx { air, connected },
        )
    }

    struct LoopRadio {
        air: Arc<Mutex<Air>>,
    }

    impl crate::Radio for LoopRadio {
        fn tx_sample_rate_hz(&self) -> f64 {
            SAMPLE_RATE_HZ
        }
        fn rx_sample_rate_hz(&self) -> Option<f64> {
            Some(SAMPLE_RATE_HZ)
        }
        fn tick_rate(&self) -> u64 {
            TICK_RATE
        }
        fn set_tx_frequency(&mut self, _center_frequency: usize) -> Result<(), Error> {
            Ok(())
        }
        fn set_tx_sample_rate(&mut self, sample_rate_hz: f64) -> Result<f64, Error> {
            Ok(sample_rate_hz)
        }
        fn set_tx_bandwidth(&mut self, _bandwidth: usize) -> Result<(), Error> {
            Ok(())
        }
        fn split(self: Box<Self>) -> Result<(Box<dyn RadioTx>, Option<Box<dyn RadioRx>>), Error> {
            let (mut tx, mut rx) = loop_radio(40, true, true);
            tx.air = Arc::clone(&self.air);
            rx.air = self.air;
            Ok((Box::new(tx), Some(Box::new(rx))))
        }
    }

    fn split(enabled: bool) -> (Box<dyn RadioTx>, Box<dyn RadioRx>, Arc<Mutex<Air>>) {
        let air = Arc::new(Mutex::new(Air::default()));
        let radio = LoopRadio {
            air: Arc::clone(&air),
        };
        let radio = crate::CalibratedRadio::new(Box::new(radio), Default::default())
            .unwrap()
            .with_loop_delay_calibration(enabled);
        let (tx, rx) = crate::Radio::split(Box::new(radio)).unwrap();
        (tx, rx.unwrap(), air)
    }

    const RX_FREQUENCY_HZ: f64 = 825_000_000.0;

    fn assert_split_delay(measured_ns: Option<i64>) {
        let expected_ns = -(40.0 * NANOS_PER_SECOND / SAMPLE_RATE_HZ).round() as i64;
        let measured_ns = measured_ns.expect("the loop delay was measured");
        assert!((measured_ns - expected_ns).abs() <= 2, "{measured_ns}");
    }

    #[test]
    fn the_first_tx_tune_after_a_split_measures_the_loop_delay() {
        let (mut tx, mut rx, air) = split(true);
        rx.set_rx_frequency(RX_FREQUENCY_HZ).unwrap();
        assert_eq!(tx.rx_to_tx_delay_ns(), None);
        tx.set_tx_frequency_hz(TX_FREQUENCY_HZ).unwrap();
        assert_split_delay(tx.rx_to_tx_delay_ns());
        assert_eq!(
            air.lock().unwrap().rx_frequencies_hz,
            [RX_FREQUENCY_HZ, TX_FREQUENCY_HZ, RX_FREQUENCY_HZ]
        );

        let (mut tx, _rx, _air) = split(false);
        tx.set_tx_frequency_hz(TX_FREQUENCY_HZ).unwrap();
        assert_eq!(tx.rx_to_tx_delay_ns(), None);
    }

    #[test]
    fn a_streaming_rx_keeps_streaming_while_the_first_tx_tune_measures() {
        use std::sync::atomic::{AtomicBool, Ordering};

        let (mut tx, mut rx, air) = split(true);
        rx.set_rx_frequency(RX_FREQUENCY_HZ).unwrap();
        rx.rx_activate(None).unwrap();
        let reading = Arc::new(AtomicBool::new(true));
        let reader = std::thread::spawn({
            let reading = Arc::clone(&reading);
            move || {
                let mut block = vec![Complex32::default(); 4096];
                let mut next_tick = None;
                while reading.load(Ordering::Relaxed) {
                    let read = rx.rx_read(&mut block, 0).unwrap();
                    assert!(next_tick.is_none_or(|tick| tick == read.time_ticks));
                    next_tick = Some(read.time_ticks + 4096 * TICKS_PER_SAMPLE);
                    std::thread::sleep(Duration::from_micros(200));
                }
                rx.rx_read(&mut block, 0).unwrap();
            }
        });
        tx.set_tx_frequency_hz(TX_FREQUENCY_HZ).unwrap();
        reading.store(false, Ordering::Relaxed);
        reader.join().unwrap();
        assert_split_delay(tx.rx_to_tx_delay_ns());
        assert_eq!(
            air.lock().unwrap().rx_frequencies_hz,
            [RX_FREQUENCY_HZ, TX_FREQUENCY_HZ, RX_FREQUENCY_HZ]
        );
    }

    fn quick() -> MeasureSettings {
        MeasureSettings {
            rounds: 5,
            chirp_samples: 1024,
            chirp_bandwidth_hz: None,
            pad_samples: 0,
            lead: Duration::from_millis(5),
            listen: Duration::from_millis(5),
            search: Duration::from_micros(200),
            min_snr_db: 6.0,
        }
    }

    #[test]
    fn a_chirp_is_located_to_a_fraction_of_a_sample() {
        const START: usize = 300;
        let chirp = chirp(1024, SAMPLE_RATE_HZ);
        let mut window = vec![Complex32::default(); 2048];
        // Half of each of two adjacent positions puts the chirp midway.
        for (index, sample) in chirp.iter().enumerate() {
            window[START + index] += sample * 0.5;
            window[START + 1 + index] += sample * 0.5;
        }
        let peak = locate_chirp(&mut window, &chirp).unwrap();
        assert!(
            (peak.offset_samples - (START as f64 + 0.5)).abs() < 0.05,
            "{peak:?}"
        );
        assert!(peak.snr_db > 20.0, "{peak:?}");
        assert!(locate_chirp(&mut [Complex32::default(); 8], &chirp).is_none());
    }

    #[test]
    fn the_loop_delay_of_a_radio_is_measured_in_nanoseconds() {
        const DELAY_SAMPLES: u64 = 69;
        let (mut tx, mut rx) = loop_radio(DELAY_SAMPLES, true, true);
        let delay = measure(&mut tx, &mut rx, &quick()).unwrap();
        let expected_ns = DELAY_SAMPLES as f64 * NANOS_PER_SECOND / SAMPLE_RATE_HZ;
        assert!((delay.delay_ns - expected_ns).abs() < 2.0, "{delay:?}");
        assert!(delay.stddev_ns < 1.0, "{delay:?}");
        assert_eq!(delay.rounds.len(), 5);
        assert_eq!(delay.kept_rounds, 3);
        assert_eq!(delay.rx_to_tx_delay_ns(), -expected_ns.round() as i64);
        assert!(!tx.air.lock().unwrap().tx_enabled);
    }

    #[test]
    fn rounds_far_from_the_median_are_dropped() {
        // 777.6 kS/s: one sample is 1286 ns, so rounds beyond 2572 ns of the median are outliers.
        let rate = 777_600.0;
        let rounds: Vec<(f64, f64)> = [
            78_900.0, 79_100.0, 78_700.0, 79_300.0, 79_000.0, 66_000.0, 91_000.0, 79_050.0,
        ]
        .iter()
        .map(|delay_ns| (*delay_ns, 30.0))
        .collect();
        let delay = summarize(rounds, rate).unwrap();
        assert_eq!(delay.rounds.len(), 8);
        // Six agree, and the lowest and highest of those are trimmed.
        assert_eq!(delay.kept_rounds, 4);
        assert!((delay.delay_ns - 79_012.5).abs() < 1.0, "{delay:?}");
        assert!(delay.stddev_ns < 200.0, "{delay:?}");
    }

    #[test]
    fn rounds_that_mostly_disagree_are_an_error() {
        let rounds: Vec<(f64, f64)> = [79_000.0, 79_100.0, 60_000.0, 95_000.0]
            .iter()
            .map(|delay_ns| (*delay_ns, 30.0))
            .collect();
        let error = summarize(rounds, 777_600.0).unwrap_err().to_string();
        assert!(error.contains("2 of 4 rounds agree"), "{error}");
    }

    #[test]
    fn a_radio_with_no_loop_or_no_timed_tx_is_an_error() {
        let (mut tx, mut rx) = loop_radio(69, false, true);
        let error = measure(&mut tx, &mut rx, &quick()).unwrap_err().to_string();
        assert!(error.contains("no chirp was found"), "{error}");

        let (mut tx, mut rx) = loop_radio(69, true, false);
        assert!(measure(&mut tx, &mut rx, &quick()).is_err());
    }

    #[test]
    fn calibration_at_open_accepts_a_steady_loop() {
        let (mut tx, mut rx) = loop_radio(40, true, true);
        let delay = calibrate(&mut tx, &mut rx, TX_FREQUENCY_HZ, None).unwrap();
        let expected_ns = 40.0 * NANOS_PER_SECOND / SAMPLE_RATE_HZ;
        assert!((delay.delay_ns - expected_ns).abs() < 2.0, "{delay:?}");
        assert!(tx.air.lock().unwrap().gains_db.is_empty());
    }

    #[test]
    fn calibration_starts_at_a_low_gain_and_raises_it_only_until_the_chirp_is_received() {
        const CONFIGURED_DB: f64 = 75.0;
        for (min_gain_db, measured_at_db) in [(0.0, 10.0), (50.0, 50.0), (72.0, 75.0)] {
            let (mut tx, mut rx) = loop_radio(40, true, true);
            tx.air.lock().unwrap().min_gain_db = min_gain_db;
            calibrate(&mut tx, &mut rx, TX_FREQUENCY_HZ, Some(CONFIGURED_DB)).unwrap();
            let gains = tx.air.lock().unwrap().gains_db.clone();
            assert_eq!(gains.last(), Some(&CONFIGURED_DB), "{gains:?}");
            assert_eq!(gains[gains.len() - 2], measured_at_db, "{gains:?}");
        }
    }
}
