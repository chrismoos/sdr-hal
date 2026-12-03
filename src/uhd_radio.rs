use std::sync::Arc;

use parking_lot::Mutex;

use crate::error::Error;
use log::{debug, info};
use num_complex::Complex32;
use uhd::{
    ReceiveStreamer, StreamArgs, StreamCommand, StreamCommandType, StreamTime, TimeSpec,
    TransmitMetadata, TransmitStreamer, TuneRequest, Usrp,
};

use super::{Radio, RadioRx, RadioTx, RxReadResult, TxRadioHealth};

const BANDWIDTH_READBACK_TOLERANCE_HZ: f64 = 1.0;
const GPS_TIME_SOURCE: &str = "gpsdo";
const GPS_TIME_SENSOR: &str = "gps_time";
/// The raw sentence is cached by UHD, so reading it does not wait for the receiver.
const GPS_RMC_SENSOR: &str = "gps_gprmc";
const GPS_GGA_SENSOR: &str = "gps_gpgga";
/// Reports between reads of the fix data once the receiver has a fix. Each
/// read uses the control channel the streams share.
const SATELLITE_READ_EVERY: u32 = 10;

/// The GPS receiver of a USRP and the pulse it latches device time on.
struct UhdGpsPulse {
    usrp: Arc<SharedUsrp>,
    clock_hz: f64,
    reports: u32,
    fix_data: nmea::FixData,
}

impl UhdGpsPulse {
    fn sensor(&self, name: &str) -> Result<String, Error> {
        // A GPS sensor read uses the control channel for up to a second.
        self.usrp
            .configure(|usrp| usrp.get_mboard_sensor(name, 0))
            .map_err(|e| {
                let context = format!("UHD: read sensor {name}: {e}");
                Error::from(e).context(context)
            })
    }
}

impl crate::discipline::PulseSource for UhdGpsPulse {
    fn device_ticks(&mut self) -> Result<u64, Error> {
        self.usrp.current_ticks(self.clock_hz)
    }

    fn last_pulse_ticks(&mut self) -> Result<u64, Error> {
        let time = self.usrp.usrp.get_time_last_pps(0).map_err(|e| {
            let context = format!("UHD: get_time_last_pps: {e}");
            Error::from(e).context(context)
        })?;
        Ok(timespec_to_ticks(&time, self.clock_hz))
    }

    fn receiver_report(&mut self) -> Result<crate::discipline::ReceiverReport, Error> {
        let mut report = nmea::parse_rmc(&self.sensor(GPS_RMC_SENSOR)?);
        // Without a fix the count is what an operator waits on, so it is read every time.
        if !report.locked || self.reports.is_multiple_of(SATELLITE_READ_EVERY) {
            self.fix_data = self
                .sensor(GPS_GGA_SENSOR)
                .map(|sentence| nmea::parse_gga(&sentence))
                .unwrap_or_default();
        }
        self.reports = self.reports.wrapping_add(1);
        report.satellites = self.fix_data.satellites;
        report.position = self.fix_data.position;
        report.hdop = self.fix_data.hdop;
        Ok(report)
    }
}

type PulseWrap = Box<
    dyn FnOnce(Box<dyn crate::discipline::PulseSource>) -> Box<dyn crate::discipline::PulseSource>
        + Send,
>;

mod nmea;
mod tx_correction;
use tx_correction::TxFrequencyCorrection;

/// Callers read the clock from a streaming hot path, so time reads must not wait
/// on a lock. UHD does not allow concurrent settings changes, so those hold
/// `settings`.
struct SharedUsrp {
    usrp: Usrp,
    settings: Mutex<()>,
}

impl SharedUsrp {
    fn current_ticks(&self, clock_hz: f64) -> Result<u64, Error> {
        let ts = self.usrp.get_current_time(0).map_err(|e| {
            let context = format!("UHD: get_current_time: {}", e);
            Error::from(e).context(context)
        })?;
        Ok(timespec_to_ticks(&ts, clock_hz))
    }

    fn configure<T>(&self, change: impl FnOnce(&Usrp) -> T) -> T {
        let _settings = self.settings.lock();
        change(&self.usrp)
    }
}

fn record_async_tx_event(health: &mut TxRadioHealth, code: u32) {
    const BURST_ACK: u32 = 0x01;
    const UNDERFLOW: u32 = 0x02;
    const SEQUENCE_ERROR: u32 = 0x04;
    const TIME_ERROR: u32 = 0x08;
    const UNDERFLOW_IN_PACKET: u32 = 0x10;
    const SEQUENCE_ERROR_IN_BURST: u32 = 0x20;
    const USER_PAYLOAD: u32 = 0x40;
    const KNOWN: u32 = BURST_ACK
        | UNDERFLOW
        | SEQUENCE_ERROR
        | TIME_ERROR
        | UNDERFLOW_IN_PACKET
        | SEQUENCE_ERROR_IN_BURST
        | USER_PAYLOAD;

    health.burst_acks += u64::from(code & BURST_ACK != 0);
    health.underflows += u64::from(code & (UNDERFLOW | UNDERFLOW_IN_PACKET) != 0);
    health.sequence_errors += u64::from(code & (SEQUENCE_ERROR | SEQUENCE_ERROR_IN_BURST) != 0);
    health.late_packets += u64::from(code & TIME_ERROR != 0);
    health.unknown_events += u64::from(code & (USER_PAYLOAD | !KNOWN) != 0);
}

/// `clock_hz` must be the master clock rate UHD reports, not the requested one, or
/// timestamps drift from the sample stream.
fn ticks_to_timespec(ticks: u64, clock_hz: f64) -> TimeSpec {
    let whole_hz = clock_hz.trunc();
    let rate = whole_hz as u64;
    let seconds = ticks / rate;
    let remainder_ticks = (ticks % rate) as f64 - seconds as f64 * (clock_hz - whole_hz);
    let mut seconds = seconds as i64;
    let mut fraction = remainder_ticks / clock_hz;
    if fraction < 0.0 {
        seconds -= 1;
        fraction += 1.0;
    }
    TimeSpec { seconds, fraction }
}

fn timespec_to_ticks(ts: &TimeSpec, clock_hz: f64) -> u64 {
    let whole_hz = clock_hz.trunc();
    let whole_ticks = ts.seconds * whole_hz as i64;
    let remainder_ticks = ts.seconds as f64 * (clock_hz - whole_hz) + ts.fraction * clock_hz;
    (whole_ticks + remainder_ticks.round() as i64) as u64
}

const NANOS_PER_SECOND: f64 = 1e9;

/// Ticks per sample within this of a whole number count as aligned.
const TICK_ALIGNMENT_TOLERANCE: f64 = 1e-6;

/// The reported sample rate in samples per `tick_rate` ticks.
fn rate_against_ticks(rate_hz: f64, clock_hz: f64, tick_rate: u64) -> f64 {
    let ticks_per_sample = clock_hz / rate_hz;
    let whole = ticks_per_sample.round();
    if whole >= 1.0 && (ticks_per_sample - whole).abs() < TICK_ALIGNMENT_TOLERANCE {
        tick_rate as f64 / whole
    } else {
        tick_rate as f64 / ticks_per_sample
    }
}

fn log_tx_tick_alignment(master_clock_rate: u64, tx_sample_rate_hz: f64) {
    let ticks_per_sample = master_clock_rate as f64 / tx_sample_rate_hz;
    let whole = ticks_per_sample.round();
    if whole >= 1.0 && (ticks_per_sample - whole).abs() < TICK_ALIGNMENT_TOLERANCE {
        info!("UHD: tick alignment: {master_clock_rate}/{tx_sample_rate_hz}={whole} ticks/sample");
    } else {
        log::warn!(
            "UHD: master_clock_rate {master_clock_rate} is not aligned to TX sample rate {tx_sample_rate_hz}, {ticks_per_sample} ticks/sample"
        );
    }
}

/// Doublings tried when discovering how high the device clock goes.
const CLOCK_CEILING_DOUBLINGS: usize = 4;

/// Reads and writes a USRP master clock for [`crate::clock::select_device_clock`].
/// UHD exposes no master-clock range, so a ceiling has to be found by asking.
struct UhdClockProbe<'a> {
    usrp: &'a mut Usrp,
    max_clock_hz: Option<u64>,
}

impl crate::clock::ClockProbe for UhdClockProbe<'_> {
    fn current_hz(&mut self) -> Result<u64, Error> {
        let clock = self.usrp.get_master_clock_rate(0).map_err(|e| {
            let context = format!("UHD: get master clock rate: {e}");
            Error::from(e).context(context)
        })?;
        Ok(clock.round() as u64)
    }

    fn ceiling_hz(&mut self) -> Result<u64, Error> {
        if let Some(max) = self.max_clock_hz {
            return Ok(max);
        }
        let anchor = self.current_hz()?;
        let mut ceiling = anchor;
        let mut candidate = anchor;
        for _ in 0..CLOCK_CEILING_DOUBLINGS {
            candidate = candidate.saturating_mul(2);
            let applied = self.try_clock(candidate)?;
            ceiling = ceiling.max(applied);
            if applied < candidate {
                break;
            }
        }
        debug!("UHD: master clock ceiling discovered as {ceiling} Hz from {anchor} Hz");
        Ok(ceiling)
    }

    fn try_clock(&mut self, candidate_hz: u64) -> Result<u64, Error> {
        // A refused value is a candidate the device will not run, not a failure. The
        // readback below reports where the device actually is either way.
        if let Err(e) = self.usrp.set_master_clock_rate(candidate_hz as f64, 0) {
            debug!("UHD: master clock {candidate_hz} Hz refused: {e}");
        }
        self.current_hz()
    }
}

fn finish_calibration<T>(
    created: Result<T, Error>,
    restore: impl FnOnce() -> Result<(), Error>,
) -> Result<T, Error> {
    match (created, restore()) {
        (Ok(stream), Ok(())) => Ok(stream),
        (Err(error), Ok(())) | (Ok(_), Err(error)) => Err(error),
        (Err(primary), Err(restore)) => {
            let message = format!("{primary}. RX bandwidth restoration also failed: {restore}");
            Err(primary.context(message))
        }
    }
}

fn calibration_rx_bandwidth(receive: f64, master_clock: f64, maximum: f64) -> Option<f64> {
    let temporary = master_clock.min(maximum);
    (temporary > receive).then_some(temporary)
}

// B-series boards use the AD936x, whose TX quadrature calibration tones must pass the RX filter.
fn tx_calibration_uses_rx_filter(motherboard: &str) -> bool {
    motherboard.starts_with("B2")
}

trait CalibrationRxFilter {
    fn bandwidth(&self) -> Result<f64, Error>;
    fn maximum_bandwidth(&self) -> Result<f64, Error>;
    fn set_bandwidth(&self, bandwidth_hz: f64) -> Result<(), Error>;
}

struct UsrpRxFilter<U> {
    usrp: U,
    channel: usize,
}

impl<U: std::ops::Deref<Target = Usrp>> CalibrationRxFilter for UsrpRxFilter<U> {
    fn bandwidth(&self) -> Result<f64, Error> {
        Ok(self.usrp.get_rx_bandwidth(self.channel)?)
    }

    fn maximum_bandwidth(&self) -> Result<f64, Error> {
        Ok(self
            .usrp
            .get_rx_bandwidth_range(self.channel)
            .and_then(|range| range.stop())?)
    }

    fn set_bandwidth(&self, bandwidth_hz: f64) -> Result<(), Error> {
        Ok(self.usrp.set_rx_bandwidth(bandwidth_hz, self.channel)?)
    }
}

/// Runs `calibrate`, which must trigger the AD936x TX quadrature calibration, with the RX
/// filter widened, then restores and verifies the saved RX bandwidth even if `calibrate` fails.
fn with_calibration_rx_filter<F: CalibrationRxFilter, T>(
    filter: &mut F,
    master_clock_hz: f64,
    calibrate: impl FnOnce(&mut F) -> Result<T, Error>,
) -> Result<T, Error> {
    let saved = filter
        .bandwidth()
        .map_err(|e| e.context("UHD: read RX bandwidth before TX calibration"))?;
    let maximum = filter
        .maximum_bandwidth()
        .map_err(|e| e.context("UHD: read RX bandwidth limit for TX calibration"))?;
    let Some(temporary) = calibration_rx_bandwidth(saved, master_clock_hz, maximum) else {
        return calibrate(filter);
    };
    let calibrated = (|| {
        filter
            .set_bandwidth(temporary)
            .map_err(|e| e.context("UHD: widen RX bandwidth for TX calibration"))?;
        let applied = filter
            .bandwidth()
            .map_err(|e| e.context("UHD: read calibration RX bandwidth"))?;
        if applied + BANDWIDTH_READBACK_TOLERANCE_HZ < temporary {
            return Err(Error::invalid_setting(format!(
                "UHD: calibration RX bandwidth requested={temporary} applied={applied}"
            )));
        }
        info!(
            "UHD: TX calibration RX bandwidth saved={saved} temporary={temporary} applied={applied}"
        );
        calibrate(filter)
    })();
    finish_calibration(calibrated, || {
        filter
            .set_bandwidth(saved)
            .map_err(|e| e.context("UHD: restore RX bandwidth after TX calibration"))?;
        let applied = filter
            .bandwidth()
            .map_err(|e| e.context("UHD: read restored RX bandwidth"))?;
        if (applied - saved).abs() > BANDWIDTH_READBACK_TOLERANCE_HZ {
            return Err(Error::invalid_setting(format!(
                "UHD: restored RX bandwidth saved={saved} applied={applied}"
            )));
        }
        info!("UHD: restored RX bandwidth after TX calibration: {applied}");
        Ok(())
    })
}

/// A USRP radio with TX and optional RX. Both streams use the device master clock for timestamps.
/// Configure RX and clock sources before splitting. Native RX activation starts immediately.
pub struct UhdRadio {
    tx_rate_hz: f64,
    rx_rate_hz: f64,
    channel: usize,
    rx_channel: usize,
    master_clock_rate: u64,
    clock_hz: f64,
    /// A configured clock is applied as given. Without one the backend selects a clock
    /// that divides every requested rate.
    clock_pinned: bool,
    max_clock_hz: Option<u64>,
    /// Clock selection works from what the caller asked for, not from the applied rate.
    /// A driver can coerce a rate to a fraction of a Hz, which no clock divides.
    tx_rate_request_hz: Option<f64>,
    rx_rate_request_hz: Option<f64>,
    tx_lo_offset_hz: f64,
    tx_correction: TxFrequencyCorrection,
    tx_streamer: Option<TransmitStreamer<Complex32>>,
    rx_streamer: Option<ReceiveStreamer<Complex32>>,
    tx_calibration_uses_rx_filter: bool,
    gps: Option<crate::Gps>,
    pulse_wrap: Option<PulseWrap>,
    tx_carrier_hz: Option<f64>,
    // Must drop after the streamers. SoapyUHD streamers crash if the device goes first.
    usrp: Usrp,
}

impl UhdRadio {
    /// Opens a USRP selected by `device_args`. Channel numbers start at zero.
    /// Supply the TX port name and gain in dB. An absent sample rate opens the device
    /// without configuring TX, for a caller that negotiates the rate later. An absent
    /// `master_clock_rate` selects a clock that divides every rate as rates arrive.
    /// The driver can round rates, so use the applied rates when calculating timestamps.
    pub fn new(
        device_args: &str,
        channel: usize,
        tx_antenna: &str,
        tx_gain_db: f64,
        master_clock_rate: Option<u64>,
        max_master_clock_rate: Option<u64>,
        tx_sample_rate_hz: Option<usize>,
    ) -> Result<UhdRadio, Error> {
        if let Some(rate) = tx_sample_rate_hz {
            crate::stream::positive_hz(rate as f64, "TX sample rate")?;
        }
        crate::stream::finite(tx_gain_db, "TX gain")?;
        if let Some(mcr) = master_clock_rate {
            crate::stream::positive_hz(mcr as f64, "master clock rate")?;
        }
        let mut usrp = Usrp::open(device_args).map_err(|e| {
            let context = format!("UHD: failed to open device: {}", e);
            Error::from(e).context(context)
        })?;

        info!("UHD: device opened, args={}", device_args);

        // Rate negotiation depends on the master clock, so configure it first.
        if let Some(mcr) = master_clock_rate {
            usrp.set_master_clock_rate(mcr as f64, 0).map_err(|e| {
                let context = format!("UHD: set master clock rate: {}", e);
                Error::from(e).context(context)
            })?;
        }

        let actual_mcr = usrp.get_master_clock_rate(0).map_err(|e| {
            let context = format!("UHD: get master clock rate: {}", e);
            Error::from(e).context(context)
        })?;
        match master_clock_rate {
            Some(mcr) => info!("UHD: master_clock_rate requested={mcr} actual={actual_mcr}"),
            None => info!(
                "UHD: master_clock_rate not configured, device default={actual_mcr}, selecting one per sample rate"
            ),
        }

        if let Some(rate) = tx_sample_rate_hz {
            log_tx_tick_alignment(actual_mcr.round() as u64, rate as f64);
        }

        usrp.set_tx_antenna(tx_antenna, channel).map_err(|e| {
            let context = format!("UHD: set TX antenna: {}", e);
            Error::from(e).context(context)
        })?;
        usrp.set_tx_gain(tx_gain_db, channel, "").map_err(|e| {
            let context = format!("UHD: set TX gain: {}", e);
            Error::from(e).context(context)
        })?;

        let mb_name = usrp.get_motherboard_name(0).unwrap_or_default();
        info!(
            "UHD: motherboard={} channel={} antenna={} gain={}dB",
            mb_name, channel, tx_antenna, tx_gain_db
        );

        let mut radio = UhdRadio {
            tx_rate_hz: 0.0,
            rx_rate_hz: 0.0,
            usrp,
            channel,
            rx_channel: channel,
            master_clock_rate: actual_mcr.round() as u64,
            clock_hz: actual_mcr,
            clock_pinned: master_clock_rate.is_some(),
            max_clock_hz: max_master_clock_rate,
            tx_rate_request_hz: None,
            rx_rate_request_hz: None,
            tx_lo_offset_hz: 0.0,
            tx_correction: TxFrequencyCorrection::default(),
            tx_streamer: None,
            rx_streamer: None,
            tx_calibration_uses_rx_filter: tx_calibration_uses_rx_filter(&mb_name),
            gps: None,
            pulse_wrap: None,
            tx_carrier_hz: None,
        };
        match tx_sample_rate_hz {
            Some(rate) => {
                crate::Radio::set_tx_sample_rate(&mut radio, rate as f64)?;
            }
            None => {
                radio.refresh_clock()?;
            }
        }
        Ok(radio)
    }

    /// Select before tuning. Software correction requires timed TX.
    pub fn with_software_tx_frequency_correction(mut self, enabled: bool) -> Self {
        self.tx_correction = if enabled {
            TxFrequencyCorrection::software()
        } else {
            TxFrequencyCorrection::Hardware
        };
        self
    }

    /// Whether the device reports a GPS receiver. UHD looks for one once per FPGA load,
    /// and some boards answer only from the second open after power-up.
    pub fn has_gps(&self) -> bool {
        self.usrp
            .get_mboard_sensor_names(0)
            .is_ok_and(|names| names.iter().any(|name| name == GPS_TIME_SENSOR))
    }

    /// Takes the time of each tick from the device's GPS receiver, whose pulse becomes
    /// the device time source. [`crate::Gps::Pps`] also corrects the
    /// oscillator error.
    pub fn with_gps(mut self, gps: crate::Gps) -> Result<Self, Error> {
        if !self.has_gps() {
            return Err(Error::unsupported(
                "GPS time on a device with no GPS receiver",
            ));
        }
        self.set_time_source(GPS_TIME_SOURCE)?;
        self.gps = Some(gps);
        Ok(self)
    }

    /// Like [`Self::with_gps`], with the receiver's pulses passed through `wrap`
    /// before they reach the clock. An application can use it to drop or delay pulses.
    pub fn with_gps_through(
        self,
        gps: crate::Gps,
        wrap: impl FnOnce(
            Box<dyn crate::discipline::PulseSource>,
        ) -> Box<dyn crate::discipline::PulseSource>
        + Send
        + 'static,
    ) -> Result<Self, Error> {
        let mut this = self.with_gps(gps)?;
        this.pulse_wrap = Some(Box::new(wrap));
        Ok(this)
    }

    /// Re-reads the master clock and the applied TX rate. UHD moves the master clock
    /// itself to reach a requested rate, so the stored clock goes stale the moment a rate
    /// is applied, and it is the divisor behind every timestamp.
    fn refresh_clock(&mut self) -> Result<u64, Error> {
        let clock = self.usrp.get_master_clock_rate(0).map_err(|e| {
            let context = format!("UHD: get master clock rate: {e}");
            Error::from(e).context(context)
        })?;
        crate::stream::positive_hz(clock, "master clock rate")?;
        self.master_clock_rate = clock.round() as u64;
        self.clock_hz = clock;
        let tx_rate_hz = self.usrp.get_tx_sample_rate(self.channel).map_err(|e| {
            let context = format!("UHD: read TX rate: {e}");
            Error::from(e).context(context)
        })?;
        self.tx_rate_hz = rate_against_ticks(tx_rate_hz, self.clock_hz, self.master_clock_rate);
        Ok(self.master_clock_rate)
    }

    fn requested_rates_hz(&self) -> Vec<f64> {
        let mut rates = Vec::new();
        if let Some(rate) = self.tx_rate_request_hz {
            rates.push(rate);
        }
        if let Some(rate) = self.rx_rate_request_hz {
            rates.push(rate);
        }
        rates
    }

    /// Applies a clock that divides every requested rate. Does nothing when the caller
    /// pinned a clock or when no rate has been requested yet.
    fn select_clock(&mut self) -> Result<(), Error> {
        if self.clock_pinned {
            return Ok(());
        }
        let rates = self.requested_rates_hz();
        if rates.is_empty() {
            return Ok(());
        }
        let mut probe = UhdClockProbe {
            usrp: &mut self.usrp,
            max_clock_hz: self.max_clock_hz,
        };
        let clock = crate::clock::select_device_clock(&mut probe, &rates)?;
        self.master_clock_rate = clock;
        self.clock_hz = self.usrp.get_master_clock_rate(0).map_err(|e| {
            let context = format!("UHD: get master clock rate: {e}");
            Error::from(e).context(context)
        })?;
        info!(
            "UHD: selected master_clock_rate={clock} actual={} for rates {rates:?}",
            self.clock_hz
        );
        Ok(())
    }

    /// Set clock source (e.g. "internal", "external", "gpsdo").
    pub fn set_clock_source(&self, source: &str) -> Result<(), Error> {
        self.usrp.set_clock_source(source, 0).map_err(|e| {
            let context = format!("UHD: set clock source: {}", e);
            Error::from(e).context(context)
        })?;
        info!("UHD: clock source set to '{}'", source);
        Ok(())
    }

    /// Selects the device time source, such as `internal`, `external`, or `gpsdo`.
    /// This does not itself reset hardware time.
    pub fn set_time_source(&self, source: &str) -> Result<(), Error> {
        self.usrp.set_time_source(source, 0).map_err(|e| {
            let context = format!("UHD: time source: {}", e);
            Error::from(e).context(context)
        })?;
        info!("UHD: time source set to '{}'", source);
        Ok(())
    }
}

/// Applies a TX gain and reads back what the device settled on.
fn apply_tx_gain(usrp: &Usrp, gain_db: f64, channel: usize) -> Result<f64, Error> {
    crate::stream::finite(gain_db, "TX gain")?;
    usrp.set_tx_gain(gain_db, channel, "").map_err(|e| {
        let context = format!("UHD: set TX gain: {e}");
        Error::from(e).context(context)
    })?;
    usrp.get_tx_gain(channel, "").map_err(|e| {
        let context = format!("UHD: read TX gain: {e}");
        Error::from(e).context(context)
    })
}

impl Radio for UhdRadio {
    fn tx_capabilities(&self) -> crate::TxCapabilities {
        let capabilities = crate::TxCapabilities::from([
            crate::TxCapability::BurstEnd,
            crate::TxCapability::ClockReset,
        ]);
        if self.supports_timed_tx() {
            capabilities.with(crate::TxCapability::TimedSamples)
        } else {
            capabilities
        }
    }

    fn tx_sample_rate_hz(&self) -> f64 {
        self.tx_rate_hz
    }
    fn rx_sample_rate_hz(&self) -> Option<f64> {
        self.rx_streamer.as_ref().map(|_| self.rx_rate_hz)
    }
    fn supports_timed_tx(&self) -> bool {
        true
    }
    fn tick_rate(&self) -> u64 {
        self.master_clock_rate
    }

    fn set_tx_frequency(&mut self, center_frequency: usize) -> Result<(), Error> {
        crate::stream::positive_hz(center_frequency as f64, "set_tx_frequency")?;
        let request = self
            .tx_correction
            .tune_request(center_frequency as f64, self.tx_lo_offset_hz)?;
        let result = self
            .usrp
            .set_tx_frequency(&request, self.channel)
            .map_err(|e| {
                let context = format!("UHD: set TX freq: {}", e);
                Error::from(e).context(context)
            })?;
        self.tx_correction.update_tune(
            center_frequency as f64,
            result.actual_rf_freq(),
            result.actual_dsp_freq(),
        )?;
        self.tx_carrier_hz = Some(center_frequency as f64);
        debug!(
            "UHD: TX tune target_rf={} actual_rf={} dsp={}",
            result.target_rf_freq(),
            result.actual_rf_freq(),
            result.actual_dsp_freq()
        );
        Ok(())
    }

    fn set_tick_rate(&mut self, tick_rate: u64) -> Result<u64, Error> {
        crate::stream::positive_hz(tick_rate as f64, "master clock rate")?;
        self.usrp
            .set_master_clock_rate(tick_rate as f64, 0)
            .map_err(|e| {
                let context = format!("UHD: set master clock rate: {}", e);
                Error::from(e).context(context)
            })?;
        // An explicit clock wins over selection for the rest of this radio's life.
        self.clock_pinned = true;
        self.refresh_clock()?;
        info!(
            "UHD: master_clock_rate requested={} actual={} tx_rate={}",
            tick_rate, self.master_clock_rate, self.tx_rate_hz
        );
        Ok(self.master_clock_rate)
    }
    fn set_tx_sample_rate(&mut self, sample_rate_hz: f64) -> Result<f64, Error> {
        crate::stream::positive_hz(sample_rate_hz, "set_tx_sample_rate")?;
        self.tx_rate_request_hz = Some(sample_rate_hz);
        // The clock decides which rates are reachable, so choose it before asking.
        self.select_clock()?;
        self.usrp
            .set_tx_sample_rate(sample_rate_hz, self.channel)
            .map_err(|e| {
                let context = format!("UHD: set TX rate: {}", e);
                Error::from(e).context(context)
            })?;
        self.refresh_clock()?;
        log_tx_tick_alignment(self.master_clock_rate, self.tx_rate_hz);
        Ok(self.tx_rate_hz)
    }

    fn set_tx_bandwidth(&mut self, bandwidth: usize) -> Result<(), Error> {
        crate::stream::positive_hz(bandwidth as f64, "set_tx_bandwidth")?;
        self.usrp
            .set_tx_bandwidth(bandwidth as f64, self.channel)
            .map_err(|e| {
                let context = format!("UHD: set TX bandwidth: {}", e);
                Error::from(e).context(context)
            })?;
        Ok(())
    }

    fn set_tx_lo_offset_hz(&mut self, offset_hz: i64) -> Result<(), Error> {
        self.tx_lo_offset_hz = offset_hz as f64;
        Ok(())
    }

    fn tx_gain_range_db(&self) -> Option<(f64, f64)> {
        let range = self.usrp.get_tx_gain_range(self.channel, "").ok()?;
        Some((range.start().ok()?, range.stop().ok()?))
    }

    fn tx_gain_db(&self) -> Option<f64> {
        self.usrp.get_tx_gain(self.channel, "").ok()
    }

    fn hardware_time(&self) -> Result<u64, Error> {
        let ts = self.usrp.get_current_time(0).map_err(|e| {
            let context = format!("UHD: get_current_time: {e}");
            Error::from(e).context(context)
        })?;
        Ok(timespec_to_ticks(&ts, self.clock_hz))
    }

    fn set_tx_gain(&mut self, gain_db: f64) -> Result<f64, Error> {
        apply_tx_gain(&self.usrp, gain_db, self.channel)
    }

    fn setup_rx(
        &mut self,
        channel: usize,
        antenna: &str,
        sample_rate_hz: f64,
        bandwidth_hz: f64,
        gain_db: Option<f64>,
    ) -> Result<f64, Error> {
        crate::stream::positive_hz(sample_rate_hz, "RX sample rate")?;
        crate::stream::positive_hz(bandwidth_hz, "RX bandwidth")?;
        if let Some(gain) = gain_db {
            crate::stream::finite(gain, "RX gain")?;
        }
        self.rx_channel = channel;
        self.rx_rate_request_hz = Some(sample_rate_hz);
        // A clock chosen for TX alone need not divide this rate, so choose again now that
        // both are known, then put the TX rate back against the new clock.
        let reapply_tx = !self.clock_pinned && self.tx_rate_request_hz.is_some();
        self.select_clock()?;
        if reapply_tx {
            let tx_request = self.tx_rate_request_hz.expect("checked above");
            self.usrp
                .set_tx_sample_rate(tx_request, self.channel)
                .map_err(|e| {
                    let context = format!("UHD: set TX rate: {}", e);
                    Error::from(e).context(context)
                })?;
            self.refresh_clock()?;
            log_tx_tick_alignment(self.master_clock_rate, self.tx_rate_hz);
        }
        self.usrp.set_rx_antenna(antenna, channel).map_err(|e| {
            let context = format!("UHD: set RX antenna: {}", e);
            Error::from(e).context(context)
        })?;
        self.usrp
            .set_rx_sample_rate(sample_rate_hz, channel)
            .map_err(|e| {
                let context = format!("UHD: set RX rate: {}", e);
                Error::from(e).context(context)
            })?;
        self.usrp
            .set_rx_bandwidth(bandwidth_hz, channel)
            .map_err(|e| {
                let context = format!("UHD: set RX bandwidth: {}", e);
                Error::from(e).context(context)
            })?;
        if let Some(gain) = gain_db {
            self.usrp.set_rx_gain(gain, channel, "").map_err(|e| {
                let context = format!("UHD: set RX gain: {}", e);
                Error::from(e).context(context)
            })?;
        }
        let rx_streamer = self
            .usrp
            .get_rx_stream(
                &StreamArgs::<Complex32>::builder()
                    .channels(vec![channel])
                    .build(),
            )
            .map_err(|e| {
                let context = format!("UHD: create RX stream: {}", e);
                Error::from(e).context(context)
            })?;
        self.rx_streamer = Some(rx_streamer);
        info!(
            "UHD: RX configured antenna={} rate={} bw={} gain={:?}",
            antenna, sample_rate_hz, bandwidth_hz, gain_db
        );
        let rx_rate_hz = self.usrp.get_rx_sample_rate(channel).map_err(|e| {
            let context = format!("UHD: read RX rate: {e}");
            Error::from(e).context(context)
        })?;
        self.rx_rate_hz = rate_against_ticks(rx_rate_hz, self.clock_hz, self.master_clock_rate);
        Ok(self.rx_rate_hz)
    }

    fn split(self: Box<Self>) -> Result<(Box<dyn RadioTx>, Option<Box<dyn RadioRx>>), Error> {
        let mut this = *self;
        // The TX streamer is built here, not at open, because selecting the device clock
        // during rate negotiation retunes the converters and invalidates any streamer
        // that already exists.
        let calibrate_on_split = this.tx_streamer.is_none()
            && this.rx_streamer.is_some()
            && this.tx_calibration_uses_rx_filter;
        let tx_args = StreamArgs::<Complex32>::builder()
            .channels(vec![this.channel])
            .build();
        let mut filter = UsrpRxFilter {
            usrp: &mut this.usrp,
            channel: this.rx_channel,
        };
        let tx_streamer = this.tx_streamer.take();
        let create_tx_streamer = |filter: &mut UsrpRxFilter<&mut Usrp>| match tx_streamer {
            Some(streamer) => Ok(streamer),
            None => filter
                .usrp
                .get_tx_stream(&tx_args)
                .map_err(|e| Error::from(e).context("UHD: create TX stream")),
        };
        // AD9361 TX enable calibrates through the RX filter before streaming.
        let tx_streamer = if calibrate_on_split {
            with_calibration_rx_filter(
                &mut filter,
                this.master_clock_rate as f64,
                create_tx_streamer,
            )?
        } else {
            create_tx_streamer(&mut filter)?
        };
        let usrp = Arc::new(SharedUsrp {
            usrp: this.usrp,
            settings: Mutex::new(()),
        });
        let tx = UhdTxHalf {
            tx_rate_hz: this.tx_rate_hz,
            usrp: usrp.clone(),
            tx_streamer,
            master_clock_rate: this.master_clock_rate,
            clock_hz: this.clock_hz,
            start_of_burst: true,
            health: TxRadioHealth::default(),
            channel: this.channel,
            tx_lo_offset_hz: this.tx_lo_offset_hz,
            tx_correction: this.tx_correction,
            calibration_rx_channel: (this.rx_streamer.is_some()
                && this.tx_calibration_uses_rx_filter)
                .then_some(this.rx_channel),
        };
        let rx_channel = this.rx_channel;
        let rx = this.rx_streamer.map(|s| -> Box<dyn RadioRx> {
            Box::new(UhdRxHalf {
                rx_rate_hz: this.rx_rate_hz,
                usrp: usrp.clone(),
                rx_streamer: s,
                master_clock_rate: this.master_clock_rate,
                clock_hz: this.clock_hz,
                channel: rx_channel,
            })
        });
        if let Some(gps) = this.gps {
            let source: Box<dyn crate::discipline::PulseSource> = Box::new(UhdGpsPulse {
                usrp,
                clock_hz: this.clock_hz,
                reports: 0,
                fix_data: nmea::FixData::default(),
            });
            let source = match this.pulse_wrap {
                Some(wrap) => wrap(source),
                None => source,
            };
            return crate::discipline::discipline(
                Box::new(tx),
                rx,
                source,
                this.tx_carrier_hz,
                None,
                gps,
            );
        }
        Ok((Box::new(tx), rx))
    }
}

struct UhdTxHalf {
    tx_rate_hz: f64,
    tx_streamer: TransmitStreamer<Complex32>,
    // Must drop after the streamer.
    usrp: Arc<SharedUsrp>,
    master_clock_rate: u64,
    clock_hz: f64,
    start_of_burst: bool,
    health: TxRadioHealth,
    channel: usize,
    tx_lo_offset_hz: f64,
    tx_correction: TxFrequencyCorrection,
    calibration_rx_channel: Option<usize>,
}

struct UhdClockReader {
    usrp: Arc<SharedUsrp>,
    clock_hz: f64,
}

impl crate::RadioClock for UhdClockReader {
    fn get_hardware_time(&self) -> Result<u64, Error> {
        self.usrp.current_ticks(self.clock_hz)
    }
}

impl RadioTx for UhdTxHalf {
    fn clock_reader(&self) -> Option<Box<dyn crate::RadioClock>> {
        Some(Box::new(UhdClockReader {
            usrp: Arc::clone(&self.usrp),
            clock_hz: self.clock_hz,
        }))
    }

    fn clock_rate_offset(&self) -> f64 {
        self.clock_hz / self.master_clock_rate as f64 - 1.0
    }

    fn capabilities(&self) -> crate::TxCapabilities {
        crate::TxCapabilities::from([
            crate::TxCapability::TimedSamples,
            crate::TxCapability::ClockReset,
            crate::TxCapability::BurstEnd,
        ])
    }
    fn write(
        &mut self,
        samples: &[Complex32],
        metadata: crate::TxMetadata,
    ) -> Result<usize, Error> {
        let native = match metadata.schedule {
            crate::Schedule::At(time) => {
                let ts = ticks_to_timespec(time.ticks(), self.clock_hz);
                TransmitMetadata::with_time(
                    ts.seconds,
                    ts.fraction,
                    self.start_of_burst,
                    metadata.end_of_burst,
                )?
            }
            crate::Schedule::Immediate => {
                TransmitMetadata::with_flags(self.start_of_burst, metadata.end_of_burst)?
            }
        };
        let corrected = self.tx_correction.samples(
            samples,
            metadata.schedule,
            self.tx_rate_hz,
            self.master_clock_rate,
        )?;
        let count = self
            .tx_streamer
            .send_with_metadata(&mut [corrected], &native, 1.0)?;
        if count > samples.len() {
            return Err(Error::incomplete_write(count, samples.len()));
        }
        if count != 0 {
            self.start_of_burst = metadata.end_of_burst && count == samples.len();
        }
        Ok(count)
    }
    fn end_burst(&mut self) -> Result<(), Error> {
        let metadata = TransmitMetadata::with_flags(false, true)?;
        let empty: &[Complex32] = &[];
        let result = self
            .tx_streamer
            .send_with_metadata(&mut [empty], &metadata, 0.1);
        finish_tx_send(result, 0, &mut self.start_of_burst)?;
        self.start_of_burst = true;
        Ok(())
    }

    fn tx_sample_rate_hz(&self) -> f64 {
        self.tx_rate_hz
    }
    fn supports_timed_tx(&self) -> bool {
        true
    }
    fn tick_rate(&self) -> u64 {
        self.master_clock_rate
    }

    fn get_hardware_time(&self) -> Result<u64, Error> {
        self.usrp.current_ticks(self.clock_hz)
    }

    fn set_hardware_time(&self, ticks: u64) -> Result<(), Error> {
        let ts = ticks_to_timespec(ticks, self.clock_hz);
        self.usrp
            .configure(|usrp| usrp.set_time_unknown_pps(ts.seconds, ts.fraction))
            .map_err(|e| {
                let context = format!("UHD: set_time_unknown_pps: {}", e);
                Error::from(e).context(context)
            })?;
        Ok(())
    }

    fn transmit(&mut self, samples: &[Complex32]) -> Result<(), Error> {
        self.transmit_at(samples, None)
    }

    fn prepare_transmit(&mut self, max_samples: usize) -> Result<(), Error> {
        self.tx_correction.prepare(max_samples);
        if let Some(event) = self.tx_streamer.recv_async_msg(0.0).map_err(|e| {
            let context = format!("UHD: prepare TX async metadata: {e}");
            Error::from(e).context(context)
        })? {
            record_async_tx_event(&mut self.health, event.code);
        }
        Ok(())
    }

    fn transmit_at(&mut self, samples: &[Complex32], tick: Option<u64>) -> Result<(), Error> {
        if self.tx_correction.is_software() {
            return self.write_all(
                samples,
                crate::TxMetadata {
                    schedule: tick.map_or(crate::Schedule::Immediate, |ticks| {
                        crate::Schedule::At(crate::DeviceTime::from_ticks(ticks))
                    }),
                    end_of_burst: false,
                },
            );
        }
        self.send_samples(samples, tick)
    }

    fn enable_transmit(&mut self, enable: bool) -> Result<(), Error> {
        self.enable_transmit_at(enable, None)
    }

    fn enable_transmit_at(&mut self, enable: bool, tick: Option<u64>) -> Result<(), Error> {
        if tick.is_some() {
            return Err(Error::unsupported("timed TX activation"));
        }
        if enable {
            self.start_of_burst = true;
        } else {
            self.end_burst()?;
        }
        Ok(())
    }

    fn tx_health(&mut self) -> Result<TxRadioHealth, Error> {
        // Keep event collection on the stream owner and cap each nonblocking
        // drain so diagnostics cannot delay a timed write indefinitely.
        for _ in 0..256 {
            let Some(event) = self.tx_streamer.recv_async_msg(0.0).map_err(|e| {
                let context = format!("UHD: TX async metadata: {e}");
                Error::from(e).context(context)
            })?
            else {
                break;
            };
            record_async_tx_event(&mut self.health, event.code);
        }
        Ok(self.health)
    }

    fn set_tx_frequency_hz(&mut self, frequency_hz: f64) -> Result<(), Error> {
        crate::stream::positive_hz(frequency_hz, "frequency")?;
        let request = self
            .tx_correction
            .tune_request(frequency_hz, self.tx_lo_offset_hz)?;
        let channel = self.channel;
        let master_clock_hz = self.master_clock_rate as f64;
        let calibration_rx_channel = self.calibration_rx_channel;
        let correction = &mut self.tx_correction;
        self.usrp.configure(|usrp| {
            let mut tune = || {
                let result = usrp.set_tx_frequency(&request, channel).map_err(|e| {
                    let context = format!("UHD: set TX freq: {}", e);
                    Error::from(e).context(context)
                })?;
                correction.update_tune(
                    frequency_hz,
                    result.actual_rf_freq(),
                    result.actual_dsp_freq(),
                )
            };
            // UHD recalibrates TX quadrature when a retune leaves its private calibration
            // window, so any retune may need the wide RX filter.
            match calibration_rx_channel {
                Some(channel) => with_calibration_rx_filter(
                    &mut UsrpRxFilter { usrp, channel },
                    master_clock_hz,
                    |_| tune(),
                ),
                None => tune(),
            }
        })
    }

    fn set_tx_gain(&mut self, gain_db: f64) -> Result<f64, Error> {
        self.usrp
            .configure(|usrp| apply_tx_gain(usrp, gain_db, self.channel))
    }
}

impl UhdTxHalf {
    fn send_samples(&mut self, samples: &[Complex32], tick: Option<u64>) -> Result<(), Error> {
        let metadata = match tick {
            Some(t) => {
                let ts = ticks_to_timespec(t, self.clock_hz);
                TransmitMetadata::with_time(ts.seconds, ts.fraction, self.start_of_burst, false)
                    .map_err(|e| {
                        let context = format!("UHD: TX metadata: {}", e);
                        Error::from(e).context(context)
                    })?
            }
            None => TransmitMetadata::new().map_err(|e| {
                let context = format!("UHD: TX metadata: {}", e);
                Error::from(e).context(context)
            })?,
        };

        let result = self
            .tx_streamer
            .send_with_metadata(&mut [samples], &metadata, 1.0);
        finish_tx_send(result, samples.len(), &mut self.start_of_burst)
    }
}

fn finish_tx_send(
    result: Result<usize, uhd::Error>,
    requested_samples: usize,
    start_of_burst: &mut bool,
) -> Result<(), Error> {
    let sent_samples = result.map_err(|error| {
        let context = format!("UHD: TX send: {error}");
        Error::from(error).context(context)
    })?;
    if sent_samples != requested_samples {
        return Err(Error::incomplete_write(sent_samples, requested_samples));
    }
    *start_of_burst = false;
    Ok(())
}

struct UhdRxHalf {
    rx_rate_hz: f64,
    rx_streamer: ReceiveStreamer<Complex32>,
    // Must drop after the streamer.
    usrp: Arc<SharedUsrp>,
    master_clock_rate: u64,
    clock_hz: f64,
    channel: usize,
}

impl RadioRx for UhdRxHalf {
    fn rx_sample_rate_hz(&self) -> f64 {
        self.rx_rate_hz
    }
    fn tick_rate(&self) -> u64 {
        self.master_clock_rate
    }

    fn get_hardware_time(&self) -> Result<u64, Error> {
        self.usrp.current_ticks(self.clock_hz)
    }

    fn rx_read(&mut self, buf: &mut [Complex32], timeout_us: i64) -> Result<RxReadResult, Error> {
        if timeout_us < 0 {
            return Err(Error::unsupported("unbounded RX wait"));
        }
        let timeout_s = timeout_us as f64 / 1_000_000.0;
        let md = self
            .rx_streamer
            .receive(&mut [buf], timeout_s, false)
            .map_err(|e| {
                let context = format!("UHD: RX recv: {}", e);
                Error::from(e).context(context)
            })?;

        // Overflow metadata timestamps the resumed samples, allowing callers to measure the gap.
        let time_ticks = md
            .time_spec()
            .map_err(|e| {
                let context = format!("UHD: RX metadata: {}", e);
                Error::from(e).context(context)
            })?
            .map(|ts| timespec_to_ticks(&ts, self.clock_hz))
            .unwrap_or(0);

        if let Some(err) = md.last_error().map_err(|e| {
            let context = format!("UHD: RX metadata: {}", e);
            Error::from(e).context(context)
        })? {
            use uhd::ReceiveErrorKind;
            match err.kind() {
                ReceiveErrorKind::Timeout => {
                    return Ok(RxReadResult {
                        samples_read: 0,
                        time_ticks: 0,
                        overflow: false,
                    });
                }
                ReceiveErrorKind::Overflow => {
                    return Ok(RxReadResult {
                        samples_read: md.samples(),
                        time_ticks,
                        overflow: true,
                    });
                }
                _ => {
                    log::warn!("UHD: RX error: {:?}", err);
                }
            }
        }

        Ok(RxReadResult {
            samples_read: md.samples(),
            time_ticks,
            overflow: false,
        })
    }

    fn rx_activate(&mut self, time_ticks: Option<u64>) -> Result<(), Error> {
        let time = match time_ticks {
            None => StreamTime::Now,
            Some(ticks) => {
                // `Later` names an absolute device time, not a delay.
                let ts = ticks_to_timespec(ticks, self.clock_hz);
                let nanos = (ts.fraction * NANOS_PER_SECOND).round() as u32;
                StreamTime::Later(std::time::Duration::new(ts.seconds as u64, nanos))
            }
        };
        self.rx_streamer
            .send_command(&StreamCommand {
                time,
                command_type: StreamCommandType::StartContinuous,
            })
            .map_err(|e| {
                let context = format!("UHD: RX activate: {}", e);
                Error::from(e).context(context)
            })?;
        Ok(())
    }

    fn stop(&mut self) -> Result<(), Error> {
        self.rx_streamer
            .send_command(&StreamCommand {
                time: StreamTime::Now,
                command_type: StreamCommandType::StopContinuous,
            })
            .map_err(|e| {
                let context = format!("UHD: RX deactivate: {}", e);
                Error::from(e).context(context)
            })?;
        Ok(())
    }

    fn set_rx_frequency(&mut self, frequency_hz: f64) -> Result<(), Error> {
        crate::stream::positive_hz(frequency_hz, "frequency")?;
        let tune = TuneRequest::with_frequency(frequency_hz);
        self.usrp
            .configure(|usrp| usrp.set_rx_frequency(&tune, self.channel))
            .map_err(|e| {
                let context = format!("UHD: set RX freq: {}", e);
                Error::from(e).context(context)
            })?;
        Ok(())
    }

    fn set_rx_gain(&mut self, gain_db: f64) -> Result<(), Error> {
        crate::stream::finite(gain_db, "gain")?;
        self.usrp
            .configure(|usrp| usrp.set_rx_gain(gain_db, self.channel, ""))
            .map_err(|e| {
                let context = format!("UHD: set RX gain: {}", e);
                Error::from(e).context(context)
            })
    }
}

#[cfg(test)]
mod tests {
    use super::{
        CalibrationRxFilter, TxRadioHealth, calibration_rx_bandwidth, finish_calibration,
        finish_tx_send, rate_against_ticks, record_async_tx_event, ticks_to_timespec,
        timespec_to_ticks, tx_calibration_uses_rx_filter, with_calibration_rx_filter,
    };
    use crate::error::{Error, ErrorKind};
    use std::cell::RefCell;

    const NARROW_HZ: f64 = 5e6;
    const MASTER_CLOCK_HZ: f64 = 30.72e6;
    const MAXIMUM_HZ: f64 = 56e6;

    #[derive(Debug, PartialEq)]
    enum Step {
        Read(f64),
        Maximum,
        Set(f64),
        Calibrate,
    }

    struct FakeRxFilter {
        bandwidth: RefCell<f64>,
        steps: RefCell<Vec<Step>>,
        // A set to this bandwidth is accepted but applies `shortfall_hz` less.
        short_set: Option<(f64, f64)>,
        fail_set: Option<f64>,
    }

    impl FakeRxFilter {
        fn new(bandwidth: f64) -> Self {
            Self {
                bandwidth: RefCell::new(bandwidth),
                steps: RefCell::new(Vec::new()),
                short_set: None,
                fail_set: None,
            }
        }
    }

    impl CalibrationRxFilter for FakeRxFilter {
        fn bandwidth(&self) -> Result<f64, Error> {
            let bandwidth = *self.bandwidth.borrow();
            self.steps.borrow_mut().push(Step::Read(bandwidth));
            Ok(bandwidth)
        }

        fn maximum_bandwidth(&self) -> Result<f64, Error> {
            self.steps.borrow_mut().push(Step::Maximum);
            Ok(MAXIMUM_HZ)
        }

        fn set_bandwidth(&self, bandwidth_hz: f64) -> Result<(), Error> {
            self.steps.borrow_mut().push(Step::Set(bandwidth_hz));
            if self.fail_set == Some(bandwidth_hz) {
                return Err(Error::new(ErrorKind::Backend, "set refused"));
            }
            let applied = match self.short_set {
                Some((requested, shortfall_hz)) if requested == bandwidth_hz => {
                    bandwidth_hz - shortfall_hz
                }
                _ => bandwidth_hz,
            };
            *self.bandwidth.borrow_mut() = applied;
            Ok(())
        }
    }

    fn calibrate(filter: &mut FakeRxFilter, outcome: Result<u8, Error>) -> Result<u8, Error> {
        with_calibration_rx_filter(filter, MASTER_CLOCK_HZ, |filter| {
            filter.steps.borrow_mut().push(Step::Calibrate);
            outcome
        })
    }

    #[test]
    fn calibration_runs_inside_a_verified_widen_and_restore() {
        let mut filter = FakeRxFilter::new(NARROW_HZ);
        assert_eq!(calibrate(&mut filter, Ok(7)).unwrap(), 7);
        assert_eq!(
            *filter.steps.borrow(),
            [
                Step::Read(NARROW_HZ),
                Step::Maximum,
                Step::Set(MASTER_CLOCK_HZ),
                Step::Read(MASTER_CLOCK_HZ),
                Step::Calibrate,
                Step::Set(NARROW_HZ),
                Step::Read(NARROW_HZ),
            ]
        );
    }

    #[test]
    fn wide_receive_filter_calibrates_without_touching_it() {
        let mut filter = FakeRxFilter::new(MAXIMUM_HZ);
        assert_eq!(calibrate(&mut filter, Ok(7)).unwrap(), 7);
        assert_eq!(
            *filter.steps.borrow(),
            [Step::Read(MAXIMUM_HZ), Step::Maximum, Step::Calibrate]
        );
    }

    #[test]
    fn failed_calibration_still_restores_and_keeps_its_error() {
        let mut filter = FakeRxFilter::new(NARROW_HZ);
        let error =
            calibrate(&mut filter, Err(Error::new(ErrorKind::Timeout, "tune"))).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::Timeout);
        assert_eq!(*filter.bandwidth.borrow(), NARROW_HZ);
        assert_eq!(filter.steps.borrow()[5], Step::Set(NARROW_HZ));
    }

    #[test]
    fn short_widen_skips_calibration_and_restores() {
        let mut filter = FakeRxFilter::new(NARROW_HZ);
        filter.short_set = Some((MASTER_CLOCK_HZ, 2.0));
        let error = calibrate(&mut filter, Ok(7)).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::InvalidSetting);
        assert!(!filter.steps.borrow().contains(&Step::Calibrate));
        assert_eq!(*filter.bandwidth.borrow(), NARROW_HZ);
    }

    #[test]
    fn refused_widen_skips_calibration_and_restores() {
        let mut filter = FakeRxFilter::new(NARROW_HZ);
        filter.fail_set = Some(MASTER_CLOCK_HZ);
        let error = calibrate(&mut filter, Ok(7)).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::Backend);
        assert!(!filter.steps.borrow().contains(&Step::Calibrate));
        assert_eq!(filter.steps.borrow().last(), Some(&Step::Read(NARROW_HZ)));
    }

    #[test]
    fn unverified_restore_fails_a_successful_calibration() {
        let mut filter = FakeRxFilter::new(NARROW_HZ);
        filter.short_set = Some((NARROW_HZ, 2.0));
        let error = calibrate(&mut filter, Ok(7)).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::InvalidSetting);
        assert!(error.to_string().contains("restored RX bandwidth"));
    }

    #[test]
    fn only_b_series_boards_widen_the_rx_filter_for_tx_calibration() {
        for name in ["B200", "B210", "B200mini", "B205mini", "B200?"] {
            assert!(tx_calibration_uses_rx_filter(name), "{name}");
        }
        for name in ["", "X310", "N310", "N210", "E310", "E320"] {
            assert!(!tx_calibration_uses_rx_filter(name), "{name}");
        }
    }

    #[test]
    fn calibration_filter_respects_device_limit_and_preserves_wider_receive_filter() {
        assert_eq!(calibration_rx_bandwidth(5e6, 30.72e6, 56e6), Some(30.72e6));
        assert_eq!(calibration_rx_bandwidth(5e6, 61.44e6, 56e6), Some(56e6));
        assert_eq!(calibration_rx_bandwidth(40e6, 30.72e6, 56e6), None);
        assert_eq!(calibration_rx_bandwidth(56e6, 61.44e6, 56e6), None);
    }

    #[test]
    fn calibration_restores_on_success_and_failed_creation() {
        for created in [Ok(7_u8), Err(Error::new(ErrorKind::Backend, "create"))] {
            let expected = created.is_ok();
            let mut restored = false;
            let result = finish_calibration(created, || {
                restored = true;
                Ok(())
            });
            assert!(restored);
            assert_eq!(result.is_ok(), expected);
        }
    }

    #[test]
    fn calibration_preserves_primary_kind_and_both_failure_contexts() {
        let error = finish_calibration::<()>(
            Err(Error::new(ErrorKind::Timeout, "create timed out")),
            || Err(Error::new(ErrorKind::Disconnected, "restore disconnected")),
        )
        .unwrap_err();
        assert_eq!(error.kind(), ErrorKind::Timeout);
        assert!(error.to_string().contains("create timed out"));
        assert!(error.to_string().contains("restore disconnected"));
    }

    #[test]
    fn calibration_drops_created_stream_when_restoration_fails() {
        struct Stream<'a>(&'a std::cell::Cell<bool>);
        impl Drop for Stream<'_> {
            fn drop(&mut self) {
                self.0.set(true);
            }
        }
        let dropped = std::cell::Cell::new(false);
        let result = finish_calibration(Ok(Stream(&dropped)), || {
            Err(Error::new(ErrorKind::Backend, "restore"))
        });
        assert!(result.is_err());
        assert!(dropped.get());
    }

    #[test]
    fn complete_data_and_empty_stop_sends_commit_the_burst_flag() {
        for count in [0, 10] {
            let mut start = true;
            finish_tx_send(Ok(count), count, &mut start).unwrap();
            assert!(!start);
        }
    }

    #[test]
    fn short_or_invalid_send_counts_are_errors_and_preserve_burst_state() {
        for (sent, requested) in [(0, 10), (5, 10), (11, 10), (1, 0)] {
            for initial in [false, true] {
                let mut start = initial;
                let error = finish_tx_send(Ok(sent), requested, &mut start).unwrap_err();
                assert!(error.to_string().contains("incomplete TX write"));
                assert_eq!(start, initial);
            }
        }
    }

    #[test]
    fn failed_stop_or_data_send_returns_the_native_error_without_committing_state() {
        for requested in [0, 10] {
            let mut start = true;
            let error = finish_tx_send(Err(uhd::Error::Usb), requested, &mut start).unwrap_err();
            assert!(error.to_string().contains("USB communication problem"));
            assert!(start);
        }
    }

    #[test]
    fn async_tx_events_are_classified_without_double_counting_variants() {
        let mut health = TxRadioHealth::default();
        record_async_tx_event(&mut health, 0x10);
        record_async_tx_event(&mut health, 0x08 | 0x20);
        record_async_tx_event(&mut health, 0x40);

        assert_eq!(health.underflows, 1);
        assert_eq!(health.late_packets, 1);
        assert_eq!(health.sequence_errors, 1);
        assert_eq!(health.unknown_events, 1);
    }

    /// The rate a B210 reports for a requested 39,321,600 Hz.
    const COERCED_CLOCK_HZ: f64 = 39_321_600.222_120_1;
    const WRITE_TICKS: u64 = 196_608;

    #[test]
    fn a_tick_converts_to_the_time_the_device_reaches_it() {
        for write in [0u64, 1, 899, 60_000] {
            let ticks = write * WRITE_TICKS;
            let time = ticks_to_timespec(ticks, COERCED_CLOCK_HZ);
            assert!((0.0..1.0).contains(&time.fraction));
            let seconds = time.seconds as f64 + time.fraction;
            let device_ticks = seconds * COERCED_CLOCK_HZ;
            assert!(
                (device_ticks - ticks as f64).abs() < 0.01,
                "write {write} lands {} ticks off",
                device_ticks - ticks as f64
            );
        }
    }

    #[test]
    fn tick_and_time_conversions_round_trip() {
        const DAY_TICKS: u64 = 86_400 * 39_321_600;
        for clock_hz in [COERCED_CLOCK_HZ, 30_720_000.0, 39_321_599.75] {
            for ticks in [0, 1, WRITE_TICKS - 1, 39_321_600, 39_321_601, DAY_TICKS + 7] {
                let time = ticks_to_timespec(ticks, clock_hz);
                assert_eq!(
                    timespec_to_ticks(&time, clock_hz),
                    ticks,
                    "{ticks} ticks at {clock_hz} Hz"
                );
            }
        }
    }

    #[test]
    fn a_rate_divides_the_tick_rate_by_the_ticks_a_sample_spans() {
        const TICK_RATE: u64 = 39_321_600;
        let reported_hz = COERCED_CLOCK_HZ / 8.0;
        assert_eq!(
            rate_against_ticks(reported_hz, COERCED_CLOCK_HZ, TICK_RATE),
            4_915_200.0
        );
        assert_eq!(
            rate_against_ticks(4_915_200.0, 39_321_600.0, TICK_RATE),
            4_915_200.0
        );
        let uneven = rate_against_ticks(4_000_000.0, 39_321_600.0, TICK_RATE);
        assert!((uneven - 4_000_000.0).abs() < 1e-6);
    }
}
