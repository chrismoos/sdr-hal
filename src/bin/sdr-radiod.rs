use std::path::PathBuf;

use clap::{Parser, Subcommand};
use log::info;
use sdr_hal::config::{DeviceConfig, RadioConfig};
use sdr_hal::daemon::config::DEFAULT_CONFIG_PATH;
use sdr_hal::daemon::{RadiodConfig, RxDefaults, serve};

#[path = "sdr-radiod/plan.rs"]
mod plan;

#[derive(Parser)]
#[command(
    about = "SDR radio server: serves a local SDR over the network",
    args_conflicts_with_subcommands = true,
    subcommand_negates_reqs = true
)]
struct Args {
    #[command(subcommand)]
    command: Option<Command>,

    #[arg(long, default_value = DEFAULT_CONFIG_PATH)]
    config: PathBuf,

    #[arg(
        long,
        visible_alias = "radio",
        required = true,
        help = "Hardware radio JSON configuration"
    )]
    radio_config: Option<PathBuf>,
}

#[derive(Subcommand)]
enum Command {
    /// Choose a composite configuration for a set of clients, or check an existing one
    Plan(plan::PlanArgs),
}

fn main() -> Result<(), sdr_hal::error::Error> {
    let args = Args::parse();
    if let Some(Command::Plan(plan_args)) = args.command {
        std::process::exit(plan::run(plan_args));
    }
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    let config = RadiodConfig::load_from_path(&args.config)?;
    sdr_hal::daemon::realtime::configure(config.realtime);
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .on_thread_start(sdr_hal::daemon::realtime::apply_control)
        .build()?;
    sdr_hal::daemon::realtime::apply_control();
    runtime.block_on(run(args, config))
}

async fn run(args: Args, config: RadiodConfig) -> Result<(), sdr_hal::error::Error> {
    let radio_path = args
        .radio_config
        .ok_or("--radio-config is required to serve a radio")?;
    let mut radio_config = RadioConfig::load(&radio_path)?;
    if matches!(radio_config.device, DeviceConfig::Network { .. }) {
        return Err("radiod requires a local radio backend, not another network radio".into());
    }
    info!("radiod: serving {} radio", radio_config.device.kind_name());

    // Rates and the device clock come from the client, so the device opens unconfigured
    // and the radio file's own stream settings are ignored. Composite mode is the
    // exception: the shared stream is the operator's, so the device opens configured and
    // the analog filter bandwidths stay whatever the radio file names.
    match &config.composite {
        Some(composite) => {
            let rate = usize::try_from(composite.device_rate_hz)
                .map_err(|_| "composite.device_rate_hz exceeds platform usize")?;
            radio_config.tx_sample_rate_hz = rate;
            if radio_config.device.has_rx() {
                radio_config.rx_sample_rate_hz = Some(rate);
            }
            // An absent analog bandwidth has to cover the whole composite span, not one
            // client's channel, or a carrier away from center is filtered out.
            if radio_config.tx_bandwidth_hz.is_none() {
                radio_config.tx_bandwidth_hz = Some(rate);
            }
            if radio_config.rx_bandwidth_hz.is_none() && radio_config.device.has_rx() {
                radio_config.rx_bandwidth_hz = Some(rate);
            }
            radio_config.calibrate_loop_delay &= config.calibrate_loop_delay;
        }
        None => {
            // The client measures through the daemon, so the device does not also measure.
            radio_config.calibrate_loop_delay = false;
            radio_config.tx_sample_rate_hz = 0;
            radio_config.tx_bandwidth_hz = None;
            radio_config.rx_sample_rate_hz = None;
            radio_config.rx_bandwidth_hz = None;
        }
    }
    let radio = radio_config.open()?;
    match &config.composite {
        Some(composite) => {
            // Refuse to come up on a device that cannot serve the plan, rather than
            // letting the first client discover it. A coerced rate moves every carrier
            // and a clock that does not divide the rate makes timestamps inexact.
            composite.verify_device(radio.as_ref())?;
            info!(
                "radiod: composite device open at {} Hz, TX center {} Hz, RX center {} Hz, {} clock ticks per sample",
                composite.device_rate_hz,
                composite.tx_center_hz,
                composite.rx_center_hz,
                radio.tick_rate() / composite.device_rate_hz
            );
        }
        None => info!("radiod: device open with no stream configured, waiting for a client"),
    }
    let rx_defaults = RxDefaults {
        antenna: radio_config.device.rx_antenna_or_default(),
        gain_db: radio_config.device.rx_gain_db_f64(),
    };
    let reopen_config = radio_config.clone();
    serve(
        radio,
        Box::new(move || reopen_config.open()),
        radio_config.device.has_rx(),
        radio_config.device.kind_name().to_string(),
        rx_defaults,
        config.composite,
        config.listen,
        config.data_listen,
        None,
        async {
            let _ = tokio::signal::ctrl_c().await;
            info!("radiod: shutting down");
        },
    )
    .await?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uses_default_listener_config_and_accepts_an_override() {
        let args = Args::try_parse_from([
            "sdr-radiod",
            "--radio-config",
            "config/radio_soapy_plutosky.json",
        ])
        .unwrap();
        assert_eq!(args.config, PathBuf::from(DEFAULT_CONFIG_PATH));
        assert_eq!(
            args.radio_config,
            Some(PathBuf::from("config/radio_soapy_plutosky.json"))
        );
        let args = Args::try_parse_from([
            "sdr-radiod",
            "--config",
            "custom.json",
            "--radio",
            "hardware.json",
        ])
        .unwrap();
        assert_eq!(args.config, PathBuf::from("custom.json"));
        assert_eq!(args.radio_config, Some(PathBuf::from("hardware.json")));
        assert!(Args::try_parse_from(["sdr-radiod"]).is_err());
    }

    #[test]
    fn plan_needs_no_radio_config() {
        let args = Args::try_parse_from([
            "sdr-radiod",
            "plan",
            "--client",
            "tx=881.52M,rx=836.52M,rate=4.9152M",
            "--max-device-rate",
            "30.72M",
        ])
        .unwrap();
        assert!(matches!(args.command, Some(Command::Plan(_))));
    }

    #[test]
    fn a_composite_flag_is_not_accepted_any_more() {
        // Verification happens at startup, so there is no separate mode to run.
        assert!(
            Args::try_parse_from(["sdr-radiod", "--radio-config", "hardware.json", "--check"])
                .is_err()
        );
    }
}
