/*
 * rt-navi is part of the Nav-solutions framework.
 *
 * Authors: Guillaume W. Bres <guillaume.bressaix@gmail.com> et al.
 * (cf. https://github.com/nav-solutions/rt-navi/graphs/contributors)
 * This framework is licensed under Mozilla Public V2 license.
 *
 * Documentation:
 *
 *   https://github.com/nav-solutions/
 *   https://github.com/nav-solutions/gnss-rtk
 *   https://github.com/ublox-rs/ublox
 */

mod bias;
mod cli;
// mod clock;
mod ephemeris;
mod kepler;
// mod rtcm;
mod time;
mod tui;
mod ublox;

use std::time::Duration;

use env_logger::{Builder, Env, Target};

#[macro_use]
extern crate log;

use thiserror::Error;

use anise::prelude::MetaAlmanac;

use gnss_rtk::prelude::{Config, EARTH_J2000, Rc, Solver, UserParameters, UserProfile};

use tokio::sync::mpsc;

use ublox::{Message, Ublox};

use crate::{
    bias::EnvironmentBias,
    cli::Cli,
    ephemeris::EphemerisBuffer,
    kepler::KeplerBuffer,
    time::Time,
    tui::{App, LogBuffer, Tui},
};

/// Terminal UI refresh period
const TUI_REFRESH_PERIOD: Duration = Duration::from_millis(100);

#[derive(Debug, Error)]
pub enum Error {
    #[error("non supported constellation {0}")]
    NonSupportedGnss(u8),
    #[error("non supported signal {0}")]
    NonSupportedSignal(u8),
}

#[tokio::main]
async fn main() -> Result<(), Error> {
    // cli and user args
    let cli = Cli::new();
    let headless = cli.headless();

    // Logs are captured, to be displayed by the TUI. They are also
    // echoed to stdout, until the TUI is deployed (and when headless).
    let logs = LogBuffer::new();

    let mut builder = if headless {
        Builder::from_default_env()
    } else {
        Builder::from_env(Env::default().default_filter_or("info"))
    };

    builder
        .target(Target::Pipe(Box::new(logs.clone())))
        .format_timestamp_secs()
        .format_module_path(false)
        .init();

    // Almanac::until_2035() requires anise's "embed_ephem" feature: use the
    // (default) metaload feature instead. Kernels are downloaded once, then cached.
    let almanac = MetaAlmanac::latest().unwrap_or_else(|e| {
        panic!("Failed to obtain Almanac definition: {}", e);
    });

    let frame = almanac.frame_info(EARTH_J2000).unwrap_or_else(|e| {
        panic!("Failed to obtain Frame definition: {}", e);
    });

    let sampling_period_nanos = 10_000_000_000;

    // create channels
    let (ublox_tx, mut ublox_rx) = mpsc::channel(16);

    let time_source = Time {};

    // Keplerian states (from the decoded GPS/QZSS ephemeris):
    // serves as both OrbitSource and SpacebornBias
    let kepler_buf = Rc::new(KeplerBuffer::new());

    // The solver does not navigate from raw ephemeris yet:
    // this source remains empty, orbits are proposed by the KeplerBuffer.
    let eph_source = Rc::new(EphemerisBuffer::new());

    let environment = Rc::new(EnvironmentBias::default());

    let mut user_profile = UserProfile::default();
    let mut user_params = UserParameters::default();

    let mut cfg = Config::default();
    cfg.solver.max_gdop = 10.0;

    debug!("deployed with {} {:#?}", user_profile, cfg);

    let mut solver = Solver::new_survey(
        almanac,
        frame,
        cfg,
        eph_source,
        Rc::clone(&kepler_buf),
        Rc::clone(&kepler_buf),
        environment,
        time_source,
    );

    info!("solver deployed");
    debug!("deploying ublox..");

    let serial_port_opts = cli.serial_port_opts();

    let mut ublox = Ublox::new(serial_port_opts, ublox_tx);

    ublox.init(sampling_period_nanos);

    tokio::spawn(async move {
        ublox.tasklet().await;
    });

    info!("rt-navi deployed");

    let mut app = App::new();

    let mut tui = if headless {
        None
    } else {
        Some(Tui::new(logs.clone()))
    };

    let mut refresh = tokio::time::interval(TUI_REFRESH_PERIOD);

    loop {
        tokio::select! {
            msg = ublox_rx.recv() => {
                let Some(msg) = msg else {
                    error!("u-blox channel closed");
                    break;
                };

                match msg {
                    Message::Proposal(candidates) => {
                        let epoch = candidates[0].epoch;
                        debug!("{} - new proposal ({} candidates)", epoch, candidates.len());

                        app.on_proposal(&candidates);

                        match solver.ppp(epoch, user_params, &candidates) {
                            Ok(pvt) => {
                                let (lat, long, alt) = pvt.lat_long_alt_deg_deg_m;

                                info!(
                                    "new solution | lat={:.6}° long={:.6}° alt={:.6}m | dt={:.6E}s gdop={:.2}",
                                    lat, long, alt, pvt.clock_offset_s, pvt.gdop
                                );

                                app.on_solution(&pvt);
                            },
                            Err(e) => {
                                error!("solver error: {}", e);
                                app.on_solver_failure(e.to_string());
                                solver.reset();
                            },
                        }
                    },

                    Message::Kepler(keplerian) => {
                        app.on_ephemeris(keplerian.sv);
                        kepler_buf.latch(keplerian);
                    },

                    Message::UbxFix(fix) => {
                        app.on_ublox_fix(fix);
                    },
                }
            },

            _ = refresh.tick(), if tui.is_some() => {
                if let Some(tui) = tui.as_mut() {
                    if let Err(e) = tui.handle_events(&mut app).and_then(|_| tui.draw(&app)) {
                        error!("terminal failure: {}", e);
                        app.should_quit = true;
                    }
                }

                if app.should_quit {
                    break;
                }
            },
        }
    }

    // restores the terminal
    drop(tui);
    info!("rt-navi terminated");

    Ok(())
}
