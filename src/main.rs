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
mod ublox;

use env_logger::{Builder, Target};

#[macro_use]
extern crate log;

use thiserror::Error;

use gnss_rtk::prelude::{
    Almanac, Config, EARTH_J2000, Method, Rc, Solver, UserParameters, UserProfile,
};

use tokio::sync::mpsc;

use ublox::{Message, Ublox};

use crate::{cli::Cli, kepler::KeplerBuffer, time::Time};

#[derive(Debug, Error)]
pub enum Error {
    #[error("non supported constellation {0}")]
    NonSupportedGnss(u8),
    #[error("non supported signal {0}")]
    NonSupportedSignal(u8),
}

#[tokio::main]
async fn main() -> Result<(), Error> {
    let mut builder = Builder::from_default_env();

    builder
        .target(Target::Stdout)
        .format_timestamp_secs()
        .format_module_path(false)
        .init();

    // cli and user args
    let cli = Cli::new();

    let almanac = Almanac::until_2035().unwrap_or_else(|e| {
        panic!("Failed to obtain Almanac definition: {}", e);
    });

    let frame = almanac.frame_from_uid(EARTH_J2000).unwrap_or_else(|e| {
        panic!("Failed to obtain Frame definition: {}", e);
    });

    let sampling_period_nanos = 10_000_000_000;

    // create channels
    let (ublox_tx, mut ublox_rx) = mpsc::channel(16);

    let time_source = Time {};

    let kepler_buf = Rc::new(KeplerBuffer::new());

    let mut user_profile = UserProfile::default();
    let mut user_params = UserParameters::default();

    let mut cfg = Config::default();
    cfg.solver.max_gdop = 10.0;

    debug!("deployed with {} {:#?}", user_profile, cfg);

    let mut solver = Solver::new_survey(
        almanac,
        frame,
        cfg,
        Rc::clone(&kepler_buf),
        Rc::clone(&kepler_buf),
        Rc::clone(&kepler_buf),
        Rc::clone(&kepler_buf),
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

    loop {
        while let Some(msg) = ublox_rx.recv().await {
            match msg {
                Message::Proposal(candidates) => {
                    let epoch = candidates[0].epoch;
                    debug!("{} - new proposal ({} candidates)", epoch, candidates.len());

                    match solver.ppp(epoch, user_params, &candidates) {
                        Ok(pvt) => {
                            let (lat, long, alt) = pvt.lat_long_alt_deg_deg_m;

                            info!(
                                "new solution | lat={:.6}° long={:.6} alt={:.6}m | dt={:.6E}s drift={:.6E}s/s",
                                lat, long, alt, pvt.clock_offset_s, pvt.clock_drift_s_s
                            );
                        },
                        Err(e) => {
                            error!("solver error: {}", e);
                            solver.reset();
                        },
                    }
                },

                Message::Kepler(keplerian) => {
                    kepler_buf.latch(keplerian);
                },
            }
        }
    }
}
