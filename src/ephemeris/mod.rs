use thiserror::Error;
mod gps_qzss;

pub use gps_qzss::{
    GpsQzssLnavPendingSatEphemeris,
    // GpsQzssLnavSatEphemeris,
};

use gnss_protos::gps::lnav::GpsQzssLnavSubframe;

use gnss_rtk::prelude::{
    BiasRuntime, Constellation, Duration, Ephemeris, EphemerisSource, Epoch, SV,
    SatelliteClockCorrection, SpacebornBias,
};

use crate::kepler::SVKepler;

#[derive(Error, Debug)]
pub enum EphemerisError {
    /// This GNSS is not supported
    #[error("invalid or nont supported constellation")]
    InvalidConstellation,

    /// Only EPH-1, 2 and -3 contribute to this process
    #[error("GPS/QZSS L1 C/A: alamanch subframes unused")]
    InvalidGpsQzssSubframe,
}

#[derive(Default)]
pub struct EphemerisBuffer {
    gps_qzss: Vec<GpsQzssLnavPendingSatEphemeris>,
}

impl EphemerisBuffer {
    pub fn new() -> Self {
        Self {
            gps_qzss: Vec::with_capacity(16),
        }
    }

    /// Update buffer with new SBF
    pub fn update_gps_qzss_subframe(&mut self, satellite: SV, sbf: GpsQzssLnavSubframe) {
        if let Some(buffer) = self
            .gps_qzss
            .iter_mut()
            .find(|buf| buf.satellite == satellite)
        {
            buffer.update_sbf(sbf);
        } else {
            match GpsQzssLnavPendingSatEphemeris::from_gps_qzss_lnav_sbf(satellite, sbf) {
                Ok(new) => {
                    self.gps_qzss.push(new);
                },
                Err(e) => {
                    error!("{}", e);
                },
            }
        }
    }

    /// Browse (iterates) all resolved & validated keplerian states
    /// in current buffer
    pub fn resolved_keplerian_states(&self, now: Epoch) -> Box<impl Iterator<Item = SVKepler>> {
        // browses all GPS/QZSS satellites
        Box::new(
            self.gps_qzss
                .iter()
                .filter_map(|satellite| match satellite.validate() {
                    Some(validated) => Some(validated),
                    _ => None,
                }),
        )
    }
}

impl SpacebornBias for EphemerisBuffer {
    fn clock_bias(&self, rtm: &BiasRuntime) -> SatelliteClockCorrection {
        match rtm.sv.constellation {
            Constellation::GPS | Constellation::QZSS => self
                .gps_qzss
                .iter()
                .filter_map(|buf| {
                    if buf.satellite == rtm.sv {
                        if let Some(validated) = buf.validate() {
                            Some(validated.sat_clock_correction_at(rtm.epoch))
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                })
                .reduce(|k, _| k)
                .unwrap_or_default(),
            other => {
                error!("{} constellation is not supported", other);
                Default::default()
            },
        }
    }

    fn group_delay(&self, rtm: &BiasRuntime) -> Duration {
        match rtm.sv.constellation {
            Constellation::GPS | Constellation::QZSS => self
                .gps_qzss
                .iter()
                .filter_map(|buf| {
                    if buf.satellite == rtm.sv {
                        if let Some(validated) = buf.validate() {
                            Some(Duration::from_seconds(validated.sbf1.tgd))
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                })
                .reduce(|k, _| k)
                .unwrap_or(Duration::ZERO),
            other => {
                error!("{} constellation is not supported", other);
                Duration::ZERO
            },
        }
    }

    fn mw_bias(&self, _: &BiasRuntime) -> f64 {
        0.0
    }
}

impl EphemerisSource for EphemerisBuffer {
    fn ephemeris_data(&self, epoch: Epoch, satellite: SV) -> Option<Ephemeris> {
        // TODO: replaced by internal solver
        None
    }
}
