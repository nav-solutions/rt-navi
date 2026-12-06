use crate::{ephemeris::EphemerisError, kepler::SVKepler};

use gnss_protos::gps::lnav::{
    // GpsQzssLnavFrame,
    GpsQzssLnavHow,
    GpsQzssLnavSubframe,
    GpsQzssLnavSubframe1,
    GpsQzssLnavSubframe2,
    GpsQzssLnavSubframe3,
    GpsQzssLnavSubframeEnum,
    week_10b_unwrapping,
};

use gnss_rtk::prelude::{Constellation, Duration, Epoch, SV, SatelliteClockCorrection};

#[derive(Debug, Default, Clone)]
pub struct GpsQzssLnavSatEphemeris {
    /// Satellite as [SV]
    satellite: SV,

    /// [GpsQzssLnavHow]
    how: GpsQzssLnavHow,

    /// GPS/QZSS SUBF-1
    pub(crate) sbf1: GpsQzssLnavSubframe1,

    /// GPS/QZSS SUBF-2
    sbf2: GpsQzssLnavSubframe2,

    /// GPS/QZSS SUBF-3
    sbf3: GpsQzssLnavSubframe3,
}

impl GpsQzssLnavSatEphemeris {
    /// Returns [SatelliteClockCorrection] at specified [Epoch]: always feasible,
    /// accuracy of results depends on ephemeris management.
    pub fn sat_clock_correction_at(&self, now: Epoch) -> SatelliteClockCorrection {
        let ts = self.satellite.constellation.timescale().unwrap_or_else(|| {
            panic!("internal error: failed to determine timescle");
        });

        let now = now.to_time_scale(ts);
        let (a0, a1, a2) = (self.sbf1.af0, self.sbf1.af1, self.sbf1.af2);

        let toc = self.toc(now);
        let mut dt = (now - toc).to_seconds();

        for _ in 0..10 {
            dt -= a0 + a1 * dt + a2 * dt.powi(2);
        }

        let dt = Duration::from_seconds(a0 + a1 * dt + a2 * dt.powi(2));
        SatelliteClockCorrection::without_relativistic_correction(dt)
    }

    /// Returns ToC expressed in correct [TimeScale]
    pub fn toc(&self, now: Epoch) -> Epoch {
        let ts = self.satellite.constellation.timescale().unwrap_or_else(|| {
            panic!("internal error: failed to determine timescle");
        });

        let now = now.to_time_scale(ts);
        let toc_nanos = (self.sbf1.toc as u64) * 1_000_000_000;
        let week = week_10b_unwrapping(now, self.sbf1.week);

        Epoch::from_time_of_week(week, toc_nanos, ts)
    }

    /// Returns ToC expressed in correct [TimeScale]
    pub fn toe(&self, now: Epoch) -> Epoch {
        let ts = self.satellite.constellation.timescale().unwrap_or_else(|| {
            panic!("internal error: failed to determine timescle");
        });

        let now = now.to_time_scale(ts);
        let toe_nanos = (self.sbf2.toe as u64) * 1_000_000_000;
        let week = week_10b_unwrapping(now, self.sbf1.week);

        Epoch::from_time_of_week(week, toe_nanos, ts)
    }

    pub fn to_kepler(&self, now: Epoch) -> SVKepler {
        let toe_s = self.sbf2.toe;
        let toc = self.toc(now);
        let toe = self.toe(now);

        SVKepler::from_gps_qzss_lnav(
            self.satellite,
            toe_s as f64,
            toc,
            toe,
            &self.sbf1,
            &self.sbf2,
            &self.sbf3,
        )
    }
}

#[derive(Debug, Default, Clone)]
pub struct GpsQzssLnavPendingSatEphemeris {
    /// Satellite as [SV]
    pub satellite: SV,

    /// GPS/QZSS HOW
    pub how: GpsQzssLnavHow,

    /// GPS/QZSS SUBF-1
    pub sbf1: Option<GpsQzssLnavSubframe1>,

    /// GPS/QZSS SUBF-2
    pub sbf2: Option<GpsQzssLnavSubframe2>,

    /// GPS/QZSS SUBF-3
    pub sbf3: Option<GpsQzssLnavSubframe3>,
}

impl GpsQzssLnavPendingSatEphemeris {
    /// Initializes [GpsQzssLnavPendingSatEphemeris] from collected [GpsQzssLnavFrame]
    pub fn from_gps_qzss_lnav_sbf(
        satellite: SV,
        sbf: GpsQzssLnavSubframe,
    ) -> Result<Self, EphemerisError> {
        match satellite.constellation {
            Constellation::GPS | Constellation::QZSS => {},
            _ => {
                return Err(EphemerisError::InvalidConstellation);
            },
        }

        match sbf.subframe {
            GpsQzssLnavSubframeEnum::Ephemeris1(eph1) => Ok(Self {
                satellite,
                how: sbf.how,
                sbf1: Some(eph1),
                sbf2: None,
                sbf3: None,
            }),
            GpsQzssLnavSubframeEnum::Ephemeris2(eph2) => Ok(Self {
                satellite,
                how: sbf.how,
                sbf1: None,
                sbf2: Some(eph2),
                sbf3: None,
            }),
            GpsQzssLnavSubframeEnum::Ephemeris3(eph3) => Ok(Self {
                satellite,
                how: sbf.how,
                sbf1: None,
                sbf2: None,
                sbf3: Some(eph3),
            }),
            _ => {
                // this application does not process ALMx subframes
                Err(EphemerisError::InvalidGpsQzssSubframe)
            },
        }
    }

    pub fn update_sbf(&mut self, sbf: GpsQzssLnavSubframe) {
        self.how = sbf.how.clone();

        match sbf.subframe {
            GpsQzssLnavSubframeEnum::Ephemeris1(eph1) => {
                self.sbf1 = Some(eph1);
            },
            GpsQzssLnavSubframeEnum::Ephemeris2(eph2) => {
                self.sbf2 = Some(eph2);
            },
            GpsQzssLnavSubframeEnum::Ephemeris3(eph3) => {
                self.sbf3 = Some(eph3);
            },
            _ => {},
        }
    }

    pub fn validate(&self) -> Option<GpsQzssLnavSatEphemeris> {
        if let Some(sbf1) = self.sbf1.as_ref() {
            if let Some(sbf2) = self.sbf2.as_ref() {
                if let Some(sbf3) = self.sbf3.as_ref() {
                    if sbf2.iode == sbf3.iode {
                        if sbf1.iodc() as u8 == sbf2.iode {
                            return Some(GpsQzssLnavSatEphemeris {
                                how: self.how.clone(),
                                sbf1: sbf1.clone(),
                                sbf2: sbf2.clone(),
                                sbf3: sbf3.clone(),
                                satellite: self.satellite,
                            });
                        }
                    }
                }
            }
        }

        None
    }
}
