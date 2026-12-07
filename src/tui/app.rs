use std::collections::VecDeque;

use gnss_rtk::prelude::{Candidate, Epoch, PVTSolution, SV};

use crate::ublox::UbxFix;

/// Maximal number of error samples kept (and plotted)
const ERROR_HISTORY: usize = 3600;

/// Maximal number of unmatched solutions kept, on both sides
const PENDING_CAPACITY: usize = 64;

/// Two solutions are compared when their epochs differ by less than this (seconds)
const MATCHING_TOLERANCE_S: f64 = 0.5;

/// WGS84 semi major axis (m)
const WGS84_A_M: f64 = 6_378_137.0;

/// WGS84 first eccentricity, squared
const WGS84_E2: f64 = 6.694_379_990_14E-3;

/// Tabs of the application
pub const TABS: [&str; 2] = ["Sky", "Error vs u-blox"];

/// One satellite, as projected in the sky
#[derive(Debug, Clone, Copy)]
pub struct SkySV {
    pub sv: SV,
    pub elevation_deg: f64,
    pub azimuth_deg: f64,
}

/// Summary of our latest navigation solution
#[derive(Debug, Clone, Copy)]
pub struct Solution {
    pub epoch: Epoch,
    pub lat_long_alt_deg_deg_m: (f64, f64, f64),
    pub clock_offset_s: f64,
    pub gdop: f64,
    pub num_sv: usize,
}

/// Difference between our solution and the u-blox solution,
/// in the local (East, North, Up) frame of the u-blox solution.
#[derive(Debug, Clone, Copy)]
pub struct ErrorSample {
    pub epoch: Epoch,
    pub east_m: f64,
    pub north_m: f64,
    pub up_m: f64,
}

impl ErrorSample {
    pub fn horizontal_m(&self) -> f64 {
        self.east_m.hypot(self.north_m)
    }

    pub fn norm_m(&self) -> f64 {
        (self.east_m.powi(2) + self.north_m.powi(2) + self.up_m.powi(2)).sqrt()
    }
}

/// Mean and root mean square of one error component
#[derive(Debug, Default, Clone, Copy)]
pub struct Statistics {
    pub mean: f64,
    pub rms: f64,
}

impl Statistics {
    fn new(values: impl Iterator<Item = f64>) -> Self {
        let (mut n, mut sum, mut sum_sq) = (0.0, 0.0, 0.0);

        for value in values {
            n += 1.0;
            sum += value;
            sum_sq += value * value;
        }

        if n == 0.0 {
            return Self::default();
        }

        Self {
            mean: sum / n,
            rms: (sum_sq / n).sqrt(),
        }
    }
}

#[derive(Default)]
pub struct App {
    /// Selected tab
    pub tab: usize,

    /// Exit request
    pub should_quit: bool,

    /// Satellites contributing to our latest solution
    pub sky: Vec<SkySV>,

    /// Satellites proposed to the solver, at latest epoch
    pub tracked: Vec<SV>,

    /// Satellites for which we have a valid keplerian state
    pub ephemerides: Vec<SV>,

    /// Our latest solution
    pub solution: Option<Solution>,

    /// Latest u-blox solution
    pub ublox: Option<UbxFix>,

    /// Number of solver failures, and latest one
    pub solver_failures: usize,
    pub last_failure: Option<String>,

    /// Error history (oldest first)
    pub errors: VecDeque<ErrorSample>,

    /// Our solutions (epoch, ECEF position) waiting for a u-blox counterpart
    pending_solutions: VecDeque<(Epoch, (f64, f64, f64))>,

    /// u-blox solutions waiting for our counterpart
    pending_fixes: VecDeque<UbxFix>,
}

impl App {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn next_tab(&mut self) {
        self.tab = (self.tab + 1) % TABS.len();
    }

    pub fn previous_tab(&mut self) {
        self.tab = (self.tab + TABS.len() - 1) % TABS.len();
    }

    pub fn on_key_press(&mut self, c: char) {
        match c {
            'q' | 'Q' => self.should_quit = true,
            'c' | 'C' => self.errors.clear(),
            '1'..='9' => {
                let tab = c as usize - '1' as usize;
                if tab < TABS.len() {
                    self.tab = tab;
                }
            },
            _ => {},
        }
    }

    pub fn on_proposal(&mut self, candidates: &[Candidate]) {
        self.tracked = candidates.iter().map(|cd| cd.sv).collect();
        self.tracked.sort();
        self.tracked.dedup();
    }

    pub fn on_ephemeris(&mut self, sv: SV) {
        if !self.ephemerides.contains(&sv) {
            self.ephemerides.push(sv);
            self.ephemerides.sort();
        }
    }

    pub fn on_solver_failure(&mut self, error: String) {
        self.solver_failures += 1;
        self.last_failure = Some(error);
    }

    pub fn on_solution(&mut self, pvt: &PVTSolution) {
        self.sky = pvt
            .sv
            .iter()
            .map(|contrib| SkySV {
                sv: contrib.sv,
                elevation_deg: contrib.elevation_deg,
                azimuth_deg: contrib.azimuth_deg,
            })
            .collect();

        self.solution = Some(Solution {
            epoch: pvt.epoch,
            lat_long_alt_deg_deg_m: pvt.lat_long_alt_deg_deg_m,
            clock_offset_s: pvt.clock_offset_s,
            gdop: pvt.gdop,
            num_sv: pvt.sv.len(),
        });

        let position = (pvt.epoch, pvt.pos_m);

        let matching = self
            .pending_fixes
            .iter()
            .position(|fix| Self::matches(fix.epoch, pvt.epoch));

        match matching {
            Some(index) => {
                let fix = self.pending_fixes[index];
                // older fixes will never be matched
                self.pending_fixes.drain(..=index);
                self.push_error(position, &fix);
            },
            None => Self::push_bounded(&mut self.pending_solutions, position),
        }
    }

    pub fn on_ublox_fix(&mut self, fix: UbxFix) {
        self.ublox = Some(fix);

        let matching = self
            .pending_solutions
            .iter()
            .position(|(epoch, _)| Self::matches(*epoch, fix.epoch));

        match matching {
            Some(index) => {
                let position = self.pending_solutions[index];
                self.pending_solutions.drain(..=index);
                self.push_error(position, &fix);
            },
            None => Self::push_bounded(&mut self.pending_fixes, fix),
        }
    }

    /// Latest error sample
    pub fn latest_error(&self) -> Option<&ErrorSample> {
        self.errors.back()
    }

    /// Statistics on (east, north, up, horizontal, 3D) errors
    pub fn statistics(&self) -> [Statistics; 5] {
        [
            Statistics::new(self.errors.iter().map(|e| e.east_m)),
            Statistics::new(self.errors.iter().map(|e| e.north_m)),
            Statistics::new(self.errors.iter().map(|e| e.up_m)),
            Statistics::new(self.errors.iter().map(|e| e.horizontal_m())),
            Statistics::new(self.errors.iter().map(|e| e.norm_m())),
        ]
    }

    fn matches(lhs: Epoch, rhs: Epoch) -> bool {
        (lhs - rhs).to_seconds().abs() < MATCHING_TOLERANCE_S
    }

    fn push_bounded<T>(queue: &mut VecDeque<T>, item: T) {
        if queue.len() == PENDING_CAPACITY {
            queue.pop_front();
        }
        queue.push_back(item);
    }

    fn push_error(&mut self, (epoch, ecef_m): (Epoch, (f64, f64, f64)), fix: &UbxFix) {
        let (lat_deg, long_deg, alt_m) = fix.lat_long_alt_deg_deg_m;
        let reference = geodetic_to_ecef(lat_deg, long_deg, alt_m);

        let (east_m, north_m, up_m) = ecef_to_enu(
            (
                ecef_m.0 - reference.0,
                ecef_m.1 - reference.1,
                ecef_m.2 - reference.2,
            ),
            lat_deg,
            long_deg,
        );

        let sample = ErrorSample {
            epoch,
            east_m,
            north_m,
            up_m,
        };

        debug!(
            "{} - error vs u-blox: E={:.3}m N={:.3}m U={:.3}m (3D={:.3}m)",
            epoch,
            east_m,
            north_m,
            up_m,
            sample.norm_m()
        );

        if self.errors.len() == ERROR_HISTORY {
            self.errors.pop_front();
        }

        self.errors.push_back(sample);
    }
}

/// WGS84 geodetic coordinates to ECEF (meters)
pub fn geodetic_to_ecef(lat_deg: f64, long_deg: f64, alt_m: f64) -> (f64, f64, f64) {
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let (sin_long, cos_long) = long_deg.to_radians().sin_cos();

    let n = WGS84_A_M / (1.0 - WGS84_E2 * sin_lat.powi(2)).sqrt();

    (
        (n + alt_m) * cos_lat * cos_long,
        (n + alt_m) * cos_lat * sin_long,
        (n * (1.0 - WGS84_E2) + alt_m) * sin_lat,
    )
}

/// Rotates an ECEF vector into the local (East, North, Up) frame
pub fn ecef_to_enu(d: (f64, f64, f64), lat_deg: f64, long_deg: f64) -> (f64, f64, f64) {
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let (sin_long, cos_long) = long_deg.to_radians().sin_cos();

    (
        -sin_long * d.0 + cos_long * d.1,
        -sin_lat * cos_long * d.0 - sin_lat * sin_long * d.1 + cos_lat * d.2,
        cos_lat * cos_long * d.0 + cos_lat * sin_long * d.1 + sin_lat * d.2,
    )
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn enu_of_vertical_offset() {
        let (lat, long) = (48.85, 2.35);
        let a = geodetic_to_ecef(lat, long, 100.0);
        let b = geodetic_to_ecef(lat, long, 110.0);
        let (e, n, u) = ecef_to_enu((b.0 - a.0, b.1 - a.1, b.2 - a.2), lat, long);
        assert!(e.abs() < 1e-6 && n.abs() < 1e-6);
        assert!((u - 10.0).abs() < 1e-6);
    }

    #[test]
    fn enu_of_northward_offset() {
        let (lat, long) = (48.85, 2.35);
        let a = geodetic_to_ecef(lat, long, 0.0);
        // ~111m to the north
        let b = geodetic_to_ecef(lat + 0.001, long, 0.0);
        let (e, n, u) = ecef_to_enu((b.0 - a.0, b.1 - a.1, b.2 - a.2), lat, long);
        assert!(e.abs() < 1e-3);
        assert!((n - 111.2).abs() < 0.5, "north={}", n);
        assert!(u.abs() < 0.01, "up={}", u);
    }
}
