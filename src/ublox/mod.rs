use crate::{Error, cli::SerialPortOpts, ephemeris::EphemerisBuffer};
use chrono::prelude::*;
use std::time::Duration as StdDuration;

mod device;
use device::{Device, NavPvt, PacketRef as UbxPacketRef};

use ublox::{
    GnssFixType, PositionLLA as UbxPosition, UbxPacketRequest, Velocity as UbxVelocity,
    cfg_val::CfgVal,
    packets::{
        cfg_msg::CfgMsgAllPortsBuilder,
        cfg_rate::{AlignmentToReferenceTime, CfgRate, CfgRateBuilder},
        cfg_val::{CfgLayerSet, CfgValSet, CfgValSetBuilder},
        mon_ver::MonVer,
        rxm_rawx::RxmRawx,
        rxm_sfrbx::{RxmSfrbx, RxmSfrbxInterpretation},
    },
};

use serialport::{
    DataBits as SerialDataBits, FlowControl as SerialFlowControl, Parity as SerialParity,
    StopBits as SerialStopBits,
};

use tokio::sync::mpsc::Sender;

use gnss_rtk::prelude::{
    Candidate, Carrier, Constellation, Duration, Epoch, Observation, SV, TimeScale,
};

use crate::kepler::SVKepler;

/// Converts the UBX signal identification (gnssId, sigId) into a [Carrier].
/// sigId is only reported by the latest generation of receivers (UBX >= 27), older
/// receivers leave it to zero, which is the L1/E1/B1 signal for all constellations.
fn gnss_rtk_carrier(constellation: Constellation, sig_id: u8) -> Result<Carrier, Error> {
    match (constellation, sig_id) {
        (Constellation::GPS, 0) => Ok(Carrier::L1),
        (Constellation::GPS, 3 | 4) => Ok(Carrier::L2),
        (Constellation::GPS, 6 | 7) => Ok(Carrier::L5),
        (Constellation::QZSS, 0 | 1) => Ok(Carrier::L1),
        (Constellation::QZSS, 4 | 5) => Ok(Carrier::L2),
        (Constellation::QZSS, 8 | 9) => Ok(Carrier::L5),
        (Constellation::Galileo, 0 | 1) => Ok(Carrier::L1),
        (Constellation::Galileo, 3 | 4) => Ok(Carrier::L5),
        (Constellation::Galileo, 5 | 6) => Ok(Carrier::E5b),
        (Constellation::BeiDou, 0 | 1) => Ok(Carrier::B1),
        (Constellation::SBAS, 0) => Ok(Carrier::L1),
        (_, sig_id) => Err(Error::NonSupportedSignal(sig_id)),
    }
}

pub enum Message {
    /// Kepler update
    Kepler(SVKepler),

    /// Proposal
    Proposal(Vec<Candidate>),

    /// Navigation solution resolved by the u-blox firmware
    UbxFix(UbxFix),
}

/// Navigation solution resolved by the u-blox firmware (UBX-NAV-PVT)
#[derive(Debug, Copy, Clone)]
pub struct UbxFix {
    /// Navigation [Epoch] (in [TimeScale::GPST])
    pub epoch: Epoch,

    /// Latitude, longitude (degrees) and height above WGS84 ellipsoid (meters)
    pub lat_long_alt_deg_deg_m: (f64, f64, f64),

    /// Horizontal and vertical accuracy estimates (meters)
    pub h_v_accuracy_m: (f64, f64),

    /// Number of satellites used by the firmware
    pub num_sv: u8,
}

pub struct Ublox {
    /// TX port
    tx: Sender<Message>,

    /// Decoding [Device]
    device: Device,
}

fn gnss_rtk_id(gnss_id: u8) -> Result<Constellation, Error> {
    match gnss_id {
        0 => Ok(Constellation::GPS),
        1 => Ok(Constellation::SBAS),
        2 => Ok(Constellation::Galileo),
        3 => Ok(Constellation::BeiDou),
        5 => Ok(Constellation::QZSS),
        6 => Ok(Constellation::Glonass),
        id => Err(Error::NonSupportedGnss(id)),
    }
}

impl Ublox {
    /// Builds new [Ublox] device
    pub fn new(opts: SerialPortOpts, tx: Sender<Message>) -> Self {
        let port = serialport::new(&opts.port_name, opts.port_baud)
            .stop_bits(SerialStopBits::One)
            .data_bits(SerialDataBits::Eight)
            .timeout(StdDuration::from_millis(10))
            .parity(SerialParity::Even)
            .flow_control(SerialFlowControl::None)
            .open()
            .unwrap_or_else(|e| {
                panic!("Failed to open port {}: {}", opts.port_name, e);
            });

        Self {
            tx,
            device: Device::new(port),
        }
    }

    /// Initialize hardware device
    pub fn init(&mut self, sampling_period_nanos: u64) {
        // activate GPS + QZSS + Galileo
        let mut cfg_data = Vec::<CfgVal>::new();

        cfg_data.push(CfgVal::SignalGpsEna(true));
        cfg_data.push(CfgVal::SignalQzssEna(true));

        cfg_data.push(CfgVal::SignalGpsL1caEna(true));
        cfg_data.push(CfgVal::SignalGpsL2cEna(true));
        cfg_data.push(CfgVal::UndocumentedL5Enable(true));

        cfg_data.push(CfgVal::SignalGloEna(false));
        cfg_data.push(CfgVal::SignalGloL1Ena(false));
        cfg_data.push(CfgVal::SignalGLoL2Ena(false));

        cfg_data.push(CfgVal::SignalGalEna(true));
        cfg_data.push(CfgVal::SignalGalE1Ena(true));
        cfg_data.push(CfgVal::SignalGalE5bEna(true));

        debug!("UBX-CFG-VALSET");

        // into_packet_vec() requires ublox's "alloc" feature
        let mut cfg_valset = Vec::<u8>::new();

        CfgValSetBuilder {
            version: 0,
            layers: CfgLayerSet::RAM,
            reserved1: 0,
            cfg_data: &cfg_data,
        }
        .extend_to(&mut cfg_valset);

        self.device
            .write_all(&cfg_valset)
            .unwrap_or_else(|e| panic!("Failed to configure signals: {}", e));

        self.device.wait_for_ack::<CfgValSet>().unwrap_or_else(|e| {
            panic!("Failed to configure signals: {}", e);
        });

        debug!("UBX-RXM-RAWX");

        self.device
            .write_all(
                &CfgMsgAllPortsBuilder::set_rate_for::<RxmRawx>([1, 1, 1, 1, 1, 1])
                    .into_packet_bytes(),
            )
            .unwrap_or_else(|e| panic!("Failed to activate RxmRawx msg: {}", e));

        debug!("UBX-NAV-PVT");

        self.device
            .write_all(
                &CfgMsgAllPortsBuilder::set_rate_for::<NavPvt>([1, 1, 1, 1, 1, 1])
                    .into_packet_bytes(),
            )
            .unwrap_or_else(|e| panic!("Failed to activate NavPvt msg: {}", e));

        debug!("UBX-RXM-SFRBX");

        self.device
            .write_all(
                &CfgMsgAllPortsBuilder::set_rate_for::<RxmSfrbx>([1, 1, 1, 1, 1, 1])
                    .into_packet_bytes(),
            )
            .unwrap_or_else(|e| panic!("Failed to activate RxmSfrbx msg: {}", e));

        debug!("UBX-RXM-RATE");

        let measure_rate_ms = (sampling_period_nanos / 1_000_000) as u16;
        let time_ref = AlignmentToReferenceTime::Gps;

        self.device
            .write_all(
                &CfgRateBuilder {
                    measure_rate_ms,
                    nav_rate: 10,
                    time_ref,
                }
                .into_packet_bytes(),
            )
            .unwrap_or_else(|e| panic!("Failed to set measurement rate: {}", e));

        self.device.wait_for_ack::<CfgRate>().unwrap_or_else(|e| {
            panic!("Failed to set measurement rate: {}", e);
        });

        debug!("UBX-MON-VER");

        self.device
            .write_all(&UbxPacketRequest::request_for::<MonVer>().into_packet_bytes())
            .unwrap_or_else(|e| panic!("Failed to request UBX-MON-VER: {}", e));

        let _ = self.device.on_data_available(|packet| match packet {
            UbxPacketRef::MonVer(monver) => {
                debug!(
                    "ublox: hw-version: {}, sw-version: {} , extensions: {:?}",
                    monver.hardware_version(),
                    monver.software_version(),
                    monver.extension().collect::<Vec<&str>>(),
                );
            },
            _ => {},
        });

        debug!("ublox initialized!");
    }

    /// Main tasklet
    pub async fn tasklet(&mut self) {
        let mut latest_t = Option::<Epoch>::None;
        let mut eph_buffer = EphemerisBuffer::new();
        let mut candidates = Vec::<Candidate>::with_capacity(8);
        let mut fixes = Vec::<UbxFix>::with_capacity(2);

        // latest keplerian state we published, for each satellite
        let mut published = Vec::<SVKepler>::with_capacity(16);

        loop {
            match self.device.on_data_available(|packet| match packet {
                UbxPacketRef::MonVer(packet) => {
                    info!(
                        "SW version: {} HW version: {}; Extensions: {:?}",
                        packet.software_version(),
                        packet.hardware_version(),
                        packet.extension().collect::<Vec<&str>>()
                    );
                },

                UbxPacketRef::RxmRawx(rawx) => {
                    let week = rawx.week() as u32;
                    let nanos = (rawx.rcv_tow() * 1.0E9).round() as u64;
                    let t_gpst = Epoch::from_time_of_week(week, nanos, TimeScale::GPST);

                    latest_t = Some(t_gpst);

                    candidates.clear();
                    debug!("{} new measurements", t_gpst);

                    for meas in rawx.measurements() {
                        let gnss_id = meas.gnss_id();

                        let constell = match gnss_rtk_id(gnss_id) {
                            Ok(constell) => constell,
                            Err(e) => {
                                error!("non supported constellation: {}", e);
                                continue;
                            },
                        };

                        // sigId is located in the "reserved2" byte of RXM-RAWX
                        let carrier = match gnss_rtk_carrier(constell, meas.reserved2()) {
                            Ok(carrier) => carrier,
                            Err(e) => {
                                trace!("{}: {}", constell, e);
                                continue;
                            },
                        };

                        let sv = SV::new(constell, meas.sv_id());

                        if let Some(candidate) = candidates.iter_mut().find(|cd| cd.sv == sv) {
                            candidate.set_pseudo_range_m(carrier, meas.pr_mes());

                            // In cycles !
                            // candidate.set_ambiguous_phase_range_m(carrier, meas.cp_mes());
                        } else {
                            let observation =
                                Observation::pseudo_range(carrier, meas.pr_mes(), None);

                            // In cycles !
                            //         .with_ambiguous_phase_range_m(meas.cp_mes());

                            let cd = Candidate::new(sv, t_gpst, vec![observation]);
                            candidates.push(cd);
                        }
                    }
                },

                UbxPacketRef::NavPvt(sol) => {
                    let has_time = sol.fix_type() == GnssFixType::Fix3D
                        || sol.fix_type() == GnssFixType::GPSPlusDeadReckoning
                        || sol.fix_type() == GnssFixType::TimeOnlyFix;

                    let has_posvel = sol.fix_type() == GnssFixType::Fix3D
                        || sol.fix_type() == GnssFixType::GPSPlusDeadReckoning;

                    if has_posvel {
                        let pos: UbxPosition = (&sol).into();
                        let vel: UbxVelocity = (&sol).into();

                        // NAV-PVT does not carry the GPS week: use the one of the
                        // latest measurements, then unwrap around the week rollover.
                        if let Some(now) = latest_t {
                            let (week, _) = now.to_time_of_week();
                            let nanos = sol.itow() as u64 * 1_000_000;

                            let mut epoch = Epoch::from_time_of_week(week, nanos, TimeScale::GPST);
                            let dt_s = (epoch - now).to_seconds();

                            if dt_s > 302_400.0 {
                                epoch -= Duration::from_days(7.0);
                            } else if dt_s < -302_400.0 {
                                epoch += Duration::from_days(7.0);
                            }

                            fixes.push(UbxFix {
                                epoch,
                                lat_long_alt_deg_deg_m: (
                                    sol.latitude(),
                                    sol.longitude(),
                                    sol.height_above_ellipsoid(),
                                ),
                                h_v_accuracy_m: (
                                    sol.horizontal_accuracy(),
                                    sol.vertical_accuracy(),
                                ),
                                num_sv: sol.num_satellites(),
                            });
                        }

                        info!(
                            "ublox lat={:.6}° long={:.6}° alt={:.3}m",
                            pos.lat, pos.lon, pos.alt
                        );

                        info!("ublox vel={:.2}m/s heading={:.2}°", vel.speed, vel.heading);
                    }

                    if has_time {
                        let time: DateTime<Utc> = (&sol)
                            .try_into()
                            .expect("Could not parse NAV-PVT time field to UTC");

                        info!("ublox absolute time: {}", time);
                    }
                },

                UbxPacketRef::RxmSfrbx(sfrbx) => {
                    match gnss_rtk_id(sfrbx.gnss_id()) {
                        Ok(constellation) => {
                            let sv = SV::new(constellation, sfrbx.sv_id());
                            match constellation {
                                Constellation::GPS | Constellation::QZSS => {
                                    // // DEBUG
                                    // for (index, dword) in sfrbx.dwrd().enumerate() {
                                    //     debug!(
                                    //         "UBX-SFRBX ({}) - dword #{} value=0x{:08x}",
                                    //         sv, index, dword,
                                    //     );
                                    // }
                                    // debug!("\n");
                                    if let Some(interpretation) = sfrbx.interpret() {
                                        match interpretation {
                                            RxmSfrbxInterpretation::GpsQzssLnavSubf(subf) => {
                                                debug!("UBX-SFRBX ({}) - {:?}", sv, subf);
                                                eph_buffer.update_gps_qzss_subframe(sv, subf);
                                            },
                                        }
                                    }
                                },
                                Constellation::Glonass => {
                                    let _freq_id = sfrbx.freq_id();
                                },
                                _ => {},
                            }
                        },
                        Err(_) => {
                            // error!("Non supported constellation: #{}", sfrbx.gnss_id());
                        },
                    }
                },

                UbxPacketRef::InfTest(msg) => {
                    trace!("{:?}", msg);
                },

                UbxPacketRef::InfWarning(msg) => {
                    warn!("{:?}", msg);
                },

                UbxPacketRef::InfDebug(msg) => {
                    debug!("{:?}", msg);
                },

                UbxPacketRef::InfNotice(msg) => {
                    info!("{:?}", msg);
                },

                _ => {
                    trace!("unhandled message {:?}", packet);
                },
            }) {
                Ok(_) => {},
                Err(e) => {
                    error!("ublox error: {}", e);
                },
            }

            if candidates.len() > 0 {
                match self.tx.send(Message::Proposal(candidates.clone())).await {
                    Ok(_) => {},
                    Err(e) => {
                        error!("Failed to propose new candidates: {}", e);
                    },
                }

                candidates.clear();
            }

            for fix in fixes.drain(..) {
                if let Err(e) = self.tx.send(Message::UbxFix(fix)).await {
                    error!("Failed to forward u-blox solution: {}", e);
                }
            }

            // week counter unwrapping requires a time reference
            let Some(now) = latest_t else {
                continue;
            };

            // only publish new (or updated) keplerian states
            let updates = eph_buffer
                .resolved_keplerian_states(now)
                .filter(|kepler| !published.contains(kepler))
                .collect::<Vec<_>>();

            for keplerian in updates {
                let sv = keplerian.sv;

                match self.tx.send(Message::Kepler(keplerian)).await {
                    Ok(_) => {
                        published.retain(|k| k.sv != sv);
                        published.push(keplerian);
                    },
                    Err(e) => {
                        error!("Failed to update {} keplerian state: {}", sv, e);
                    },
                }
            }
        }
    }
}
