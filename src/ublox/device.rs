use std::{
    io::{ErrorKind as IoErrorKind, Result as IoResult},
    time::{Duration, SystemTime},
};

use serialport::SerialPort;

use ublox::{Parser, UbxPacket, UbxPacketMeta};

// Since ublox v0.11, the parser and the packet definitions are protocol specific.
// We select one single UBX protocol at build time: when several of our `ubxXX`
// features are active (`default` always brings `ubx23`), the most recent one wins.

#[cfg(feature = "ubx31")]
pub use ublox::{
    packets::nav_pvt::proto31::NavPvt,
    proto31::{PacketRef, Proto31 as Protocol},
};

#[cfg(all(feature = "ubx27", not(feature = "ubx31")))]
pub use ublox::{
    packets::nav_pvt::proto27::NavPvt,
    proto27::{PacketRef, Proto27 as Protocol},
};

#[cfg(all(feature = "ubx23", not(any(feature = "ubx27", feature = "ubx31"))))]
pub use ublox::{
    packets::nav_pvt::proto23::NavPvt,
    proto23::{PacketRef, Proto23 as Protocol},
};

#[cfg(all(
    feature = "ubx14",
    not(any(feature = "ubx23", feature = "ubx27", feature = "ubx31"))
))]
pub use ublox::{
    packets::nav_pvt::proto14::NavPvt,
    proto14::{PacketRef, Proto14 as Protocol},
};

#[cfg(not(any(
    feature = "ubx14",
    feature = "ubx23",
    feature = "ubx27",
    feature = "ubx31"
)))]
compile_error!("select one UBX protocol: ubx14, ubx23, ubx27 or ubx31");

/// Unwraps the generic [UbxPacket] into the [PacketRef] of the selected protocol.
/// Our [Parser] is tied to [Protocol], so other variants can never be produced.
#[allow(unreachable_patterns)]
fn protocol_packet(packet: UbxPacket<'_>) -> Option<PacketRef<'_>> {
    match packet {
        #[cfg(feature = "ubx31")]
        UbxPacket::Proto31(packet) => Some(packet),

        #[cfg(all(feature = "ubx27", not(feature = "ubx31")))]
        UbxPacket::Proto27(packet) => Some(packet),

        #[cfg(all(feature = "ubx23", not(any(feature = "ubx27", feature = "ubx31"))))]
        UbxPacket::Proto23(packet) => Some(packet),

        #[cfg(all(
            feature = "ubx14",
            not(any(feature = "ubx23", feature = "ubx27", feature = "ubx31"))
        ))]
        UbxPacket::Proto14(packet) => Some(packet),

        _ => None,
    }
}

pub trait UbxPacketHandler {
    fn handle(&mut self, _packet: PacketRef<'_>) {}
}

/// Implement handler for simple callbacks / closures
impl<F: FnMut(PacketRef<'_>)> UbxPacketHandler for F {
    fn handle(&mut self, packet: PacketRef<'_>) {
        self(packet)
    }
}

pub struct Device {
    /// UBX [Parser], tied to the selected [Protocol]
    parser: Parser<Vec<u8>, Protocol>,

    /// [SerialPort]
    port: Box<dyn SerialPort>,
}

impl Device {
    /// Creates a new U-Blox [Device] parser
    pub fn new(port: Box<dyn SerialPort>) -> Device {
        let parser = Parser::<Vec<u8>, Protocol>::default();
        Device { port, parser }
    }

    // /// Configure u-Blox port
    // pub fn configure_port(
    //     &mut self,
    //     port_config: Option<UbxPortConfiguration>,
    // ) {
    //     if let Some(config) = port_config {

    //         println!("Configuring '{}' port ...", config.port_name.to_uppercase());

    //         self.write_all(
    //             &CfgPrtUartBuilder {
    //                 portid: config.port_id.unwrap(),
    //                 reserved0: 0,
    //                 tx_ready: 0,
    //                 mode: UartMode::new(config.data_bits, config.parity, config.stop_bits),
    //                 baud_rate: config.baud_rate,
    //                 in_proto_mask: config.in_proto_mask,
    //                 out_proto_mask: config.out_proto_mask,
    //                 flags: 0,
    //                 reserved5: 0,
    //             }
    //             .into_packet_bytes(),
    //         )
    //         .unwrap_or_else(|e| {
    //             panic!("U-Blox port configuration failed with: {}", e);
    //         });

    //         self.wait_for_ack::<CfgPrtUart>()
    //             .unwrap_or_else(|e| {
    //                 panic!("U-Blox port configuration failed with: {}", e);
    //             });
    //     }
    // }

    /// Writes all data to serial port
    pub fn write_all(&mut self, data: &[u8]) -> IoResult<()> {
        self.port.write_all(data)
    }

    pub fn on_data_available<F: FnMut(PacketRef<'_>)>(&mut self, mut callback: F) -> IoResult<()> {
        self.process(&mut callback)
    }

    ///
    pub fn process(&mut self, handler: &mut impl UbxPacketHandler) -> std::io::Result<()> {
        loop {
            const MAX_PAYLOAD_LEN: usize = 1240;
            let mut local_buf = [0; MAX_PAYLOAD_LEN];
            let nbytes = self.read_port(&mut local_buf)?;
            if nbytes == 0 {
                break;
            }

            // parser.consume_ubx adds the buffer to its internal buffer, and
            // returns an iterator-like object we can use to process the packets
            let mut it = self.parser.consume_ubx(&local_buf[..nbytes]);
            loop {
                match it.next() {
                    Some(Ok(packet)) => {
                        if let Some(packet) = protocol_packet(packet) {
                            handler.handle(packet);
                        }
                    },
                    Some(Err(e)) => {
                        eprintln!("Malformed packet, ignore it; cause {e}");
                    },
                    None => {
                        // debug!("Parsed all data in buffer ...");
                        break;
                    },
                }
            }
        }
        Ok(())
    }

    /// Wait for message Acknowledge
    pub fn wait_for_ack<T: UbxPacketMeta>(&mut self) -> IoResult<()> {
        let mut found_packet = false;
        let start = SystemTime::now();
        let timeout = Duration::from_secs(3);

        while !found_packet {
            self.on_data_available(|packet| {
                if let PacketRef::AckAck(ack) = packet {
                    if ack.is_ack_for::<T>() {
                        found_packet = true;
                    }
                }
            })?;

            if start.elapsed().unwrap().as_millis() > timeout.as_millis() {
                eprintln!("Did not receive ACK message for request");
                break;
            }
        }

        Ok(())
    }

    /// Reads the serial port, converting timeouts into "no data received"
    fn read_port(&mut self, output: &mut [u8]) -> std::io::Result<usize> {
        match self.port.read(output) {
            Ok(b) => Ok(b),
            Err(e) => {
                if e.kind() == IoErrorKind::TimedOut {
                    Ok(0)
                } else {
                    Err(e)
                }
            },
        }
    }
}
