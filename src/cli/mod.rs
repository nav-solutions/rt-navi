// use std::{
//    path::{Path, PathBuf},
//    str::FromStr,
// };

mod ubx;
pub use ubx::CommandBuilder as UbxCommandBuilder;

use clap::{Arg, ArgAction, ArgMatches, ColorChoice, Command, value_parser};

use gnss_rtk::prelude::Method;

pub struct SerialPortOpts {
    pub port_name: String,
    pub port_baud: u32,
}

pub struct Cli {
    /// Arguments passed by user
    pub matches: ArgMatches,
}

impl Cli {
    /// Build new command line interface
    pub fn new() -> Self {
        let ubx_cmd = UbxCommandBuilder::new();

        Self {
            matches: {
                Command::new("rt-navi")
                    .author("Guillaume W. Bres, <guillaume.bressaix@gmail.com>")
                    .version(env!("CARGO_PKG_VERSION"))
                    .about("High precision Navigation, in real time")
                    .arg_required_else_help(true)
                    .color(ColorChoice::Always)
                    .next_help_heading("GNSS Receiver (Hardware)")
                    .subcommand(ubx_cmd)
                    .arg(
                        Arg::new("port")
                            .short('p')
                            .long("port")
                            .required(true)
                            .value_parser(value_parser!(String))
                            .long_help("Define serial port (ex: /dev/ttyACM0 on Linux)"),
                    )
                    .arg(
                        Arg::new("baud")
                            .long("baud")
                            .short('b')
                            .required(false)
                            .value_parser(value_parser!(u32))
                            .default_value("9600")
                            .long_help("Serial port baud rate"),
                    )
                    .next_help_heading("Navigation")
                    .arg(
                        Arg::new("spp")
                            .action(ArgAction::SetTrue)
                            .long_help("Reduce L1 signal modulation only."),
                    )
                    .arg(
                        Arg::new("cpp")
                            .action(ArgAction::SetTrue)
                            .long_help("Reduce to L1/L2 or L1/L5 signal modulations."),
                    )
                    .next_help_heading("User Interface")
                    .arg(
                        Arg::new("headless")
                            .long("headless")
                            .action(ArgAction::SetTrue)
                            .long_help(
                                "Disable the terminal user interface.
Logs are then simply printed to stdout (see RUST_LOG).",
                            ),
                    )
                    .get_matches()
            },
        }
    }

    /// True when the terminal user interface should not be deployed
    pub fn headless(&self) -> bool {
        self.matches.get_flag("headless")
    }

    pub fn navigation_method(&self) -> Method {
        if self.matches.get_flag("spp") {
            Method::SPP
        } else if self.matches.get_flag("cpp") {
            Method::CPP
        } else {
            Method::PPP
        }
    }

    pub fn serial_port_opts(&self) -> SerialPortOpts {
        SerialPortOpts {
            port_name: self.matches.get_one::<String>("port").unwrap().to_string(),
            port_baud: *self.matches.get_one::<u32>("baud").unwrap(),
        }
    }
}
