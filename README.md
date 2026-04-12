RT-NAVI
=======

[![rust](https://github.com/nav-solutions/rt-navi/actions/workflows/rust.yml/badge.svg)](https://github.com/nav-solutions/rt-navi/actions/workflows/rust.yml)
[![crates.io](https://img.shields.io/crates/v/rt-navi.svg)](https://crates.io/crates/rt-navi)
[![crates.io](https://img.shields.io/crates/d/rt-navi.svg)](https://crates.io/crates/rt-navi)

[![MRSV](https://img.shields.io/badge/MSRV-1.87.0-orange?style=for-the-badge)](https://github.com/rust-lang/rust/releases/tag/1.87.0)
[![License](https://img.shields.io/badge/license-MPL_2.0-orange?style=for-the-badge&logo=mozilla)](https://github.com/nav-solutions/binex/blob/main/LICENSE)

`rt-navi` is a proof-of-concept that real-time application of our
[P.V.T solver](https://github.com/nav-solutions/gnss-rtk) is possible and gives correct results.
To do that, we use a U-Blox GNSS receiver that we operate in "raw/manual" mode and serves mostly as a measurement system
that we feed to the solver. The solver resolves does all the work and we eventually compare the manual performance to the
firmware. We use U-Blox receivers because they are well documented, well supported and fully capable,
that many not apply to other manufacturers.

`rt-navi` is not particularly tied to the receiver, if support for other ever become feasible,
we may give it a try.

`rt-navi` expects a single serial interface and currently does operate with a single receiver.

Licensing
=========

This application is part of the [Nav-solutions framework](https://github.com/nav-solutions) and
is licensed under [Mozilla V2 Public](https://www.mozilla.org/en-US/MPL/2.0) license.

PPP / RTK
=========

`rt-navi` deploys PPP navigation (direct/absolute) by default. A `RTK` proof of concept will be developed in near future.

The PPP navigation mode is compatible with any U-Blox supporting the RAW messaging. RTK is feasible starting from F9P serie.

Getting started
===============

Install the latest release from the official portal:

```bash
cargo install rt-navi
```

Build from source
=================

Download our latest application and build it manually.
`rt-navi` can then be cross-compiled but it requires the `std` library.

```bash
git clone https://github.com/nav-solutions/rt-navi
cargo build -r
```

`rt-navi` cannot be compiled with `--all-features` (currently).  
We use features to select the U-Blox protocol revision, and you can only select one at a time.
The default UBX protocol to be compiled is `v23`.

In this example, we switch to more recent protocol:

```bash
cargo build --no-default-features --ubx31
```

List of supported revisions:

- V14
- V23
- V27
- V31

Deployment
==========

Use `-p,--port` to specify the serial interface to the U-Blox. 

`rt-navi` uses the `$RUST_LOG` environment variable to define its logging behavior. Use `trace` to unlock all traces.

```bash
RUST_LOG=debug rt-navi -p /dev/ttyACM0

[2025-05-11T09:31:21Z INFO  anise::almanac] Loading bytes as DAF/SPK
[2025-05-11T09:31:21Z DEBUG rt_navi] deployed with User {
        profile: Some(
            Pedestrian,
        ),
        clock_sigma_s: 0.001,
    } 

[...]
[2025-05-11T09:31:21Z DEBUG rt_navi] deployed with Config {
        timescale: GPST,
        method: SPP,
        user: User {
            profile: None,
            clock_sigma_s: 0.001,
        },

[...]
[2025-05-11T09:31:21Z INFO  rt_navi] solver deployed
[2025-05-11T09:31:21Z DEBUG rt_navi] deploying ublox..
[2025-05-11T09:31:21Z DEBUG rt_navi::ublox] UBX-RXM-RAWX
[2025-05-11T09:31:21Z DEBUG rt_navi::ublox] UBX-NAV-PVT
[2025-05-11T09:31:21Z DEBUG rt_navi::ublox] UBX-RXM-SFRBX
[2025-05-11T09:31:21Z DEBUG rt_navi::ublox] UBX-RXM-RATE
[2025-05-11T09:31:21Z DEBUG rt_navi::ublox] UBX-MON-VER
[2025-05-11T09:31:21Z DEBUG rt_navi::ublox] ublox: hw-version: 00080000, sw-version: EXT CORE 3.01 (111141) , extensions: ["ROM BASE 2.01 (75331)", "FWVER=TIM 1.10", "PROTVER=22.00", "MOD=NEO-M8T-0", "FIS=0xEF4015 (100111)", "GPS;GLO;GAL;BDS", "SBAS;IMES;QZSS"]
```

Soon the navigation messages gathering starts, and so does the measurement collection.  
When both align and everything becomes feasible, the solver naturally consumes all of this data and we obtain a P.V.T:

U-Blox specificity
==================

`rt-navi` currently requires a U-Blox receiver to operate. We offer several compilation options
to select the U-Blox protocol (`"protocol"` version being very important, because it actually
defines which receiver you can operate!):

- `ubx_proto23` v23 (Default, for M8 series)
- `ubx_proto14` v14
- `ubx_proto27` v27 (for F9 series)
- `ubx_proto31` v31 (for newer series)

P.V.T solutions
===============

TODO

Initial fix
===========

We offer a few options to specify initial `x`, `y` and `z` coordiates. This reduces the constraint
to initial fix and make it easier to obtain. We recommend using this only if you have a rather good idea.

```bash
rt-navi -p /dev/ttyACM0 --coords-ecef-km=1000.0,2000.0,3000.0
```

Ecosystem
=========

`rt-navi` uses the combination of several major crates to achieve its objectives

- [ANISE](https://github.com/nyx-space/anise)
- [Hifitime](https://github.com/nyx-space/hifitime)
- [Nyx-Space](https://github.com/nyx-space/nyx)
- [SP3](https://github.com/nav-solutions/sp3)
- [GNSS-RTK](https://github.com/nav-solutions/gnss-rtk)
- [UBlox](https://github.com/ublox-rs/ublox)
