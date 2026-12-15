use assert2::{assert, check};
use clap::Parser;

use super::*;

fn parse(args: &[&str]) -> Result<Args, clap::Error> {
    Args::try_parse_from(std::iter::once("lapwing-pilot").chain(args.iter().copied()))
}

fn link_of(args: &[&str]) -> Result<LinkAddr, clap::Error> {
    parse(args).map(|args| args.link_addr())
}

#[test]
fn link_defaults_to_the_sitl_udp_pair() {
    let default = LinkAddr::Udp {
        bind: DEFAULT_BRIDGE_ADDR.to_owned(),
        peer: DEFAULT_FC_ADDR.to_owned(),
    };
    check!(link_of(&[]).ok() == Some(default));
    let named = LinkAddr::Udp {
        bind: "0.0.0.0:1".to_owned(),
        peer: "10.0.0.2:2".to_owned(),
    };
    check!(link_of(&["--link-bind", "0.0.0.0:1", "--link-peer", "10.0.0.2:2"]).ok() == Some(named));
}

#[test]
fn link_flag_names_either_transport() {
    let serial = LinkAddr::Serial {
        path: "/dev/ttyACM0".to_owned(),
        baud: 921_600,
    };
    check!(link_of(&["--link", "serial:/dev/ttyACM0:921600"]).ok() == Some(serial));
    let udp = LinkAddr::Udp {
        bind: "127.0.0.1:1".to_owned(),
        peer: "127.0.0.1:2".to_owned(),
    };
    check!(link_of(&["--link", "udp:127.0.0.1:1,127.0.0.1:2"]).ok() == Some(udp));
}

#[test]
fn link_flag_rejects_malformed_addresses_and_the_udp_flags() {
    let cases: [&[&str]; 4] = [
        &["--link", "serial:/dev/ttyACM0"],
        &["--link", "tcp:1,2"],
        &[
            "--link",
            "serial:/dev/ttyACM0:921600",
            "--link-bind",
            "0.0.0.0:1",
        ],
        &[
            "--link",
            "serial:/dev/ttyACM0:921600",
            "--link-peer",
            "10.0.0.2:2",
        ],
    ];
    for args in cases {
        assert!(link_of(args).is_err(), "{args:?}");
    }
}

#[test]
fn takes_the_bridges_flags_beside_its_own() {
    let args = parse(&[
        "--json",
        "--log",
        "f.log",
        "--gcs",
        "udpout:10.0.0.1:14550",
        "--vehicle-type",
        "tailsitter",
        "--no-metadata",
    ])
    .expect("parses");
    check!(args.json);
    check!(args.log == Some(PathBuf::from("f.log")));
    check!(args.bridge.gcs == "udpout:10.0.0.1:14550");
    check!(args.bridge.vehicle_type == lapwing_bridge::VehicleKind::Tailsitter);
    check!(args.bridge.no_metadata);
}
