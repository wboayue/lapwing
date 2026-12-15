use std::time::{Duration, Instant};

use assert2::{assert, check};
use lapwing_link::{
    Control, Downlink, MAX_FRAME_LEN, Message, RecvMessage, SendMessage, Uplink,
};

use super::*;

fn udp(bind: &str, peer: &str) -> LinkAddr {
    LinkAddr::Udp {
        bind: bind.to_owned(),
        peer: peer.to_owned(),
    }
}

fn serial(path: &str, baud: u32) -> LinkAddr {
    LinkAddr::Serial {
        path: path.to_owned(),
        baud,
    }
}

#[test]
fn parses_udp_and_serial_addresses() {
    // (argument, parsed)
    let cases = [
        (
            "udp:127.0.0.1:14561,127.0.0.1:14560",
            udp("127.0.0.1:14561", "127.0.0.1:14560"),
        ),
        (
            "udp: 0.0.0.0:14561 , 192.168.1.5:14560 ",
            udp("0.0.0.0:14561", "192.168.1.5:14560"),
        ),
        ("udp:localhost:1,[::1]:2", udp("localhost:1", "[::1]:2")),
        (
            "serial:/dev/ttyACM0:921600",
            serial("/dev/ttyACM0", 921_600),
        ),
        (
            "serial:/dev/tty.usbmodem14101:115200",
            serial("/dev/tty.usbmodem14101", 115_200),
        ),
        ("serial:COM3:57600", serial("COM3", 57_600)),
        // The baud rate follows the last colon.
        ("serial:/dev/a:b:9600", serial("/dev/a:b", 9_600)),
    ];
    for (arg, parsed) in cases {
        check!(arg.parse::<LinkAddr>() == Ok(parsed), "{arg:?}");
    }
}

#[test]
fn rejects_malformed_addresses_with_why() {
    // (argument, error)
    let cases = [
        ("", LinkAddrError::Scheme(String::new())),
        (
            "127.0.0.1:14560",
            LinkAddrError::Scheme("127.0.0.1:14560".into()),
        ),
        ("tcp:1,2", LinkAddrError::Scheme("tcp:1,2".into())),
        ("UDP:1,2", LinkAddrError::Scheme("UDP:1,2".into())),
        ("udp:", LinkAddrError::Udp("udp:".into())),
        (
            "udp:127.0.0.1:1",
            LinkAddrError::Udp("udp:127.0.0.1:1".into()),
        ),
        (
            "udp:,127.0.0.1:1",
            LinkAddrError::Udp("udp:,127.0.0.1:1".into()),
        ),
        (
            "udp:127.0.0.1:1, ",
            LinkAddrError::Udp("udp:127.0.0.1:1, ".into()),
        ),
        ("serial:", LinkAddrError::Serial("serial:".into())),
        (
            "serial:/dev/ttyACM0",
            LinkAddrError::Serial("serial:/dev/ttyACM0".into()),
        ),
        (":921600", LinkAddrError::Scheme(":921600".into())),
        (
            "serial::921600",
            LinkAddrError::Serial("serial::921600".into()),
        ),
        ("serial:/dev/ttyACM0:", LinkAddrError::Baud(String::new())),
        (
            "serial:/dev/ttyACM0:fast",
            LinkAddrError::Baud("fast".into()),
        ),
        ("serial:/dev/ttyACM0:-1", LinkAddrError::Baud("-1".into())),
        (
            "serial:/dev/ttyACM0:9600.5",
            LinkAddrError::Baud("9600.5".into()),
        ),
        (
            "serial:/dev/ttyACM0:99999999999",
            LinkAddrError::Baud("99999999999".into()),
        ),
    ];
    for (arg, error) in cases {
        check!(arg.parse::<LinkAddr>() == Err(error), "{arg:?}");
    }
}

#[test]
fn errors_say_what_was_expected() {
    check!(
        LinkAddrError::Scheme("x".into()).to_string()
            == r#"expected udp:<bind>,<peer> or serial:<path>:<baud>, got "x""#
    );
    check!(
        LinkAddrError::Udp("udp:".into()).to_string()
            == r#"expected udp:<bind>,<peer>, got "udp:""#
    );
    check!(
        LinkAddrError::Serial("serial:".into()).to_string()
            == r#"expected serial:<path>:<baud>, got "serial:""#
    );
    check!(LinkAddrError::Baud("x".into()).to_string() == r#"baud rate "x" is not a whole number"#);
}

#[test]
fn displays_as_it_parses() {
    for addr in [
        udp("127.0.0.1:1", "127.0.0.1:2"),
        serial("/dev/ttyACM0", 921_600),
    ] {
        check!(addr.to_string().parse::<LinkAddr>() == Ok(addr.clone()));
    }
}

/// Polls `rx` for a message until one arrives or 5 s pass.
fn receive<M: Message>(rx: &mut impl LinkRx<Error = io::Error>) -> Option<M> {
    let mut buf = [0u8; MAX_FRAME_LEN];
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(5) {
        if let Ok(Some(msg)) = rx.recv_message::<M>(&mut buf) {
            return Some(msg);
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    None
}

#[test]
fn udp_address_opens_a_udp_link() {
    // Two free ports: the flight controller's and the bridge's.
    let free_port = || {
        let socket = std::net::UdpSocket::bind("127.0.0.1:0").expect("bound");
        socket.local_addr().expect("address")
    };
    let (fc_addr, bridge_addr) = (free_port(), free_port());
    let addr: LinkAddr = format!("udp:{bridge_addr},{fc_addr}")
        .parse()
        .expect("parses");
    let (mut rx, mut tx) = addr.open().expect("opens");
    let (mut fc_rx, mut fc_tx) = UdpLink::bind(fc_addr, bridge_addr)
        .expect("bound")
        .into_halves();
    let mut buf = [0u8; MAX_FRAME_LEN];

    tx.send_message(&Uplink::Control(Control::Arm(true)), &mut buf)
        .expect("sent");
    check!(receive::<Uplink>(&mut fc_rx) == Some(Uplink::Control(Control::Arm(true))));

    let status = Downlink::Status("over udp".try_into().unwrap());
    fc_tx.send_message(&status, &mut buf).expect("sent");
    check!(receive::<Downlink>(&mut rx) == Some(status));
}

#[cfg(unix)]
#[test]
fn serial_address_opens_a_serial_link() {
    use std::io::{Read, Write};

    use serialport::{SerialPort, TTYPort};

    // The flight controller on a pseudo-terminal's main end; the bridge opens the other by path.
    let (mut fc, other) = TTYPort::pair().expect("pseudo-terminal pair");
    fc.set_timeout(Duration::from_millis(50))
        .expect("timeout set");
    let path = other.name().expect("named end");
    // macOS can't set a pseudo-terminal's speed (`ENOTTY`); `serialport` leaves it alone at 0.
    let baud = if cfg!(target_os = "macos") {
        0
    } else {
        921_600
    };
    let addr: LinkAddr = format!("serial:{path}:{baud}").parse().expect("parses");
    let (mut rx, mut tx) = addr.open().expect("opens");
    let mut buf = [0u8; MAX_FRAME_LEN];

    let status = Downlink::Status("over serial".try_into().unwrap());
    let len = status.encode(&mut buf).expect("encoded");
    fc.write_all(&buf[..len]).expect("written");
    check!(receive::<Downlink>(&mut rx) == Some(status));

    tx.send_message(&Uplink::Control(Control::Arm(true)), &mut buf)
        .expect("sent");
    let mut written = Vec::new();
    let mut chunk = [0u8; 64];
    let start = Instant::now();
    while !written.ends_with(&[0]) && start.elapsed() < Duration::from_secs(5) {
        if let Ok(n) = fc.read(&mut chunk) {
            written.extend_from_slice(&chunk[..n]);
        }
    }
    assert!(written.ends_with(&[0]));
    check!(Uplink::decode(&mut written) == Ok(Uplink::Control(Control::Arm(true))));
}

#[test]
fn opening_a_missing_serial_port_fails() {
    check!(
        serial("/dev/lapwing-no-such-port", 921_600)
            .open()
            .is_err()
    );
}
