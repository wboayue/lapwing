use std::vec;
use std::vec::Vec;

use approx::assert_relative_eq;
use assert2::check;

use super::*;

// u-blox's values, written out so a wrong one in the parser fails here.
const NAV_PVT: (u8, u8) = (0x01, 0x07);
const ACK_ACK: (u8, u8) = (0x05, 0x01);
const ACK_NAK: (u8, u8) = (0x05, 0x00);
const CFG_VALSET: (u8, u8) = (0x06, 0x8A);
const CFG_RATE_MEAS: u32 = 0x3021_0001;

/// A whole frame around `payload`, its checksum computed here, apart from the parser's.
fn frame((class, id): (u8, u8), payload: &[u8]) -> Vec<u8> {
    let length = u16::try_from(payload.len()).expect("payload fits a frame");
    let mut bytes = vec![0xB5, 0x62, class, id];
    bytes.extend_from_slice(&length.to_le_bytes());
    bytes.extend_from_slice(payload);
    let (mut ck_a, mut ck_b) = (0u8, 0u8);
    for &byte in &bytes[2..] {
        ck_a = ck_a.wrapping_add(byte);
        ck_b = ck_b.wrapping_add(ck_a);
    }
    bytes.extend_from_slice(&[ck_a, ck_b]);
    bytes
}

fn parse(bytes: &[u8]) -> (Vec<Frame>, ParserStats) {
    let mut parser = Parser::new();
    let frames = bytes.iter().filter_map(|&byte| parser.push(byte)).collect();
    (frames, parser.stats())
}

/// A NAV-PVT payload, field by field at the interface description's offsets.
#[derive(Clone, Copy)]
struct Pvt {
    itow_ms: u32,
    fix_type: u8,
    flags: u8,
    num_sv: u8,
    lon_1e7_deg: i32,
    lat_1e7_deg: i32,
    height_mm: i32,
    h_acc_mm: u32,
    v_acc_mm: u32,
    vel_ned_mmps: [i32; 3],
    s_acc_mmps: u32,
    flags3: u8,
}

/// A 3D fix over Zurich, climbing slowly while flying north-east.
const FIX_3D: Pvt = Pvt {
    itow_ms: 345_600_200,
    fix_type: 3,
    flags: 0b0000_0001,
    num_sv: 14,
    lon_1e7_deg: 85_455_940,
    lat_1e7_deg: 473_977_420,
    height_mm: 488_123,
    h_acc_mm: 950,
    v_acc_mm: 1_800,
    vel_ned_mmps: [1_250, 2_500, -300],
    s_acc_mmps: 400,
    flags3: 0,
};

impl Pvt {
    fn payload(&self) -> Vec<u8> {
        let mut payload = vec![0u8; 92];
        let mut put = |offset: usize, bytes: &[u8]| {
            payload[offset..offset + bytes.len()].copy_from_slice(bytes);
        };
        put(0, &self.itow_ms.to_le_bytes());
        put(20, &[self.fix_type, self.flags]);
        put(23, &[self.num_sv]);
        put(24, &self.lon_1e7_deg.to_le_bytes());
        put(28, &self.lat_1e7_deg.to_le_bytes());
        put(32, &self.height_mm.to_le_bytes());
        // hMSL, a different number, so reading it in place of height fails.
        put(36, &(self.height_mm - 47_000).to_le_bytes());
        put(40, &self.h_acc_mm.to_le_bytes());
        put(44, &self.v_acc_mm.to_le_bytes());
        put(48, &self.vel_ned_mmps[0].to_le_bytes());
        put(52, &self.vel_ned_mmps[1].to_le_bytes());
        put(56, &self.vel_ned_mmps[2].to_le_bytes());
        put(68, &self.s_acc_mmps.to_le_bytes());
        put(78, &[self.flags3]);
        payload
    }

    fn frame(&self) -> Vec<u8> {
        frame(NAV_PVT, &self.payload())
    }
}

fn only_nav_pvt(bytes: &[u8]) -> NavPvt {
    match parse(bytes).0.as_slice() {
        [Frame::NavPvt(pvt)] => *pvt,
        frames => panic!("expected one NAV-PVT, got {frames:?}"),
    }
}

#[test]
fn decodes_each_message() {
    let other = MessageId::new(0x01, 0x35);
    let rows: [(&str, Vec<u8>, Frame); 3] = [
        (
            "ack",
            frame(ACK_ACK, &[0x06, 0x8A]),
            Frame::Ack(MessageId::CFG_VALSET),
        ),
        (
            "nak",
            frame(ACK_NAK, &[0x06, 0x8A]),
            Frame::Nak(MessageId::CFG_VALSET),
        ),
        (
            "other",
            frame((0x01, 0x35), &[1, 2, 3]),
            Frame::Other(other),
        ),
    ];
    for (name, bytes, expected) in rows {
        let (frames, stats) = parse(&bytes);
        check!(frames == [expected], "{name}");
        check!(stats.frames == 1, "{name}");
    }
}

#[test]
fn decodes_nav_pvt_into_si_units() {
    let pvt = only_nav_pvt(&FIX_3D.frame());
    let sample = pvt.sample;

    check!(pvt.itow_ms == 345_600_200);
    check!(sample.fix == GnssFix::Fix3d);
    check!(sample.satellites == 14);
    assert_relative_eq!(sample.latitude_deg, 47.397_742, epsilon = 1e-9);
    assert_relative_eq!(sample.longitude_deg, 8.545_594, epsilon = 1e-9);
    assert_relative_eq!(sample.height_m, 488.123, epsilon = 1e-3);
    // velD −0.3 m/s: climbing, as NED has it.
    assert_relative_eq!(
        sample.velocity_ned_mps,
        Vec3::new(1.25, 2.5, -0.3),
        epsilon = 1e-6
    );
    assert_relative_eq!(sample.horizontal_accuracy_m, 0.95, epsilon = 1e-6);
    assert_relative_eq!(sample.vertical_accuracy_m, 1.8, epsilon = 1e-6);
    assert_relative_eq!(sample.speed_accuracy_mps, 0.4, epsilon = 1e-6);
    check!(sample.age == Duration::ZERO);
    check!(sample.is_usable());
}

#[test]
fn decodes_southern_and_western_coordinates() {
    let pvt = only_nav_pvt(
        &Pvt {
            lat_1e7_deg: -338_688_000,
            lon_1e7_deg: -1_512_093_000,
            height_mm: -12_500,
            ..FIX_3D
        }
        .frame(),
    );
    assert_relative_eq!(pvt.sample.latitude_deg, -33.8688, epsilon = 1e-9);
    assert_relative_eq!(pvt.sample.longitude_deg, -151.2093, epsilon = 1e-9);
    assert_relative_eq!(pvt.sample.height_m, -12.5, epsilon = 1e-4);
}

#[test]
fn with_age_sets_only_the_age() {
    let pvt = only_nav_pvt(&FIX_3D.frame());
    let sample = pvt.with_age(Duration::from_millis(120));
    check!(sample.age == Duration::from_millis(120));
    check!(
        sample
            == GnssSample {
                age: Duration::from_millis(120),
                ..pvt.sample
            }
    );
}

#[test]
fn maps_fix_type_and_flags_to_fix() {
    // (fixType, flags, flags3, fix)
    let rows = [
        ("no fix", 0, 0b1, 0, GnssFix::NoFix),
        ("dead reckoning only", 1, 0b1, 0, GnssFix::NoFix),
        ("2D", 2, 0b1, 0, GnssFix::Fix2d),
        ("3D", 3, 0b1, 0, GnssFix::Fix3d),
        ("GNSS and dead reckoning", 4, 0b1, 0, GnssFix::Fix3d),
        ("time only", 5, 0b1, 0, GnssFix::NoFix),
        ("unknown type", 9, 0b1, 0, GnssFix::NoFix),
        ("3D outside the masks", 3, 0b0, 0, GnssFix::NoFix),
        (
            "3D with other flags only",
            3,
            0b1111_1110,
            0,
            GnssFix::NoFix,
        ),
        ("2D outside the masks", 2, 0b0, 0, GnssFix::NoFix),
        ("3D, coordinates invalid", 3, 0b1, 0b1, GnssFix::NoFix),
        ("3D, other flags3 bits", 3, 0b1, 0b1111_1110, GnssFix::Fix3d),
    ];
    for (name, fix_type, flags, flags3, expected) in rows {
        let pvt = only_nav_pvt(
            &Pvt {
                fix_type,
                flags,
                flags3,
                ..FIX_3D
            }
            .frame(),
        );
        check!(pvt.sample.fix == expected, "{name}");
    }
}

#[test]
fn a_poor_fix_keeps_its_reported_accuracy() {
    let pvt = only_nav_pvt(
        &Pvt {
            h_acc_mm: 45_000,
            v_acc_mm: 90_000,
            s_acc_mmps: 5_000,
            num_sv: 4,
            ..FIX_3D
        }
        .frame(),
    );
    check!(pvt.sample.fix == GnssFix::Fix3d);
    assert_relative_eq!(pvt.sample.horizontal_accuracy_m, 45.0);
    assert_relative_eq!(pvt.sample.vertical_accuracy_m, 90.0);
    assert_relative_eq!(pvt.sample.speed_accuracy_mps, 5.0);
    check!(pvt.sample.satellites == 4);
}

#[test]
fn finds_frames_among_other_bytes() {
    let ack = frame(ACK_ACK, &[0x06, 0x8A]);
    let nmea = b"$GNGGA,,,,,,0,00,99.99,,,,,,*56\r\n".to_vec();
    let rows: [(&str, Vec<u8>); 5] = [
        ("noise before", [&[0x00, 0x62, 0xFF][..], &ack].concat()),
        ("NMEA before", [&nmea[..], &ack].concat()),
        ("repeated first sync byte", [&[0xB5][..], &ack].concat()),
        ("lone first sync byte", [&[0xB5, 0x00][..], &ack].concat()),
        ("noise after", [&ack[..], &[0xB5, 0x62, 0x05]].concat()),
    ];
    for (name, bytes) in rows {
        let (frames, stats) = parse(&bytes);
        check!(frames == [Frame::Ack(MessageId::CFG_VALSET)], "{name}");
        check!(stats.checksum_errors == 0, "{name}");
    }
}

#[test]
fn needs_both_sync_bytes_together() {
    // An ACK-ACK whose sync bytes have a stray byte between them: not a frame.
    let split_sync = [
        0xB5, 0x00, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8A, 0x98, 0xC1,
    ];
    let (frames, stats) = parse(&split_sync);
    check!(frames.is_empty());
    check!(stats.frames == 0);
}

#[test]
fn drops_corrupt_frames_and_counts_them() {
    let good = FIX_3D.frame();
    let ack = frame(ACK_ACK, &[0x06, 0x8A]);

    let mut bad_ck_a = good.clone();
    let ck_a_at = bad_ck_a.len() - 2;
    bad_ck_a[ck_a_at] ^= 0x01;
    let mut bad_ck_b = good.clone();
    *bad_ck_b.last_mut().expect("frame has bytes") ^= 0x80;
    let mut bad_payload = good.clone();
    bad_payload[6 + 30] ^= 0x10;
    let mut bad_class = good.clone();
    bad_class[2] = 0x02;

    let rows: [(&str, Vec<u8>); 4] = [
        ("CK_A", bad_ck_a),
        ("CK_B", bad_ck_b),
        ("payload bit", bad_payload),
        ("class", bad_class),
    ];
    for (name, corrupt) in rows {
        let (frames, stats) = parse(&[&corrupt[..], &ack].concat());
        check!(frames == [Frame::Ack(MessageId::CFG_VALSET)], "{name}");
        check!(stats.checksum_errors == 1, "{name}");
        check!(stats.frames == 1, "{name}");
    }
}

#[test]
fn a_truncated_frame_costs_the_frame_after_it() {
    // The cut frame's parser eats the next frame's bytes as its payload, fails the checksum,
    // and finds the frame after that.
    let good = FIX_3D.frame();
    let ack = frame(ACK_ACK, &[0x06, 0x8A]);
    let truncated = &good[..40];

    let (frames, stats) = parse(&[truncated, &good, &ack, &ack].concat());

    check!(stats.checksum_errors == 1);
    check!(frames.last() == Some(&Frame::Ack(MessageId::CFG_VALSET)));
    check!(!frames.is_empty());
}

#[test]
fn an_oversized_length_is_a_false_sync() {
    let ack = frame(ACK_ACK, &[0x06, 0x8A]);
    let [low, high] = (MAX_PAYLOAD_BYTES + 1).to_le_bytes();
    let false_sync = [0xB5, 0x62, 0x01, 0x07, low, high];

    let (frames, stats) = parse(&[&false_sync[..], &ack].concat());

    check!(frames == [Frame::Ack(MessageId::CFG_VALSET)]);
    check!(stats.oversized == 1);
}

#[test]
fn accepts_the_longest_payload() {
    let payload = vec![0x5A; usize::from(MAX_PAYLOAD_BYTES)];
    let (frames, stats) = parse(&frame((0x01, 0x35), &payload));
    check!(frames == [Frame::Other(MessageId::new(0x01, 0x35))]);
    check!(stats.oversized == 0);
}

#[test]
fn accepts_an_empty_payload() {
    // A poll request: class and ID with no payload.
    let (frames, _) = parse(&frame((0x0A, 0x04), &[]));
    check!(frames == [Frame::Other(MessageId::new(0x0A, 0x04))]);
}

#[test]
fn a_known_message_of_the_wrong_length_is_malformed() {
    let rows: [(&str, Vec<u8>, MessageId); 4] = [
        (
            "short NAV-PVT",
            frame(NAV_PVT, &[0; 84]),
            MessageId::NAV_PVT,
        ),
        (
            "long NAV-PVT",
            frame(NAV_PVT, &[0; 100]),
            MessageId::NAV_PVT,
        ),
        (
            "long ACK",
            frame(ACK_ACK, &[0x06, 0x8A, 0]),
            MessageId::ACK_ACK,
        ),
        ("short NAK", frame(ACK_NAK, &[0x06]), MessageId::ACK_NAK),
    ];
    for (name, bytes, id) in rows {
        let (frames, stats) = parse(&bytes);
        check!(frames == [Frame::Other(id)], "{name}");
        check!(stats.malformed == 1, "{name}");
    }
}

#[test]
fn other_messages_are_not_malformed() {
    let (_, stats) = parse(&frame((0x01, 0x35), &[0; 92]));
    check!(stats.malformed == 0);
}

#[test]
fn parses_back_to_back_frames() {
    let bytes = [
        FIX_3D.frame(),
        frame(ACK_NAK, &[0x06, 0x8A]),
        FIX_3D.frame(),
    ]
    .concat();
    let (frames, stats) = parse(&bytes);
    check!(frames.len() == 3);
    check!(frames[1] == Frame::Nak(MessageId::CFG_VALSET));
    check!(stats.frames == 3);
}

#[test]
fn counts_saturate() {
    let mut parser = Parser::new();
    parser.stats.frames = u32::MAX;
    parser.stats.checksum_errors = u32::MAX;
    parser.stats.oversized = u32::MAX;
    parser.stats.malformed = u32::MAX;

    let mut bad = frame(ACK_ACK, &[0x06, 0x8A]);
    *bad.last_mut().expect("frame has bytes") ^= 1;
    let [low, high] = u16::MAX.to_le_bytes();
    let bytes = [
        &bad[..],
        &[0xB5, 0x62, 0x01, 0x07, low, high],
        &frame(NAV_PVT, &[0; 4]),
    ]
    .concat();
    for byte in bytes {
        parser.push(byte);
    }
    check!(
        parser.stats()
            == ParserStats {
                frames: u32::MAX,
                checksum_errors: u32::MAX,
                oversized: u32::MAX,
                malformed: u32::MAX,
            }
    );
}

#[test]
fn default_parser_is_new() {
    let ack = frame(ACK_ACK, &[0x06, 0x8A]);
    let mut parser = Parser::default();
    let frames: Vec<Frame> = ack.iter().filter_map(|&byte| parser.push(byte)).collect();
    check!(frames == [Frame::Ack(MessageId::CFG_VALSET)]);
}

#[test]
fn encodes_valset_byte_for_byte() {
    // CFG-RATE-MEAS = 200 ms in RAM, checksum worked by hand.
    let items = [ConfigItem {
        key: CFG_RATE_MEAS,
        value: Value::U2(200),
    }];
    let mut out = [0u8; 32];
    let length = encode_valset(Layers::RAM, &items, &mut out).expect("fits");
    check!(
        out[..length]
            == [
                0xB5, 0x62, 0x06, 0x8A, 0x0A, 0x00, // header, 10-byte payload
                0x00, 0x01, 0x00, 0x00, // version 0, RAM, reserved
                0x01, 0x00, 0x21, 0x30, 0xC8, 0x00, // key, 200
                0xB5, 0x81, // checksum
            ]
    );
}

#[test]
fn encodes_each_value_width() {
    // (value, key size code, bytes after the key)
    let rows: [(&str, Value, u32, Vec<u8>); 5] = [
        ("bit on", Value::Bit(true), 1, vec![1]),
        ("bit off", Value::Bit(false), 1, vec![0]),
        ("one byte", Value::U1(0xA5), 2, vec![0xA5]),
        ("two bytes", Value::U2(0x1234), 3, vec![0x34, 0x12]),
        (
            "four bytes",
            Value::U4(0x0001_C200),
            4,
            vec![0x00, 0xC2, 0x01, 0x00],
        ),
    ];
    for (name, value, size, expected) in rows {
        let key = (size << 28) | 0x0052_0001;
        let mut out = [0u8; 32];
        let length =
            encode_valset(Layers::RAM, &[ConfigItem { key, value }], &mut out).expect("fits");
        check!(length == 6 + 4 + 4 + expected.len() + 2, "{name}");
        check!(out[10..14] == key.to_le_bytes(), "{name}");
        check!(out[14..length - 2] == expected[..], "{name}");
    }
}

#[test]
fn encoded_valset_parses_back() {
    let items = [
        ConfigItem {
            key: 0x1074_0002,
            value: Value::Bit(false),
        },
        ConfigItem {
            key: 0x2091_0007,
            value: Value::U1(1),
        },
        ConfigItem {
            key: CFG_RATE_MEAS,
            value: Value::U2(200),
        },
    ];
    let mut out = [0u8; 64];
    let length = encode_valset(Layers::RAM, &items, &mut out).expect("fits");
    let (frames, stats) = parse(&out[..length]);
    check!(frames == [Frame::Other(MessageId::new(CFG_VALSET.0, CFG_VALSET.1))]);
    check!(stats.checksum_errors == 0);
    // Length: 4 header bytes, then 5 + 5 + 6 for the items.
    check!(out[4..6] == [20, 0]);
}

#[test]
fn encodes_layers() {
    let rows = [
        ("RAM", Layers::RAM, 0x01),
        ("BBR", Layers::BBR, 0x02),
        ("flash", Layers::FLASH, 0x04),
        ("all", Layers(0x07), 0x07),
    ];
    for (name, layers, expected) in rows {
        let mut out = [0u8; 16];
        encode_valset(layers, &[], &mut out).expect("fits");
        check!(out[7] == expected, "{name}");
    }
}

#[test]
fn refuses_what_a_valset_cannot_carry() {
    let item = ConfigItem {
        key: CFG_RATE_MEAS,
        value: Value::U2(200),
    };
    let max = [item; MAX_VALSET_ITEMS];
    let over = [item; MAX_VALSET_ITEMS + 1];
    let mut out = [0u8; 1024];

    check!(encode_valset(Layers::RAM, &max, &mut out).is_ok());
    check!(
        encode_valset(Layers::RAM, &over, &mut out)
            == Err(EncodeError::TooManyItems(MAX_VALSET_ITEMS + 1))
    );
}

#[test]
fn refuses_a_value_whose_width_its_key_does_not_encode() {
    let rows = [
        ("U1 for a U2 key", CFG_RATE_MEAS, Value::U1(200)),
        ("U4 for a U2 key", CFG_RATE_MEAS, Value::U4(200)),
        ("bit for a U1 key", 0x2091_0007, Value::Bit(true)),
        ("U2 for an L key", 0x1074_0002, Value::U2(0)),
        ("8-byte key", 0x5000_0001, Value::U4(0)),
    ];
    for (name, key, value) in rows {
        let mut out = [0u8; 32];
        check!(
            encode_valset(Layers::RAM, &[ConfigItem { key, value }], &mut out)
                == Err(EncodeError::SizeMismatch { key }),
            "{name}"
        );
    }
}

#[test]
fn refuses_a_buffer_shorter_than_the_frame() {
    let items = [ConfigItem {
        key: CFG_RATE_MEAS,
        value: Value::U2(200),
    }];
    let mut exact = [0u8; 18];
    let mut short = [0u8; 17];
    check!(encode_valset(Layers::RAM, &items, &mut exact) == Ok(18));
    check!(
        encode_valset(Layers::RAM, &items, &mut short)
            == Err(EncodeError::BufferTooSmall { needed: 18 })
    );
}
