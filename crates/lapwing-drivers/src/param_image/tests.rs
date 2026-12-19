use assert2::{assert, check};
use lapwing::Configurable;
use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::params::{ParamError, Params};
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use std::vec::Vec;

use super::*;

/// Params whose validation ties two together: `LIM_LOW` below `LIM_HIGH`, each in [0, 100];
/// `GAIN` in [0, 10]; `TILT` in degrees, stored in radians, up to 80°.
#[derive(Clone, Debug, PartialEq)]
struct Double {
    low: f32,
    high: f32,
    gain: f32,
    tilt_rad: f32,
}

impl Default for Double {
    fn default() -> Self {
        Self {
            low: 10.0,
            high: 20.0,
            gain: 1.0,
            tilt_rad: 30f32.to_radians(),
        }
    }
}

const NAMES: [&str; 4] = ["LIM_LOW", "LIM_HIGH", "GAIN", "TILT"];

impl Params for Double {
    fn param_count(&self) -> usize {
        NAMES.len()
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        NAMES.get(index).copied()
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        Some(match index {
            0 => self.low,
            1 => self.high,
            2 => self.gain,
            3 => self.tilt_rad.to_degrees(),
            _ => return None,
        })
    }

    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        if index >= NAMES.len() {
            return Err(ParamError::Unknown);
        }
        if !value.is_finite() {
            return Err(ParamError::NotFinite);
        }
        let mut next = self.clone();
        match index {
            0 => next.low = value,
            1 => next.high = value,
            2 => next.gain = value,
            _ => next.tilt_rad = value.to_radians(),
        }
        let valid = (0.0..=100.0).contains(&next.low)
            && (0.0..=100.0).contains(&next.high)
            && next.low < next.high
            && (0.0..=10.0).contains(&next.gain)
            && next.tilt_rad <= 80f32.to_radians();
        if !valid {
            return Err(invalid());
        }
        *self = next;
        Ok(())
    }
}

/// A validation refusal, borrowed from a real config: core builds them alone.
fn invalid() -> ParamError {
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let refused = stabilizer.set_param("STAB_RATE_IMAX", -1.0).unwrap_err();
    std::assert!(matches!(refused, ParamError::Invalid(_)));
    refused
}

/// One entry's bytes.
fn entry(name: &str, value: f32) -> Vec<u8> {
    let mut entry = std::vec![0u8; ENTRY_BYTES];
    entry[..name.len()].copy_from_slice(name.as_bytes());
    entry[NAME_BYTES..].copy_from_slice(&value.to_le_bytes());
    entry
}

fn payload(entries: &[(&str, f32)]) -> Vec<u8> {
    entries
        .iter()
        .flat_map(|&(name, value)| entry(name, value))
        .collect()
}

fn defaults_of(params: &(impl Params + ?Sized)) -> Vec<f32> {
    let mut defaults = std::vec![0.0; params.param_count()];
    let count = snapshot(params, &mut defaults).unwrap();
    defaults.truncate(count);
    defaults
}

fn encoded(params: &(impl Params + ?Sized), defaults: &[f32]) -> Vec<u8> {
    let mut out = std::vec![0u8; MAX_PAYLOAD_BYTES];
    let length = encode_changed(params, defaults, &mut out).unwrap();
    out.truncate(length);
    out
}

#[test]
fn snapshot_records_every_value_in_index_order() {
    let double = Double::default();
    let mut defaults = [f32::NAN; 6];
    check!(snapshot(&double, &mut defaults) == Ok(4));
    check!(defaults[..3] == [10.0, 20.0, 1.0]);
    check!((defaults[3] - 30.0).abs() < 1e-4);
    // Past the count, untouched.
    check!(defaults[4].is_nan());
}

#[test]
fn snapshot_refuses_a_buffer_short_of_the_params() {
    let mut defaults = [0.0; 3];
    check!(
        snapshot(&Double::default(), &mut defaults)
            == Err(ImageError::TooManyParams {
                params: 4,
                capacity: 3
            })
    );
}

#[test]
fn encodes_nothing_when_every_param_has_its_default() {
    let double = Double::default();
    check!(encoded(&double, &defaults_of(&double)).is_empty());
}

#[test]
fn encodes_only_changed_params_in_index_order() {
    let mut double = Double::default();
    let defaults = defaults_of(&double);
    double.set_param("GAIN", 2.5).unwrap();
    double.set_param("LIM_LOW", 5.0).unwrap();
    check!(encoded(&double, &defaults) == payload(&[("LIM_LOW", 5.0), ("GAIN", 2.5)]));
}

#[test]
fn drops_a_param_set_back_to_its_default() {
    let mut double = Double::default();
    let defaults = defaults_of(&double);
    double.set_param("GAIN", 2.5).unwrap();
    double.set_param("GAIN", 1.0).unwrap();
    check!(encoded(&double, &defaults).is_empty());
}

#[test]
fn encode_refuses_defaults_that_dont_number_the_params() {
    let mut out = [0u8; 100];
    check!(
        encode_changed(&Double::default(), &[0.0; 3], &mut out)
            == Err(ImageError::DefaultsMismatch {
                defaults: 3,
                params: 4
            })
    );
}

#[test]
fn encode_refuses_an_output_too_small() {
    let mut double = Double::default();
    let defaults = defaults_of(&double);
    double.set_param("GAIN", 2.5).unwrap();
    double.set_param("LIM_LOW", 5.0).unwrap();
    let mut short = [0u8; 2 * ENTRY_BYTES - 1];
    check!(
        encode_changed(&double, &defaults, &mut short)
            == Err(ImageError::TooLarge {
                entries: 2,
                capacity: 2 * ENTRY_BYTES - 1
            })
    );
    let mut exact = [0u8; 2 * ENTRY_BYTES];
    check!(encode_changed(&double, &defaults, &mut exact) == Ok(2 * ENTRY_BYTES));
}

/// `count` params named `P0`, `P1`, …, every one changed from its default of 0.
struct Many {
    names: Vec<&'static str>,
}

impl Many {
    fn new(count: usize, name_length: usize) -> Self {
        let names = (0..count)
            .map(|i| {
                let name = std::format!("P{i:0>width$}", width = name_length - 1);
                &*std::boxed::Box::leak(name.into_boxed_str())
            })
            .collect();
        Self { names }
    }
}

impl Params for Many {
    fn param_count(&self) -> usize {
        self.names.len()
    }
    fn param_name(&self, index: usize) -> Option<&'static str> {
        self.names.get(index).copied()
    }
    fn param_at(&self, index: usize) -> Option<f32> {
        (index < self.names.len()).then_some(1.0)
    }
    fn set_param_at(&mut self, _index: usize, _value: f32) -> Result<(), ParamError> {
        Ok(())
    }
}

#[test]
fn encode_refuses_more_changed_params_than_a_record_holds() {
    let mut out = std::vec![0u8; 2 * MAX_PAYLOAD_BYTES];
    let full = Many::new(MAX_ENTRIES, 8);
    check!(
        encode_changed(&full, &std::vec![0.0; MAX_ENTRIES], &mut out)
            == Ok(MAX_ENTRIES * ENTRY_BYTES)
    );
    let over = Many::new(MAX_ENTRIES + 1, 8);
    check!(
        encode_changed(&over, &std::vec![0.0; MAX_ENTRIES + 1], &mut out)
            == Err(ImageError::TooLarge {
                entries: MAX_ENTRIES + 1,
                capacity: MAX_ENTRIES * ENTRY_BYTES
            })
    );
}

#[test]
fn encode_refuses_a_name_longer_than_an_entry_holds() {
    let mut out = [0u8; 100];
    check!(encode_changed(&Many::new(1, NAME_BYTES), &[0.0], &mut out) == Ok(ENTRY_BYTES));
    // A name of exactly NAME_BYTES fills the field, with no NUL.
    check!(out[NAME_BYTES - 1] != 0);
    check!(
        encode_changed(&Many::new(1, NAME_BYTES + 1), &[0.0], &mut out)
            == Err(ImageError::NameTooLong)
    );
}

#[test]
fn applies_stored_values_and_counts_them() {
    let mut double = Double::default();
    let report = apply(&mut double, &payload(&[("GAIN", 2.5), ("LIM_HIGH", 50.0)])).unwrap();
    check!(
        report
            == ApplyReport {
                stored: 2,
                applied: 2,
                unknown: 0,
                rejected: 0
            }
    );
    check!(double.gain == 2.5);
    check!(double.high == 50.0);
}

#[test]
fn applies_an_empty_payload_as_nothing() {
    let mut double = Double::default();
    check!(apply(&mut double, &[]) == Ok(ApplyReport::default()));
    check!(double == Double::default());
}

#[test]
fn skips_an_unknown_name() {
    let mut double = Double::default();
    let rows = payload(&[("GONE", 1.0), ("GAIN", 3.0)]);
    let mut not_utf8 = entry("GAIN", 4.0);
    not_utf8[0] = 0xFF;
    let mut all = rows.clone();
    all.extend(not_utf8);
    let report = apply(&mut double, &all).unwrap();
    check!(
        (
            report.stored,
            report.applied,
            report.unknown,
            report.rejected
        ) == (3, 1, 2, 0)
    );
    check!(double.gain == 3.0);
}

#[test]
fn keeps_the_default_for_a_refused_value() {
    // Robustness rows: NaN, ±inf, and each end of the range just past it, beside a valid entry.
    let rows = [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -0.001, 10.001];
    for value in rows {
        let mut double = Double::default();
        let report = apply(&mut double, &payload(&[("GAIN", value), ("LIM_LOW", 5.0)])).unwrap();
        check!((report.applied, report.rejected) == (1, 1), "{value}");
        check!(double.gain == 1.0, "{value}");
        check!(double.low == 5.0, "{value}");
    }
}

#[test]
fn applies_the_ends_of_a_range() {
    for value in [0.0, 10.0] {
        let mut double = Double::default();
        let report = apply(&mut double, &payload(&[("GAIN", value)])).unwrap();
        check!(report.applied == 1, "{value}");
        check!(double.gain == value, "{value}");
    }
}

#[test]
fn applies_a_tied_pair_in_whichever_order_validation_takes() {
    // Both limits raised past the old high: the low is refused until the high moves.
    let mut double = Double::default();
    let report = apply(
        &mut double,
        &payload(&[("LIM_LOW", 30.0), ("LIM_HIGH", 40.0)]),
    )
    .unwrap();
    check!((report.applied, report.rejected) == (2, 0));
    check!((double.low, double.high) == (30.0, 40.0));
}

#[test]
fn rejects_a_tied_pair_no_order_satisfies() {
    let mut double = Double::default();
    let report = apply(
        &mut double,
        &payload(&[("LIM_LOW", 40.0), ("LIM_HIGH", 30.0)]),
    )
    .unwrap();
    // The high moves to 30 (still above the default low); the low of 40 never fits.
    check!((report.applied, report.rejected) == (1, 1));
    check!((double.low, double.high) == (10.0, 30.0));
}

#[test]
fn takes_the_later_of_a_name_stored_twice() {
    let mut double = Double::default();
    let report = apply(&mut double, &payload(&[("GAIN", 2.0), ("GAIN", 3.0)])).unwrap();
    check!(report.applied == 2);
    check!(double.gain == 3.0);
}

#[test]
fn refuses_a_malformed_payload_whole() {
    let valid = payload(&[("GAIN", 2.0)]);
    let rows = [
        valid[..ENTRY_BYTES - 1].to_vec(),
        [valid.clone(), std::vec![0u8; 1]].concat(),
        std::vec![0u8; (MAX_ENTRIES + 1) * ENTRY_BYTES],
    ];
    for bytes in rows {
        let mut double = Double::default();
        check!(apply(&mut double, &bytes) == Err(ImageError::Malformed(bytes.len())));
        check!(double == Double::default());
    }
}

#[test]
fn applies_a_payload_of_the_most_entries_a_record_holds() {
    let mut double = Double::default();
    let mut full = std::vec::Vec::new();
    for _ in 0..MAX_ENTRIES - 1 {
        full.extend(entry("GONE", 1.0));
    }
    full.extend(entry("GAIN", 2.0));
    let report = apply(&mut double, &full).unwrap();
    check!(
        (report.stored, report.applied, report.unknown)
            == (MAX_ENTRIES as u16, 1, MAX_ENTRIES as u16 - 1)
    );
}

#[test]
fn round_trips_degree_params_within_a_conversion_rounding() {
    let mut double = Double::default();
    let defaults = defaults_of(&double);
    double.set_param("TILT", 45.0).unwrap();
    let stored = encoded(&double, &defaults);
    let mut booted = Double::default();
    check!(apply(&mut booted, &stored).unwrap().applied == 1);
    // Degrees → radians → degrees: within an f32 ulp or two of 45.
    assert!(let Some(tilt_deg) = booted.param("TILT"));
    check!((tilt_deg - 45.0).abs() < 1e-5);
    check!(booted.tilt_rad == double.tilt_rad);
}

#[test]
fn round_trips_the_copter_controllers_params() {
    // Every param of the board's guidance and stabilizer, each moved off its default by a
    // factor validation accepts, survives encode and apply under its own name.
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    for params in [&mut stabilizer as &mut dyn Params, &mut guidance] {
        let defaults = defaults_of(params);
        let mut changed = 0;
        for index in 0..params.param_count() {
            let value = params.param_at(index).unwrap();
            for factor in [0.9, 1.1, 0.5] {
                if params.set_param_at(index, value * factor).is_ok()
                    && params.param_at(index) != Some(value)
                {
                    changed += 1;
                    break;
                }
            }
        }
        check!(changed > params.param_count() / 2);
        let stored = encoded(params, &defaults);
        check!(stored.len() == changed * ENTRY_BYTES);

        let mut fresh_stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
        let mut fresh_guidance = CopterGuidance::new(CopterGuidanceConfig::default());
        let booted: &mut dyn Params = if params.param_count() == fresh_stabilizer.param_count() {
            &mut fresh_stabilizer
        } else {
            &mut fresh_guidance
        };
        let report = apply(booted, &stored).unwrap();
        check!(report.unknown == 0);
        check!(report.rejected == 0);
        for index in 0..params.param_count() {
            let (Some(want), Some(got)) = (params.param_at(index), booted.param_at(index)) else {
                continue;
            };
            check!(
                (want - got).abs() <= want.abs() * 1e-6,
                "{:?}",
                params.param_name(index)
            );
        }
    }
    // The configs stay valid.
    check!(stabilizer.config().validate().is_ok());
    check!(guidance.config().validate().is_ok());
}
