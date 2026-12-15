use approx::assert_relative_eq;
use assert2::check;

use super::*;

/// Sea-level pressure in the International Standard Atmosphere, in Pa.
const SEA_LEVEL_PA: f32 = 101_325.0;

fn with_datum(pressure_pa: f32) -> PressureAltitude {
    let mut altitude = PressureAltitude::new(0, 1);
    check!(altitude.update(pressure_pa) == None);
    altitude
}

#[test]
fn matches_the_standard_atmosphere_table() {
    // ISA pressures at height, from the standard atmosphere tables (ICAO Doc 7488); the
    // tables round to 1 Pa, about 0.1 m here.
    let rows = [
        (101_325.0, 0.0),
        (100_129.4, 100.0),
        (98_945.4, 200.0),
        (95_460.8, 500.0),
        (89_874.6, 1_000.0),
        (102_531.7, -100.0),
    ];
    for (pressure_pa, height_m) in rows {
        let Some(got_m) = with_datum(SEA_LEVEL_PA).update(pressure_pa) else {
            panic!("no height for {pressure_pa}");
        };
        assert_relative_eq!(got_m, height_m, epsilon = 0.2);
    }
}

#[test]
fn measures_from_the_datum_not_sea_level() {
    // The formula reads any datum as 15 °C air, so at the datum 1 m is
    // p₀ / (44 330.77 m · 0.190263) = 10.66 Pa: from 1000 m up, a little under the standard
    // atmosphere's 10.9 Pa/m there (its 8.5 °C air is denser).
    let datum_pa = 89_874.6;
    let Some(height_m) = with_datum(datum_pa).update(datum_pa - 10.66) else {
        panic!("no height");
    };
    assert_relative_eq!(height_m, 1.0, epsilon = 0.02);
}

#[test]
fn takes_the_datum_as_the_mean_of_its_readings() {
    let mut altitude = PressureAltitude::new(0, 4);
    for pressure_pa in [100_010.0, 99_990.0, 100_020.0, 99_980.0] {
        check!(altitude.update(pressure_pa) == None);
    }
    check!(altitude.datum_pa() == Some(100_000.0));
    check!(altitude.update(100_000.0) == Some(0.0));
}

#[test]
fn leaves_the_settling_readings_out_of_the_datum() {
    // Rows: settling readings, then the datum's; the settling ones are far off, so any of
    // them counted would move the datum.
    let rows: [(u16, &[f32]); 3] = [
        (0, &[]),
        (1, &[100_500.0]),
        (3, &[100_500.0, 99_000.0, 100_300.0]),
    ];
    for (settle, settling_pa) in rows {
        let mut altitude = PressureAltitude::new(settle, 2);
        for &pressure_pa in settling_pa {
            check!(altitude.update(pressure_pa) == None, "{settle}");
            check!(altitude.datum_pa() == None, "{settle}");
        }
        check!(altitude.update(100_010.0) == None, "{settle}");
        check!(altitude.update(99_990.0) == None, "{settle}");
        check!(altitude.datum_pa() == Some(100_000.0), "{settle}");
    }
}

#[test]
fn skips_readings_that_are_not_a_pressure() {
    let mut altitude = PressureAltitude::new(1, 2);
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 0.0, -5.0] {
        check!(altitude.update(bad) == None, "{bad}");
    }
    check!(altitude.datum_pa() == None);
    // One settling reading, then the datum's two: a bad reading counted as either would
    // leave the datum unset here.
    check!(altitude.update(100_500.0) == None);
    check!(altitude.update(100_000.0) == None);
    check!(altitude.update(100_000.0) == None);
    check!(altitude.datum_pa() == Some(100_000.0));
    for bad in [f32::NAN, f32::INFINITY, 0.0, -5.0] {
        check!(altitude.update(bad) == None, "{bad}");
    }
    check!(altitude.datum_pa() == Some(100_000.0));
}

#[test]
fn refuses_an_empty_datum() {
    extern crate std;
    check!(std::panic::catch_unwind(|| PressureAltitude::new(1, 0)).is_err());
}
