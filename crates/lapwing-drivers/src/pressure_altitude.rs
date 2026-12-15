//! Height from pressure, above where the board booted.

#[cfg(test)]
mod tests;

/// The standard atmosphere's height scale: T₀ / L = 288.15 K / 0.0065 K/m, in m.
const ISA_HEIGHT_SCALE_M: f32 = 44_330.77;
/// The standard atmosphere's pressure exponent R·L / (g·M), dimensionless.
const ISA_EXPONENT: f32 = 0.190_263;

/// Turns barometer pressure into height above a datum: the mean pressure over the readings
/// just after boot, so 0 m is where the board was switched on. The first readings are
/// skipped while the chip settles: a BMP388 reads its first second after start-up about
/// 25 Pa (2 m) high ([spec sheet](https://github.com/wboayue/lapwing/blob/main/docs/hardware/bmp3xx.md)).
///
/// Height comes from the International Standard Atmosphere's pressure-height relation,
/// `h = 44 330.77 m · (1 − (p / p₀)^0.190263)`: pressure falls about 12 Pa per meter near sea
/// level, less higher up. The relation takes the datum's air at 15 °C, so a height above it
/// reads a few percent off where the air is warmer or colder (2% high at a 1000 m field in the
/// standard atmosphere). Weather moves the datum's pressure over hours; the estimator's baro
/// bias tracks that.
///
/// ```
/// use lapwing_drivers::PressureAltitude;
///
/// let mut altitude = PressureAltitude::new(1, 2);
/// // Settling: skipped.
/// assert_eq!(altitude.update(101_400.0), None);
/// assert_eq!(altitude.update(101_300.0), None);
/// assert_eq!(altitude.update(101_350.0), None);
/// assert_eq!(altitude.update(101_325.0), Some(0.0));
/// // 1000 m up in the standard atmosphere.
/// let height_m = altitude.update(89_874.6).unwrap_or_default();
/// assert!((height_m - 1_000.0).abs() < 0.5);
/// ```
#[derive(Debug, Clone)]
pub struct PressureAltitude {
    settle_readings: u16,
    settled: u16,
    datum_readings: u16,
    readings: u16,
    pressure_sum_pa: f32,
    datum_pa: Option<f32>,
}

impl PressureAltitude {
    /// Skips the first `settle_readings` usable readings, then takes the datum as the mean of
    /// the next `datum_readings` (1 s of them at the barometer's rate is enough to average
    /// its noise down).
    ///
    /// # Panics
    ///
    /// If `datum_readings` is zero.
    pub fn new(settle_readings: u16, datum_readings: u16) -> Self {
        assert!(datum_readings > 0, "the datum needs at least one reading");
        Self {
            settle_readings,
            settled: 0,
            datum_readings,
            readings: 0,
            pressure_sum_pa: 0.0,
            datum_pa: None,
        }
    }

    /// The height above the datum, in m, up positive, for `pressure_pa`; `None` for the
    /// readings that settle or make the datum, and for a reading that isn't a positive, finite
    /// pressure (which neither counts).
    pub fn update(&mut self, pressure_pa: f32) -> Option<f32> {
        if !(pressure_pa.is_finite() && pressure_pa > 0.0) {
            return None;
        }
        let Some(datum_pa) = self.datum_pa else {
            if self.settled < self.settle_readings {
                self.settled += 1;
                return None;
            }
            self.add_to_datum(pressure_pa);
            return None;
        };
        let pressure_ratio = pressure_pa / datum_pa;
        Some(ISA_HEIGHT_SCALE_M * (1.0 - libm::powf(pressure_ratio, ISA_EXPONENT)))
    }

    /// The datum, in Pa, once taken.
    pub fn datum_pa(&self) -> Option<f32> {
        self.datum_pa
    }

    fn add_to_datum(&mut self, pressure_pa: f32) {
        self.pressure_sum_pa += pressure_pa;
        self.readings += 1;
        if self.readings == self.datum_readings {
            self.datum_pa = Some(self.pressure_sum_pa / f32::from(self.readings));
        }
    }
}
