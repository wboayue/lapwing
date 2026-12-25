//! The IIM-42653 on SPI1, its data-ready line (INT1) on PF2, read in the EXTI2 interrupt and
//! averaged down to the loop rate ([spec sheet](https://github.com/wboayue/lapwing/blob/main/docs/hardware/iim-42653.md)).

use embassy_stm32::Peri;
use embassy_stm32::gpio::{Input, Level, Output, Pull, Speed};
use embassy_stm32::mode::Blocking;
use embassy_stm32::pac;
use embassy_stm32::peripherals::{PA5, PB5, PF2, PG9, PI9, SPI1};
use embassy_stm32::spi::{self, Spi, mode::Master};
use embassy_stm32::time::Hertz;
use embedded_hal_bus::spi::{ExclusiveDevice, NoDelay};
use lapwing::Vec3;
use lapwing::estimation::ImuSample;
use lapwing_drivers::iim42653::{Iim42653, Odr};
use lapwing_drivers::{AxisMap, ImuAverage, SignedAxis};

use crate::sensors::RawReading;

/// How often the IMU samples, and so how often data ready fires.
pub const ODR: Odr = Odr::Hz1000;

/// SPI1 clock: PLL1_Q's 100 MHz over 8, inside the board's 2–16 MHz.
const SPI_FREQUENCY: Hertz = Hertz(12_500_000);

/// Which IIM-42653 axis points forward, right, and down on the ARK FPV: chip +Y forward, -X
/// right, +Z down. PX4's `boards/ark/fpv` starts the driver with `ROTATION_ROLL_180_YAW_270`
/// after its `IIM4265X` driver flips the chip's Y and Z, which composes to this; a bench board
/// lying flat reads gravity along +Z down (#130).
const MOUNT: AxisMap = AxisMap::new(SignedAxis::PosY, SignedAxis::NegX, SignedAxis::PosZ);

/// The accelerometer's offset, in m/s² along the board's forward, right, and down, taken off
/// each reading before the board's rotation in the airframe.
/// TODO(#827): measured by a six-position calibration; zero until then.
const ACCEL_OFFSET_MPS2: Vec3 = Vec3::new(0.0, 0.0, 0.0);

/// The newest reading's specific force in the board's axes (forward, right, and down along its
/// arrow, component side up), before [`ACCEL_OFFSET_MPS2`] and the board's rotation in the
/// airframe (`SENS_BOARD_ROT`), for the six-position calibration (#827). The offset is the
/// board's, so it holds however the board is mounted.
pub static RAW_SPECIFIC_FORCE: RawReading<Vec3> = RawReading::new();

/// The newest reading's rate in the board's axes, as [`RAW_SPECIFIC_FORCE`], before the
/// estimator's bias and the board's rotation: at rest, the bias the board suite bands (#820).
pub static RAW_GYRO: RawReading<Vec3> = RawReading::new();

/// Data ready's EXTI line: PF2 is line 2.
const DRDY_LINE: usize = 2;
/// SYSCFG EXTICR's code for port F.
const PORT_F: u8 = 5;

type ImuSpi = ExclusiveDevice<Spi<'static, Blocking, Master>, Output<'static>, NoDelay>;

/// The pins and peripheral the IMU takes.
pub struct ImuPins {
    pub spi: Peri<'static, SPI1>,
    pub sck: Peri<'static, PA5>,
    pub mosi: Peri<'static, PB5>,
    pub miso: Peri<'static, PG9>,
    pub cs: Peri<'static, PI9>,
    pub drdy: Peri<'static, PF2>,
}

/// The IMU, ready for [`Imu::on_data_ready`] from the EXTI2 interrupt.
pub struct Imu {
    driver: Iim42653<ImuSpi>,
    average: ImuAverage,
    /// Held so the pin stays an input: dropping it would return PF2 to analog.
    _drdy: Input<'static>,
}

/// Why the IMU didn't start.
pub enum InitError {
    /// The chip didn't answer as an IIM-42653, or SPI failed.
    Driver,
}

impl Imu {
    /// Starts the IMU at [`ODR`] and arms data ready on EXTI2's rising edge; every
    /// `samples_per_tick` readings make one tick's sample. Call it with interrupts off (RTIC's
    /// `init`): the first edge pends EXTI2 until they're on.
    pub fn new(pins: ImuPins, samples_per_tick: u16) -> Result<Self, InitError> {
        let mut config = spi::Config::default();
        config.frequency = SPI_FREQUENCY;
        config.mode = spi::MODE_3;
        let bus = Spi::new_blocking(pins.spi, pins.sck, pins.mosi, pins.miso, config);
        let cs = Output::new(pins.cs, Level::High, Speed::VeryHigh);
        let device = ExclusiveDevice::new_no_delay(bus, cs)
            .unwrap_or_else(|_| unreachable!("setting a GPIO output can't fail"));
        let mut driver = Iim42653::new(device);
        driver
            .init(ODR, &mut embassy_time::Delay)
            .map_err(|_| InitError::Driver)?;

        let drdy = Input::new(pins.drdy, Pull::None);
        arm_data_ready();
        // INT1 latches: a sample that landed before the edge detector was armed holds the line
        // high with no edge to come. This read acknowledges it, so the next sample makes one.
        driver.read().map_err(|_| InitError::Driver)?;
        Ok(Self {
            driver,
            average: ImuAverage::new(samples_per_tick),
            _drdy: drdy,
        })
    }

    /// Handles one data-ready edge: acknowledges it and reads the sample, in the body frame;
    /// every `samples_per_tick`th returns their mean. A failed read is tried once more, since
    /// an unacknowledged INT1 stays latched and makes no more edges; `Err` if that fails too,
    /// which leaves recovery to [`Imu::restart`].
    ///
    /// The read blocks: about 15 µs at 12.5 MHz, about what starting DMA and taking its
    /// completion interrupt would cost, and the IMU paces the loop, so nothing waits on it.
    pub fn on_data_ready(&mut self) -> Result<Option<ImuSample>, ()> {
        pac::EXTI.pr(0).write(|w| w.set_line(DRDY_LINE, true));
        let reading = match self.driver.read() {
            Ok(reading) => reading,
            Err(_) => self.driver.read().map_err(|_| ())?,
        };
        let mut sample = reading.to_body(&MOUNT);
        RAW_SPECIFIC_FORCE.set(sample.specific_force_mps2);
        RAW_GYRO.set(sample.gyro_radps);
        sample.specific_force_mps2 -= ACCEL_OFFSET_MPS2;
        Ok(self.average.push(sample))
    }
}

impl Imu {
    /// Starts the chip over, for an IMU whose data ready stopped: a latched INT1 no read
    /// acknowledged, or a chip that reset and lost its setup. Blocks for the reset's 2 ms.
    pub fn restart(&mut self) -> Result<(), InitError> {
        self.driver
            .init(ODR, &mut embassy_time::Delay)
            .map_err(|_| InitError::Driver)?;
        // As in `new`: acknowledge a sample that latched INT1 during the restart.
        self.driver.read().map_err(|_| InitError::Driver)?;
        Ok(())
    }
}

/// Routes PF2 to EXTI line 2, triggered on its rising edge, and unmasks it for the CPU.
fn arm_data_ready() {
    critical_section::with(|_| {
        pac::SYSCFG
            .exticr(DRDY_LINE / 4)
            .modify(|w| w.set_exti(DRDY_LINE % 4, PORT_F));
        pac::EXTI.rtsr(0).modify(|w| w.set_line(DRDY_LINE, true));
        pac::EXTI.ftsr(0).modify(|w| w.set_line(DRDY_LINE, false));
        pac::EXTI.pr(0).write(|w| w.set_line(DRDY_LINE, true));
        pac::EXTI.imr(0).modify(|w| w.set_line(DRDY_LINE, true));
    });
}
