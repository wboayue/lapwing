//! u-blox M10 GNSS receivers (the ARK SAM GPS's SAM-M10Q) on a UART: configures the receiver
//! for UBX-NAV-PVT alone, then reads its navigation solutions.
//!
//! The M10 takes configuration only as UBX-CFG-VALSET keys; keys and values follow u-blox's
//! M10 SPG 5.10 interface description (UBX-21035062), section "Configuration interface", by key
//! name. Settings go to the RAM layer at every boot, never to flash
//! ([spec sheet](https://github.com/wboayue/stable-flight/blob/main/docs/hardware/ark-sam-gps.md)).

use embedded_hal_async::delay::DelayNs;
use embedded_io_async::{Read, Write};

use crate::ubx::{
    ConfigItem, EncodeError, Frame, Layers, MessageId, NavPvt, Parser, ParserStats, Value,
    encode_valset,
};

#[cfg(test)]
mod tests;

/// CFG-UART1OUTPROT-UBX (L): UBX out of UART1.
const UART1_OUTPROT_UBX: u32 = 0x1074_0001;
/// CFG-UART1OUTPROT-NMEA (L): NMEA out of UART1, on by default.
const UART1_OUTPROT_NMEA: u32 = 0x1074_0002;
/// CFG-MSGOUT-UBX_NAV_PVT_UART1 (U1): NAV-PVT on UART1 once every this many epochs.
const MSGOUT_UBX_NAV_PVT_UART1: u32 = 0x2091_0007;
/// CFG-RATE-MEAS (U2): time between measurements, in ms.
const RATE_MEAS: u32 = 0x3021_0001;
/// CFG-RATE-NAV (U2): measurements per navigation solution.
const RATE_NAV: u32 = 0x3021_0002;
/// CFG-NAVSPG-DYNMODEL (E1): the motion the receiver's filter expects.
const NAVSPG_DYNMODEL: u32 = 0x2011_0021;
/// CFG-SIGNAL-GPS_ENA (L).
const SIGNAL_GPS_ENA: u32 = 0x1031_001F;
/// CFG-SIGNAL-GAL_ENA (L).
const SIGNAL_GAL_ENA: u32 = 0x1031_0021;
/// CFG-SIGNAL-BDS_ENA (L).
const SIGNAL_BDS_ENA: u32 = 0x1031_0022;
/// CFG-SIGNAL-GLO_ENA (L).
const SIGNAL_GLO_ENA: u32 = 0x1031_0025;

/// Wait after the receiver acknowledges a CFG-SIGNAL change, in ms: it restarts its GNSS
/// subsystem, and u-blox asks for 0.5 s before anything else is sent (interface description,
/// "CFG-SIGNAL").
const SIGNAL_RESTART_MS: u32 = 500;

/// Bytes of frame buffer the driver encodes its configuration into: the longer of its two
/// CFG-VALSET frames, 44 bytes, with room to spare.
const FRAME_BYTES: usize = 64;
/// Bytes the driver reads from the UART at a time.
const CHUNK_BYTES: usize = 64;
/// Receive faults skipped before the first whole frame: a UART switched on while the receiver
/// is mid-byte (still sending from before a board reset) reads a framing error, seen on the
/// bench at 2 boots in 3 (#129). Few, so a wrong baud, which faults on every byte, still fails
/// at once.
const FAULTS_BEFORE_FIRST_FRAME: u8 = 2;

/// Default [`Config::measurement_interval_ms`]: 5 Hz, ArduPilot's M10 rate (`GPS_RATE_MS`).
/// The SAM-M10Q holds it with GPS, Galileo, and BeiDou (up to 8 Hz), not with all four
/// constellations (4 Hz) (SAM-M10Q data sheet, "Performance").
pub const DEFAULT_MEASUREMENT_INTERVAL_MS: u16 = 200;

/// Default [`Config::dynamic_model`]: airborne under 4 g, ArduPilot's default
/// (`GPS_NAVFILTER`).
pub const DEFAULT_DYNAMIC_MODEL: DynamicModel = DynamicModel::Airborne4g;

/// Default [`Config::constellations`]: GPS, Galileo, and BeiDou, with GLONASS off so the
/// receiver holds 5 Hz, as ArduPilot's M10 configuration does (`AP_GPS_UBLOX`, `config_M10`).
pub const DEFAULT_CONSTELLATIONS: Constellations = Constellations {
    gps: true,
    galileo: true,
    beidou: true,
    glonass: false,
};

/// The motion the receiver's position filter expects (CFG-NAVSPG-DYNMODEL): it rejects
/// solutions that move harder than the model allows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DynamicModel {
    /// Under 1 g of acceleration.
    Airborne1g,
    /// Under 2 g: PX4's default (`GPS_UBX_DYNMODEL`).
    Airborne2g,
    /// Under 4 g: ArduPilot's default (`GPS_NAVFILTER`).
    Airborne4g,
}

impl DynamicModel {
    /// The key's value: AIR1 6, AIR2 7, AIR4 8.
    fn value(self) -> u8 {
        match self {
            DynamicModel::Airborne1g => 6,
            DynamicModel::Airborne2g => 7,
            DynamicModel::Airborne4g => 8,
        }
    }
}

/// Which satellite systems the receiver tracks. The SAM-M10Q tracks four at once, and the
/// more it tracks, the lower its fastest rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Constellations {
    /// GPS (USA).
    pub gps: bool,
    /// Galileo (EU).
    pub galileo: bool,
    /// BeiDou (China).
    pub beidou: bool,
    /// GLONASS (Russia).
    pub glonass: bool,
}

/// What the receiver is set to at boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Time between navigation solutions, in ms. Lower: fresher fixes, until the receiver
    /// can't keep up with the constellations it tracks.
    pub measurement_interval_ms: u16,
    /// The motion its filter expects.
    pub dynamic_model: DynamicModel,
    /// The systems it tracks.
    pub constellations: Constellations,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            measurement_interval_ms: DEFAULT_MEASUREMENT_INTERVAL_MS,
            dynamic_model: DEFAULT_DYNAMIC_MODEL,
            constellations: DEFAULT_CONSTELLATIONS,
        }
    }
}

impl Config {
    /// UBX out and NMEA off, NAV-PVT every solution, the rate, and the dynamic model.
    fn output_items(&self) -> [ConfigItem; 6] {
        [
            item(UART1_OUTPROT_UBX, Value::Bit(true)),
            item(UART1_OUTPROT_NMEA, Value::Bit(false)),
            item(MSGOUT_UBX_NAV_PVT_UART1, Value::U1(1)),
            item(RATE_MEAS, Value::U2(self.measurement_interval_ms)),
            item(RATE_NAV, Value::U2(1)),
            item(NAVSPG_DYNMODEL, Value::U1(self.dynamic_model.value())),
        ]
    }

    /// The constellations, apart from the rest: changing them restarts the GNSS subsystem.
    fn signal_items(&self) -> [ConfigItem; 4] {
        let systems = self.constellations;
        [
            item(SIGNAL_GPS_ENA, Value::Bit(systems.gps)),
            item(SIGNAL_GAL_ENA, Value::Bit(systems.galileo)),
            item(SIGNAL_BDS_ENA, Value::Bit(systems.beidou)),
            item(SIGNAL_GLO_ENA, Value::Bit(systems.glonass)),
        ]
    }
}

fn item(key: u32, value: Value) -> ConfigItem {
    ConfigItem { key, value }
}

/// Why the receiver couldn't be configured or read.
#[derive(Debug, PartialEq, Eq, thiserror::Error)]
pub enum Error<E> {
    /// The UART failed.
    #[error("UART transfer failed")]
    Uart(E),
    /// The UART reported the end of its stream.
    #[error("the UART closed")]
    Closed,
    /// The receiver refused a configuration message (ACK-NAK): a key it doesn't know or a
    /// combination of signals it can't track.
    #[error("the receiver refused the configuration")]
    Rejected,
    /// The configuration didn't encode.
    #[error("the configuration didn't encode: {0}")]
    Encode(EncodeError),
}

/// An M10 receiver: the UART's receive and transmit halves and the parser between them.
///
/// The receiver doesn't answer a message that never reached it (a wrong baud, nothing on the
/// port), so [`configure`](Self::configure) waits for its acknowledgement for ever: run it
/// under a timeout. While the receiver still sends NMEA at 9600 baud, an acknowledgement can
/// trail a sentence by over a second; PX4 waits 2 s (`GPSDriverUBX::configure`).
///
/// ```no_run
/// # async fn run<U, D>(rx: U, tx: U, mut delay: D) -> Result<(), stable_flight_drivers::ublox_m10::Error<U::Error>>
/// # where U: embedded_io_async::Read + embedded_io_async::Write, D: embedded_hal_async::delay::DelayNs {
/// use core::time::Duration;
/// use stable_flight_drivers::ublox_m10::{Config, UbloxM10};
///
/// let mut gnss = UbloxM10::new(rx, tx);
/// gnss.configure(&Config::default(), &mut delay).await?;
/// loop {
///     let fix = gnss.next_fix().await?;
///     // Time the frame's arrival; hand `fix.with_age(...)` to the flight loop.
/// #   let _ = fix.with_age(Duration::ZERO);
/// }
/// # }
/// ```
#[derive(Debug)]
pub struct UbloxM10<R, W> {
    rx: R,
    tx: W,
    parser: Parser,
    chunk: [u8; CHUNK_BYTES],
    next: usize,
    filled: usize,
    frame: [u8; FRAME_BYTES],
    /// Receive faults still to skip; zero from the first whole frame on.
    faults_to_skip: u8,
}

impl<R, W, E> UbloxM10<R, W>
where
    R: Read<Error = E>,
    W: Write<Error = E>,
{
    /// A receiver on `rx` and `tx`. Writes go out of a buffer inside the driver: on a board
    /// whose transmit DMA can't reach every RAM, place the driver where it does.
    pub fn new(rx: R, tx: W) -> Self {
        Self {
            rx,
            tx,
            parser: Parser::new(),
            chunk: [0; CHUNK_BYTES],
            next: 0,
            filled: 0,
            frame: [0; FRAME_BYTES],
            faults_to_skip: FAULTS_BEFORE_FIRST_FRAME,
        }
    }

    /// Sets the receiver up: UBX out with NMEA off, NAV-PVT every solution at `config`'s rate
    /// and dynamic model, then its constellations, waiting out the restart those cause. Each
    /// message waits for its acknowledgement; frames before it are dropped.
    pub async fn configure(
        &mut self,
        config: &Config,
        delay: &mut impl DelayNs,
    ) -> Result<(), Error<E>> {
        self.set(&config.output_items()).await?;
        self.set(&config.signal_items()).await?;
        delay.delay_ms(SIGNAL_RESTART_MS).await;
        Ok(())
    }

    /// The next navigation solution, skipping every other frame. Returns as its last byte is
    /// read, so the caller times its arrival on return.
    pub async fn next_fix(&mut self) -> Result<NavPvt, Error<E>> {
        loop {
            if let Frame::NavPvt(pvt) = self.next_frame().await? {
                return Ok(pvt);
            }
        }
    }

    /// What the parser has seen: frames, checksum errors, false syncs.
    pub fn parser_stats(&self) -> ParserStats {
        self.parser.stats()
    }

    /// Sends one CFG-VALSET and waits for its acknowledgement.
    async fn set(&mut self, items: &[ConfigItem]) -> Result<(), Error<E>> {
        let length = encode_valset(Layers::RAM, items, &mut self.frame).map_err(Error::Encode)?;
        self.tx
            .write_all(&self.frame[..length])
            .await
            .map_err(Error::Uart)?;
        self.tx.flush().await.map_err(Error::Uart)?;
        loop {
            match self.next_frame().await? {
                Frame::Ack(MessageId::CFG_VALSET) => return Ok(()),
                Frame::Nak(MessageId::CFG_VALSET) => return Err(Error::Rejected),
                _ => {}
            }
        }
    }

    /// The next whole frame, reading the UART as the parser needs bytes. Each byte is consumed
    /// before the next await, so a caller's timeout that drops this future loses no byte. Up to
    /// [`FAULTS_BEFORE_FIRST_FRAME`] receive faults before the first frame are skipped: the line
    /// caught mid-byte.
    async fn next_frame(&mut self) -> Result<Frame, Error<E>> {
        loop {
            if self.next == self.filled {
                self.filled = match self.rx.read(&mut self.chunk).await {
                    Ok(filled) => filled,
                    Err(_) if self.faults_to_skip > 0 => {
                        self.faults_to_skip -= 1;
                        continue;
                    }
                    Err(fault) => return Err(Error::Uart(fault)),
                };
                self.next = 0;
                if self.filled == 0 {
                    return Err(Error::Closed);
                }
            }
            let byte = self.chunk[self.next];
            self.next += 1;
            if let Some(frame) = self.parser.push(byte) {
                self.faults_to_skip = 0;
                return Ok(frame);
            }
        }
    }
}
