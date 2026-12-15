//! Where the flight controller's link is (`--link`): [`LinkAddr`], and the transport it opens.

use std::fmt;
use std::io;
use std::str::FromStr;

use lapwing_link::serial::{SerialLink, SerialRx, SerialTx};
use lapwing_link::udp::{UdpLink, UdpRx, UdpTx};
use lapwing_link::{LinkRx, LinkTx};
use thiserror::Error;

#[cfg(test)]
mod tests;

/// The flight controller's link: UDP to a simulator (`udp:<bind>,<peer>`), or a serial port
/// such as the board's USB-CDC (`serial:<path>:<baud>`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LinkAddr {
    /// Bound to `bind`, connected to the flight controller at `peer`.
    Udp { bind: String, peer: String },
    /// The serial port at `path`; USB-CDC ignores `baud`, a UART runs at it.
    Serial { path: String, baud: u32 },
}

/// Why a `--link` value didn't parse.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum LinkAddrError {
    /// Neither `udp:` nor `serial:`.
    #[error("expected udp:<bind>,<peer> or serial:<path>:<baud>, got {0:?}")]
    Scheme(String),
    /// A `udp:` address without both ends.
    #[error("expected udp:<bind>,<peer>, got {0:?}")]
    Udp(String),
    /// A `serial:` address without a path or a baud rate.
    #[error("expected serial:<path>:<baud>, got {0:?}")]
    Serial(String),
    /// A baud rate that isn't a whole number.
    #[error("baud rate {0:?} is not a whole number")]
    Baud(String),
}

impl FromStr for LinkAddr {
    type Err = LinkAddrError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        if let Some(ends) = s.strip_prefix("udp:") {
            let (bind, peer) = ends
                .split_once(',')
                .map(|(bind, peer)| (bind.trim(), peer.trim()))
                .filter(|(bind, peer)| !bind.is_empty() && !peer.is_empty())
                .ok_or_else(|| LinkAddrError::Udp(s.to_owned()))?;
            return Ok(Self::Udp {
                bind: bind.to_owned(),
                peer: peer.to_owned(),
            });
        }
        if let Some(port) = s.strip_prefix("serial:") {
            // The baud rate follows the last colon, so a path may hold colons.
            let (path, baud) = port
                .rsplit_once(':')
                .filter(|(path, _)| !path.is_empty())
                .ok_or_else(|| LinkAddrError::Serial(s.to_owned()))?;
            let baud = baud
                .trim()
                .parse()
                .map_err(|_| LinkAddrError::Baud(baud.to_owned()))?;
            return Ok(Self::Serial {
                path: path.to_owned(),
                baud,
            });
        }
        Err(LinkAddrError::Scheme(s.to_owned()))
    }
}

impl fmt::Display for LinkAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Udp { bind, peer } => write!(f, "udp:{bind},{peer}"),
            Self::Serial { path, baud } => write!(f, "serial:{path}:{baud}"),
        }
    }
}

impl LinkAddr {
    /// Opens the link: its receiving and sending halves, for the pump.
    ///
    /// # Errors
    ///
    /// The socket or serial port can't be opened.
    pub fn open(&self) -> io::Result<(TransportRx, TransportTx)> {
        Ok(match self {
            Self::Udp { bind, peer } => {
                let (rx, tx) = UdpLink::bind(bind, peer)?.into_halves();
                (TransportRx::Udp(rx), TransportTx::Udp(tx))
            }
            Self::Serial { path, baud } => {
                let (rx, tx) = SerialLink::open(path, *baud)?.into_halves();
                (TransportRx::Serial(rx), TransportTx::Serial(tx))
            }
        })
    }
}

/// The receiving half of whichever transport [`LinkAddr::open`] opened.
#[derive(Debug)]
pub enum TransportRx {
    Udp(UdpRx),
    Serial(SerialRx),
}

/// The sending half of whichever transport [`LinkAddr::open`] opened.
#[derive(Debug)]
pub enum TransportTx {
    Udp(UdpTx),
    Serial(SerialTx),
}

impl LinkRx for TransportRx {
    type Error = io::Error;

    fn try_recv(&mut self, buf: &mut [u8]) -> Result<Option<usize>, Self::Error> {
        match self {
            Self::Udp(rx) => rx.try_recv(buf),
            Self::Serial(rx) => rx.try_recv(buf),
        }
    }
}

impl LinkTx for TransportTx {
    type Error = io::Error;

    fn send(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
        match self {
            Self::Udp(tx) => tx.send(frame),
            Self::Serial(tx) => tx.send(frame),
        }
    }
}
