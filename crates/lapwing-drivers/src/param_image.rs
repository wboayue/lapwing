//! The params a tuner changed, as bytes to keep across a power cycle.
//!
//! A board keeps only the params whose value differs from the firmware's default, each by
//! name: a firmware that renames, adds, or drops a param still loads the rest, and one that
//! changes a default flies the new default for every param nobody tuned. At boot the board
//! takes a [`snapshot`] of the defaults before it applies anything; a save writes
//! [`encode_changed`]'s bytes; a boot hands the loaded bytes to [`apply`], which sets each param
//! through [`Params::set_param`], so a stored value the firmware's validation now refuses keeps
//! the default.
//!
//! An entry is [`ENTRY_BYTES`]: the name in [`NAME_BYTES`] of ASCII padded with NULs, then the
//! value as a little-endian `f32`, in the param's own unit (degrees for angles, as
//! [`Params`] presents them).
//!
//! ```
//! use lapwing::Configurable;
//! use lapwing::params::Params;
//! use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
//! use lapwing_drivers::param_image;
//!
//! let mut tuned = CopterStabilizer::new(CopterStabilizerConfig::default());
//! let mut defaults = [0.0; 64];
//! let count = param_image::snapshot(&tuned, &mut defaults).unwrap();
//! tuned.set_param("STAB_RATE_RLL_P", 0.2).unwrap();
//!
//! let mut payload = [0; 256];
//! let length = param_image::encode_changed(&tuned, &defaults[..count], &mut payload).unwrap();
//! assert_eq!(length, param_image::ENTRY_BYTES);
//!
//! // The next boot: defaults, then what was kept.
//! let mut booted = CopterStabilizer::new(CopterStabilizerConfig::default());
//! let report = param_image::apply(&mut booted, &payload[..length]).unwrap();
//! assert_eq!(report.applied, 1);
//! assert_eq!(booted.param("STAB_RATE_RLL_P"), Some(0.2));
//! ```

use lapwing::params::{MAX_NAME_LEN, ParamError, Params};

use crate::flash_store::MAX_PAYLOAD_BYTES;

#[cfg(test)]
mod tests;

/// Bytes of an entry's name: MAVLink's `param_id`, the longest name a param has.
pub const NAME_BYTES: usize = MAX_NAME_LEN;
/// Bytes of one entry: the name, then the value.
pub const ENTRY_BYTES: usize = NAME_BYTES + 4;
/// The most entries one record holds.
pub const MAX_ENTRIES: usize = MAX_PAYLOAD_BYTES / ENTRY_BYTES;

/// Why the params couldn't become bytes or the bytes params.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum ImageError {
    /// The params outnumber the buffer meant for their defaults.
    #[error("{params} params don't fit {capacity} defaults")]
    TooManyParams { params: usize, capacity: usize },
    /// The defaults given don't number the params.
    #[error("{defaults} defaults for {params} params")]
    DefaultsMismatch { defaults: usize, params: usize },
    /// The changed params don't fit the output (at most [`MAX_ENTRIES`] in one record).
    #[error("{entries} changed params don't fit the {capacity} B payload")]
    TooLarge { entries: usize, capacity: usize },
    /// A param's name is longer than [`NAME_BYTES`].
    #[error("a param name is longer than {NAME_BYTES} bytes")]
    NameTooLong,
    /// A payload's length isn't a whole number of entries, or past [`MAX_ENTRIES`]: not a
    /// payload this module wrote. Nothing is applied.
    #[error("payload of {0} B isn't a whole number of entries")]
    Malformed(usize),
}

/// What [`apply`] did with a payload's entries.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ApplyReport {
    /// Entries in the payload.
    pub stored: u16,
    /// Entries set.
    pub applied: u16,
    /// Entries naming no param of this firmware: skipped.
    pub unknown: u16,
    /// Entries the param refused (not finite, or outside what validation allows): the param
    /// keeps its default.
    pub rejected: u16,
}

/// Writes each param's current value into `defaults`, in index order, and returns how many:
/// called before [`apply`], it records the firmware's defaults that [`encode_changed`] compares
/// against.
pub fn snapshot(
    params: &(impl Params + ?Sized),
    defaults: &mut [f32],
) -> Result<usize, ImageError> {
    let count = params.param_count();
    let capacity = defaults.len();
    let slots = defaults.get_mut(..count).ok_or(ImageError::TooManyParams {
        params: count,
        capacity,
    })?;
    for (index, slot) in slots.iter_mut().enumerate() {
        *slot = params.param_at(index).unwrap_or(f32::NAN);
    }
    Ok(count)
}

/// Writes an entry for each param whose value differs from its default into `out`, in index
/// order, and returns the bytes written. Differs means not the same bits: a value set back to
/// exactly its default isn't kept.
pub fn encode_changed(
    params: &(impl Params + ?Sized),
    defaults: &[f32],
    out: &mut [u8],
) -> Result<usize, ImageError> {
    let count = params.param_count();
    if defaults.len() != count {
        return Err(ImageError::DefaultsMismatch {
            defaults: defaults.len(),
            params: count,
        });
    }
    let changed = |index: usize| {
        params
            .param_at(index)
            .filter(|value| value.to_bits() != defaults[index].to_bits())
    };
    let entries = (0..count).filter(|&index| changed(index).is_some()).count();
    let length = entries * ENTRY_BYTES;
    if entries > MAX_ENTRIES || length > out.len() {
        return Err(ImageError::TooLarge {
            entries,
            capacity: out.len().min(MAX_ENTRIES * ENTRY_BYTES),
        });
    }
    let mut entry_slots = out.as_chunks_mut::<ENTRY_BYTES>().0.iter_mut();
    for index in 0..count {
        let (Some(value), Some(name)) = (changed(index), params.param_name(index)) else {
            continue;
        };
        if name.len() > NAME_BYTES {
            return Err(ImageError::NameTooLong);
        }
        let entry = entry_slots
            .next()
            .unwrap_or_else(|| unreachable!("the output holds every changed param, counted above"));
        entry.fill(0);
        entry[..name.len()].copy_from_slice(name.as_bytes());
        entry[NAME_BYTES..].copy_from_slice(&value.to_le_bytes());
    }
    Ok(length)
}

/// Sets each param `payload` names to its stored value, and reports what happened to each
/// entry. A name this firmware lacks is skipped; a value the param refuses leaves the param as
/// it was. A name stored twice takes the later value.
///
/// A config's validation can tie params together (a minimum below its maximum), so a stored
/// pair can be refused one at a time in one order and taken in the other: entries refused are
/// retried until a pass sets none of them.
pub fn apply(
    params: &mut (impl Params + ?Sized),
    payload: &[u8],
) -> Result<ApplyReport, ImageError> {
    if !payload.len().is_multiple_of(ENTRY_BYTES) || payload.len() > MAX_ENTRIES * ENTRY_BYTES {
        return Err(ImageError::Malformed(payload.len()));
    }
    let entries = payload.len() / ENTRY_BYTES;
    let mut report = ApplyReport {
        // At most MAX_ENTRIES, checked above.
        stored: entries as u16,
        ..ApplyReport::default()
    };
    // Entries still to set, refused only for a value validation refused.
    let mut pending = [false; MAX_ENTRIES];
    for (index, entry) in payload.as_chunks::<ENTRY_BYTES>().0.iter().enumerate() {
        match set_entry(params, entry) {
            Ok(()) => report.applied += 1,
            Err(ParamError::Unknown) => report.unknown += 1,
            Err(ParamError::Invalid(_)) => pending[index] = true,
            Err(_) => report.rejected += 1,
        }
    }
    loop {
        let mut applied_this_pass = 0;
        for (index, entry) in payload.as_chunks::<ENTRY_BYTES>().0.iter().enumerate() {
            if pending[index] && set_entry(params, entry).is_ok() {
                pending[index] = false;
                applied_this_pass += 1;
            }
        }
        report.applied += applied_this_pass;
        if applied_this_pass == 0 {
            break;
        }
    }
    report.rejected += pending.iter().filter(|&&p| p).count() as u16;
    Ok(report)
}

/// Sets the param one entry names to its value.
fn set_entry(
    params: &mut (impl Params + ?Sized),
    entry: &[u8; ENTRY_BYTES],
) -> Result<(), ParamError> {
    let name_bytes = &entry[..NAME_BYTES];
    let name_length = name_bytes
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(NAME_BYTES);
    let name = core::str::from_utf8(&name_bytes[..name_length]).map_err(|_| ParamError::Unknown)?;
    let value = f32::from_le_bytes([
        entry[NAME_BYTES],
        entry[NAME_BYTES + 1],
        entry[NAME_BYTES + 2],
        entry[NAME_BYTES + 3],
    ]);
    params.set_param(name, value)
}
