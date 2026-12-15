//! Relinks the firmware when `memory.x` changes: cargo doesn't track linker scripts, so an edit
//! to the memory map alone would leave the last link's layout in the ELF.
//!
//! Stamps the build with the Lapwing commit it came from, as `LAPWING_BUILD`, which
//! the health report sends as its `firmware_version`: `just fc-diag health` names what's on the
//! board. The stamp's format is in `lapwing-sitl`'s `build/stamp.rs`, shared with SITL;
//! here it hashes the shared crates and this board's sources. Without git, it's `unknown`.

use std::path::PathBuf;

#[path = "../../crates/lapwing-sitl/build/stamp.rs"]
mod stamp;

/// What the firmware is made of, relative to the repo root: the paths the stamp hashes and
/// watches. This board's files are listed one by one to leave out its `target/`, which changes
/// on every build.
const BUILT: [&str; 7] = [
    "crates",
    "firmware/ark-fpv/src",
    "firmware/ark-fpv/build.rs",
    "firmware/ark-fpv/memory.x",
    "firmware/ark-fpv/Cargo.toml",
    "firmware/ark-fpv/Cargo.lock",
    "firmware/ark-fpv/.cargo",
];

fn main() {
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=../../crates/lapwing-sitl/build/stamp.rs");
    let manifest_dir = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap_or_default());
    let repo = manifest_dir.join("../..");
    let stamp = stamp::stamp(&repo, &BUILT).unwrap_or_else(|| "unknown".to_owned());
    println!("cargo:rustc-env=LAPWING_BUILD={stamp}");
}
