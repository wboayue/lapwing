//! Stamps the build with the Lapwing commit it came from, as `LAPWING_BUILD`
//! (`lapwing_sitl::BUILD`), so a run's log names what flew. The stamp's format is in
//! `build/stamp.rs`; here it hashes the crates and the workspace manifest and lockfile. Outside
//! the Lapwing repo (a crates.io build) or without git, it's `unknown`.

use std::path::PathBuf;

#[path = "build/stamp.rs"]
mod stamp;

/// What a build is made of, relative to the workspace: the paths the stamp hashes and watches.
const BUILT: [&str; 3] = ["crates", "Cargo.toml", "Cargo.lock"];

fn main() {
    let manifest_dir = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap_or_default());
    let workspace = manifest_dir.join("../..");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=build/stamp.rs");
    let stamp = stamp::stamp(&workspace, &BUILT).unwrap_or_else(|| "unknown".to_owned());
    println!("cargo:rustc-env=LAPWING_BUILD={stamp}");
}
