//! Puts the selected chip's linker script where the linker finds it as
//! `memory.x`, and passes the link arguments the chip needs.

use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let rp2040 = env::var_os("CARGO_FEATURE_RP2040").is_some();
    let memory = if rp2040 {
        "memory-rp2040.x"
    } else {
        "memory-rp2350.x"
    };
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy(memory, out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed={memory}");

    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    if rp2040 {
        // embassy-rp's script placing the second-stage boot loader.
        println!("cargo:rustc-link-arg-bins=-Tlink-rp.x");
    }
}
