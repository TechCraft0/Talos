//! Generate the C message header from the Rust definitions on every build.

use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let crate_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let config = cbindgen::Config::from_file(crate_dir.join("cbindgen.toml"))
        .expect("talos-msgs: invalid cbindgen.toml");
    let include_dir = crate_dir.join("include");
    fs::create_dir_all(&include_dir).expect("talos-msgs: create include dir");

    let generated = cbindgen::Builder::new()
        .with_crate(&crate_dir)
        .with_config(config)
        .generate()
        .expect("talos-msgs: cbindgen generation failed");

    let output = include_dir.join("talos_msgs.h");
    // `write_to_file` returns false when the generated header is already up to date.
    let _updated = generated.write_to_file(&output);

    println!("cargo:rerun-if-changed=src");
    println!("cargo:rerun-if-changed=../talos-abi/src");
    println!("cargo:rerun-if-changed=../talos-abi/include/talos_abi.h");
    println!("cargo:rerun-if-changed=cbindgen.toml");
}
