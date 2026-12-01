use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=src/v4l2_bridge.c");
    println!("cargo:rerun-if-changed=shim/vcam_shm.h");
    println!("cargo:rerun-if-changed=shim/vcam_preload.c");

    // 1. Compile V4L2 C ABI bridge linked directly into the vcam binary.
    cc::Build::new()
        .file("src/v4l2_bridge.c")
        .include("shim")
        .flag_if_supported("-O2")
        .flag_if_supported("-Wall")
        .flag_if_supported("-Wextra")
        .compile("v4l2_bridge");

    // 2. Compile zero-allocation LD_PRELOAD V4L2/sysfs hardware personality shim
    //    into <repo>/lib/libvcam_v4l2.so.
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let lib_dir = manifest_dir.join("lib");
    fs::create_dir_all(&lib_dir).expect("create lib/ directory");
    let so_path = lib_dir.join("libvcam_v4l2.so");

    let status = Command::new("gcc")
        .args([
            "-O2",
            "-std=c11",
            "-shared",
            "-fPIC",
            "-Wall",
            "-Wextra",
            "-Wno-unused-parameter",
            "-I",
            manifest_dir.join("shim").to_str().unwrap(),
            manifest_dir.join("shim/vcam_preload.c").to_str().unwrap(),
            "-o",
            so_path.to_str().unwrap(),
            "-ldl",
            "-pthread",
        ])
        .status()
        .expect("failed to invoke gcc to build libvcam_v4l2.so");

    if !status.success() {
        panic!("gcc failed building libvcam_v4l2.so with status {status}");
    }
}
