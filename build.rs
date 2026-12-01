use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=src/v4l2_bridge.c");
    println!("cargo:rerun-if-changed=src/fast_render.c");
    println!("cargo:rerun-if-changed=src/gpu_render.c");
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

    // 1b. Compile AVX2+FMA C11 fast render, Lanczos-3 resampler, parallel MJPEG encoder,
    //     and headless EGL_PLATFORM_SURFACELESS_MESA OpenGL ES 3.2 GPU renderer.
    cc::Build::new()
        .file("src/fast_render.c")
        .file("src/gpu_render.c")
        .flag_if_supported("-O3")
        .flag_if_supported("-std=c11")
        .flag_if_supported("-mavx2")
        .flag_if_supported("-mfma")
        .flag_if_supported("-ffast-math")
        .flag_if_supported("-fno-stack-protector")
        .flag_if_supported("-Wall")
        .flag_if_supported("-Wextra")
        .flag_if_supported("-Wno-unused-parameter")
        .compile("fast_render");

    println!("cargo:rustc-link-lib=dl");
    println!("cargo:rustc-link-lib=m");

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
