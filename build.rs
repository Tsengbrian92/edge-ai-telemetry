use std::{env, path::PathBuf, process::Command};
fn main() {
    println!("cargo:rerun-if-changed=native/telemetry.c");
    println!("cargo:rerun-if-env-changed=UAV_DDS_PREFIX");
    if env::var_os("CARGO_FEATURE_NATIVE_DDS").is_none() {
        return;
    }
    let prefix = PathBuf::from(
        env::var("UAV_DDS_PREFIX")
            .expect("Set UAV_DDS_PREFIX to uav_interfaces installation prefix"),
    );
    let ros = PathBuf::from(env::var("ROS_PREFIX").unwrap_or("/opt/ros/lyrical".into()));
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    let mut c = Command::new("cc");
    c.args([
        "-c",
        "-fPIC",
        "-Wall",
        "-Wextra",
        "native/telemetry.c",
        "-o",
    ])
    .arg(out.join("telemetry.o"));
    for dir in std::fs::read_dir(ros.join("include")).unwrap() {
        let d = dir.unwrap().path();
        if d.is_dir() {
            c.arg("-I").arg(d);
        }
    }
    c.arg("-I").arg(prefix.join("include/uav_interfaces"));
    assert!(
        c.status().unwrap().success(),
        "native DDS C compilation failed"
    );
    assert!(Command::new("ar")
        .arg("rcs")
        .arg(out.join("libuav_native.a"))
        .arg(out.join("telemetry.o"))
        .status()
        .unwrap()
        .success());
    println!("cargo:rustc-link-search=native={}", out.display());
    for path in [ros.join("lib"), prefix.join("lib")] {
        println!("cargo:rustc-link-search=native={}", path.display());
        println!("cargo:rustc-link-arg=-Wl,-rpath,{}", path.display());
    }
    println!("cargo:rustc-link-lib=static=uav_native");
    for lib in [
        "rcl",
        "rcutils",
        "rmw",
        "rosidl_runtime_c",
        "uav_interfaces__rosidl_generator_c",
        "uav_interfaces__rosidl_typesupport_c",
    ] {
        println!("cargo:rustc-link-lib={lib}");
    }
}
