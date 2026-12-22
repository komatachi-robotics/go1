//! MUJOCO is the directory of the Python mujoco package: headers and library.
fn main() {
    let dir = std::env::var("MUJOCO").expect("set MUJOCO to the mujoco Python package directory");
    println!("cargo:rerun-if-env-changed=MUJOCO");
    println!("cargo:rerun-if-changed=src/shim.c");
    let lib = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok()?.file_name().into_string().ok())
        .find(|n| n.starts_with("libmujoco.") && !n.contains("filament")).expect("libmujoco");
    cc::Build::new().file("src/shim.c").include(format!("{dir}/include")).opt_level(3).compile("shim");
    println!("cargo:rustc-link-arg={dir}/{lib}");
    println!("cargo:rustc-link-arg=-Wl,-rpath,{dir}");
    // The macOS library asks for itself inside a framework folder. Give it one that links to the package.
    #[cfg(target_os = "macos")]
    {
        let out = std::env::var("OUT_DIR").unwrap();
        let folder = format!("{out}/mujoco.framework/Versions/A");
        std::fs::create_dir_all(&folder).unwrap();
        let link = format!("{folder}/{lib}");
        let _ = std::fs::remove_file(&link);
        std::os::unix::fs::symlink(format!("{dir}/{lib}"), link).unwrap();
        println!("cargo:rustc-link-arg=-Wl,-rpath,{out}");
    }
}
