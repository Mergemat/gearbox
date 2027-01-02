use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

fn watch_blood_files(dir: &Path) {
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    for entry in rd.flatten() {
        let p = entry.path();
        if p.is_dir() {
            let name = p.file_name().and_then(|s| s.to_str()).unwrap_or("");
            if matches!(name, "target" | ".git" | "node_modules") {
                continue;
            }
            watch_blood_files(&p);
        } else if p.extension().and_then(|s| s.to_str()) == Some("blood") {
            println!("cargo:rerun-if-changed={}", p.display());
        }
    }
}

fn main() {
    println!("cargo:rerun-if-env-changed=GEARBOX_FFI_PREBUILT");
    println!("cargo:rerun-if-env-changed=BLOOD_BIN");
    println!("cargo:rerun-if-env-changed=BLOOD_CPU");
    println!("cargo:rerun-if-env-changed=BLOOD_LTO");
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let workspace_dir = manifest_dir.parent().unwrap().parent().unwrap();
    watch_blood_files(&workspace_dir.join("packages"));

    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());
    let lib_path = out_dir.join("libgearbox.a");
    let header_path = out_dir.join("gearbox.h");

    // Reuse prebuilt packages/ffi/libgearbox.a if present and newer, or build directly with `blood`.
    let prebuilt = manifest_dir.join("libgearbox.a");
    let use_prebuilt = env::var_os("GEARBOX_FFI_PREBUILT").is_some() && prebuilt.is_file();
    if use_prebuilt {
        println!("cargo:rustc-link-search=native={}", manifest_dir.display());
    } else {
        let blood = env::var("BLOOD_BIN").unwrap_or_else(|_| {
            let local = PathBuf::from(env::var("HOME").unwrap_or_default()).join(".local/bin/blood");
            if local.is_file() {
                local.display().to_string()
            } else {
                "blood".to_string()
            }
        });
        let status = Command::new(&blood)
            .current_dir(workspace_dir)
            .args([
                "build",
                "ffi",
                "--release",
                "--opt",
                "3",
                "--lto",
                "thin",
                "--emit",
                "staticlib",
                "--emit-header",
                header_path.to_str().unwrap(),
                "-o",
                lib_path.to_str().unwrap(),
            ])
            .status()
            .unwrap_or_else(|e| panic!("failed to invoke blood compiler `{blood}`: {e}"));
        assert!(status.success(), "blood build ffi --emit staticlib failed with {status}");
        println!("cargo:rustc-link-search=native={}", out_dir.display());
    }

    println!("cargo:rustc-link-lib=static=gearbox");
    #[cfg(target_os = "macos")]
    {
        println!("cargo:rustc-link-lib=framework=CoreFoundation");
        println!("cargo:rustc-link-lib=framework=Security");
        println!("cargo:rustc-link-lib=framework=SystemConfiguration");
    }
    #[cfg(target_os = "linux")]
    {
        println!("cargo:rustc-link-lib=pthread");
        println!("cargo:rustc-link-lib=dl");
        println!("cargo:rustc-link-lib=m");
    }
}
