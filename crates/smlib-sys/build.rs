use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;
use std::time::SystemTime;

fn resolve_smlib_src(manifest_dir: &Path) -> PathBuf {
    if let Some(val) = env::var_os("SMLIB_SRC") {
        let p = PathBuf::from(val);
        if p.join("source/SMLib/inc").is_dir() && p.join("source/SM_API/inc").is_dir() {
            return p;
        }
        panic!(
            "SMLIB_SRC={} does not contain source/SMLib/inc and source/SM_API/inc",
            p.display()
        );
    }

    let candidates = [
        manifest_dir.join("../../third_party/usd-brep"),
        manifest_dir.join("../../../usd-brep"),
        manifest_dir.join("../../usd-brep"),
    ];
    for c in &candidates {
        if c.join("source/SMLib/inc").is_dir() && c.join("source/SM_API/inc").is_dir() {
            return fs::canonicalize(c).unwrap_or_else(|_| c.clone());
        }
    }
    panic!(
        "Could not locate usd-brep repository. Set SMLIB_SRC=/path/to/usd-brep. Checked: {:?}",
        candidates
    );
}

fn modified_time(path: &Path) -> Option<SystemTime> {
    fs::metadata(path).ok().and_then(|m| m.modified().ok())
}

fn is_newer(src: &Path, obj: &Path) -> bool {
    match (modified_time(src), modified_time(obj)) {
        (Some(s), Some(o)) => s > o,
        _ => true,
    }
}

fn collect_cpp_files(dir: &Path) -> Vec<PathBuf> {
    let mut files: Vec<PathBuf> = fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("failed to read {}: {e}", dir.display()))
        .filter_map(|e| e.ok().map(|ent| ent.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("cpp"))
        .collect();
    files.sort();
    files
}

fn run_checked(cmd: &mut Command, label: &str) {
    let status = cmd
        .status()
        .unwrap_or_else(|e| panic!("failed to spawn {label}: {e}"));
    if !status.success() {
        panic!("{label} failed with exit status {status}");
    }
}

fn compile_parallel(
    cxx: &str,
    ar: &str,
    name: &str,
    src_dir: &Path,
    includes: &[&Path],
    base_flags: &[&str],
    out_dir: &Path,
) {
    let obj_dir = out_dir.join("objs").join(name);
    fs::create_dir_all(&obj_dir).expect("create obj dir");
    let archive = out_dir.join(format!("lib{name}.a"));

    let cpps = collect_cpp_files(src_dir);
    let mut all_objs = Vec::with_capacity(cpps.len());
    let mut to_compile = Vec::new();

    for cpp in cpps {
        let stem = cpp.file_stem().unwrap().to_string_lossy().into_owned();
        let obj = obj_dir.join(format!("{stem}.o"));
        if is_newer(&cpp, &obj) {
            to_compile.push((cpp, obj.clone()));
        }
        all_objs.push(obj);
    }

    let archive_stale = !archive.exists() || !to_compile.is_empty();

    if !to_compile.is_empty() {
        let jobs = env::var("NUM_JOBS")
            .ok()
            .and_then(|s| s.parse::<usize>().ok())
            .filter(|&n| n > 0)
            .unwrap_or_else(|| {
                thread::available_parallelism()
                    .map(|n| n.get())
                    .unwrap_or(4)
            });

        let next_idx = AtomicUsize::new(0);
        let total = to_compile.len();
        thread::scope(|scope| {
            let mut handles = Vec::new();
            for _ in 0..jobs.min(total) {
                handles.push(scope.spawn(|| loop {
                    let i = next_idx.fetch_add(1, Ordering::Relaxed);
                    if i >= total {
                        break;
                    }
                    let (ref cpp, ref obj) = to_compile[i];
                    let mut cmd = Command::new(cxx);
                    cmd.args(base_flags);
                    for inc in includes {
                        cmd.arg("-I").arg(inc);
                    }
                    cmd.arg("-c").arg(cpp).arg("-o").arg(obj);
                    let out = cmd
                        .output()
                        .unwrap_or_else(|e| panic!("failed to run {cxx}: {e}"));
                    if !out.status.success() {
                        let stderr = String::from_utf8_lossy(&out.stderr);
                        let stdout = String::from_utf8_lossy(&out.stdout);
                        panic!(
                            "C++ compilation failed for {}:\n{}\n{}",
                            cpp.display(),
                            stdout,
                            stderr
                        );
                    }
                }));
            }
            for h in handles {
                h.join().expect("compiler thread panicked");
            }
        });
    }

    if archive_stale {
        if archive.exists() {
            let _ = fs::remove_file(&archive);
        }
        let mut cmd = Command::new(ar);
        cmd.arg("rcs").arg(&archive);
        for obj in &all_objs {
            cmd.arg(obj);
        }
        run_checked(&mut cmd, &format!("ar {name}"));
    }
}

fn main() {
    println!("cargo:rerun-if-env-changed=SMLIB_SRC");
    println!("cargo:rerun-if-env-changed=SMLIB_PREBUILT_DIR");
    println!("cargo:rerun-if-env-changed=CXX");
    println!("cargo:rerun-if-env-changed=AR");
    println!("cargo:rerun-if-changed=csrc/smlib_shim.h");
    println!("cargo:rerun-if-changed=csrc/smlib_shim.cpp");

    let manifest_dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let smlib_src = resolve_smlib_src(&manifest_dir);

    let smlib_inc = smlib_src.join("source/SMLib/inc");
    let sm_api_inc = smlib_src.join("source/SM_API/inc");
    let smlib_cpp_dir = smlib_src.join("source/SMLib/src");
    let sm_api_cpp_dir = smlib_src.join("source/SM_API/src");

    let cxx = env::var("CXX").unwrap_or_else(|_| "c++".to_string());
    let ar = env::var("AR").unwrap_or_else(|_| "ar".to_string());

    let core_defines = [
        "-std=c++17",
        "-O2",
        "-fPIC",
        "-ffp-contract=off",
        "-D_GLIBCXX_USE_CXX11_ABI=1",
        "-DSM_API_EXPORTS",
        "-DNDEBUG",
        "-DNOMINMAX",
        "-DSM_NO_DEBUG_CODE",
        "-DSM_NO_GFX_OUTPUT_CODE",
    ];

    let upstream_flags: Vec<&str> = core_defines
        .iter()
        .copied()
        .chain([
            "-Wno-write-strings",
            "-Wno-template-id-cdtor",
            "-Wno-maybe-uninitialized",
            "-Wno-unused-parameter",
            "-Wno-deprecated-declarations",
        ])
        .collect();

    let mut using_prebuilt = false;
    if let Some(prebuilt) = env::var_os("SMLIB_PREBUILT_DIR") {
        let p = PathBuf::from(prebuilt);
        if p.join("libSMLib.a").is_file() && p.join("libSM_API.a").is_file() {
            println!("cargo:rustc-link-search=native={}", p.display());
            using_prebuilt = true;
        } else {
            println!(
                "cargo:warning=SMLIB_PREBUILT_DIR={} missing libSMLib.a/libSM_API.a; compiling into OUT_DIR",
                p.display()
            );
        }
    }

    if !using_prebuilt {
        compile_parallel(
            &cxx,
            &ar,
            "SMLib",
            &smlib_cpp_dir,
            &[&smlib_inc],
            &upstream_flags,
            &out_dir,
        );
        compile_parallel(
            &cxx,
            &ar,
            "SM_API",
            &sm_api_cpp_dir,
            &[&sm_api_inc, &smlib_inc],
            &upstream_flags,
            &out_dir,
        );
    }

    // Compile our thin extern "C" shim with strict warnings and upstream headers as -isystem.
    let shim_cpp = manifest_dir.join("csrc/smlib_shim.cpp");
    let shim_inc = manifest_dir.join("csrc");
    let shim_obj = out_dir.join("smlib_shim.o");
    let shim_lib = out_dir.join("libsmlib_shim.a");

    let mut cmd = Command::new(&cxx);
    cmd.args(core_defines)
        .args(["-Wall", "-Wextra", "-Wshadow"])
        .arg("-I")
        .arg(&shim_inc)
        .arg("-isystem")
        .arg(&sm_api_inc)
        .arg("-isystem")
        .arg(&smlib_inc)
        .arg("-c")
        .arg(&shim_cpp)
        .arg("-o")
        .arg(&shim_obj);
    run_checked(&mut cmd, "compile smlib_shim.cpp");

    if shim_lib.exists() {
        let _ = fs::remove_file(&shim_lib);
    }
    let mut ar_cmd = Command::new(&ar);
    ar_cmd.arg("rcs").arg(&shim_lib).arg(&shim_obj);
    run_checked(&mut ar_cmd, "ar smlib_shim");

    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=smlib_shim");
    println!("cargo:rustc-link-lib=static=SM_API");
    println!("cargo:rustc-link-lib=static=SMLib");
    println!("cargo:rustc-link-lib=stdc++");
    println!("cargo:rustc-link-lib=m");
}
