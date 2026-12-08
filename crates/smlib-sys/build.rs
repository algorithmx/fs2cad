use std::env;
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;
use std::time::SystemTime;

/// A fatal error of this build script. `Debug` prints the message as written,
/// because that is how `main` reports it.
struct BuildError(String);

impl fmt::Debug for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

fn resolve_smlib_src(manifest_dir: &Path) -> Result<PathBuf, BuildError> {
    if let Some(val) = env::var_os("SMLIB_SRC") {
        let p = PathBuf::from(val);
        if p.join("source/SMLib/inc").is_dir() && p.join("source/SM_API/inc").is_dir() {
            return Ok(p);
        }
        return Err(BuildError(format!(
            "SMLIB_SRC={} does not contain source/SMLib/inc and source/SM_API/inc",
            p.display()
        )));
    }

    let candidates = [
        manifest_dir.join("../../third_party/usd-brep"),
        manifest_dir.join("../../../usd-brep"),
        manifest_dir.join("../../usd-brep"),
    ];
    for c in &candidates {
        if c.join("source/SMLib/inc").is_dir() && c.join("source/SM_API/inc").is_dir() {
            return Ok(fs::canonicalize(c).unwrap_or_else(|_| c.clone()));
        }
    }
    Err(BuildError(format!(
        "Could not locate usd-brep repository. Set SMLIB_SRC=/path/to/usd-brep. Checked: {:?}",
        candidates
    )))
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

fn collect_cpp_files(dir: &Path) -> Result<Vec<PathBuf>, BuildError> {
    let mut files: Vec<PathBuf> = fs::read_dir(dir)
        .map_err(|e| BuildError(format!("failed to read {}: {e}", dir.display())))?
        .filter_map(|e| e.ok().map(|ent| ent.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("cpp"))
        .collect();
    files.sort();
    Ok(files)
}

fn collect_shim_cpp_files(dir: &Path) -> Result<Vec<PathBuf>, BuildError> {
    let files = collect_cpp_files(dir)?
        .into_iter()
        .filter(|p| {
            p.file_name()
                .and_then(|s| s.to_str())
                .is_some_and(|name| name == "smlib_shim.cpp" || name.starts_with("shim_"))
        })
        .collect::<Vec<_>>();
    if files.is_empty() {
        return Err(BuildError(format!(
            "no smlib_shim.cpp or shim_*.cpp sources in {}",
            dir.display()
        )));
    }
    Ok(files)
}

fn emit_shim_rerun_if_changed(dir: &Path) -> Result<(), BuildError> {
    println!("cargo:rerun-if-changed={}", dir.display());
    let mut files: Vec<PathBuf> = fs::read_dir(dir)
        .map_err(|e| BuildError(format!("failed to read {}: {e}", dir.display())))?
        .filter_map(|e| e.ok().map(|ent| ent.path()))
        .filter(|p| {
            p.extension()
                .and_then(|s| s.to_str())
                .is_some_and(|ext| matches!(ext, "h" | "hpp" | "cpp"))
        })
        .collect();
    files.sort();
    for path in files {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    Ok(())
}

fn run_checked(cmd: &mut Command, label: &str) -> Result<(), BuildError> {
    let status = cmd
        .status()
        .map_err(|e| BuildError(format!("failed to spawn {label}: {e}")))?;
    if !status.success() {
        return Err(BuildError(format!(
            "{label} failed with exit status {status}"
        )));
    }
    Ok(())
}

struct CompileOptions<'a> {
    includes: &'a [&'a Path],
    system_includes: &'a [&'a Path],
    force_rebuild: bool,
}

fn compile_parallel(
    cxx: &str,
    ar: &str,
    name: &str,
    sources: &[PathBuf],
    base_flags: &[&str],
    out_dir: &Path,
    options: CompileOptions<'_>,
) -> Result<(), BuildError> {
    let CompileOptions {
        includes,
        system_includes,
        force_rebuild,
    } = options;

    let obj_dir = out_dir.join("objs").join(name);
    fs::create_dir_all(&obj_dir)
        .map_err(|e| BuildError(format!("create obj dir {}: {e}", obj_dir.display())))?;
    let archive = out_dir.join(format!("lib{name}.a"));

    let mut all_objs = Vec::with_capacity(sources.len());
    let mut to_compile = Vec::new();

    for cpp in sources {
        let stem = cpp
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .ok_or_else(|| BuildError(format!("{} has no file name", cpp.display())))?;
        let obj = obj_dir.join(format!("{stem}.o"));
        if force_rebuild || is_newer(cpp, &obj) {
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
        thread::scope(|scope| -> Result<(), BuildError> {
            let mut handles = Vec::new();
            for _ in 0..jobs.min(total) {
                handles.push(scope.spawn(|| loop {
                    let Some((cpp, obj)) = to_compile.get(next_idx.fetch_add(1, Ordering::Relaxed))
                    else {
                        break Ok(());
                    };
                    let mut cmd = Command::new(cxx);
                    cmd.args(base_flags);
                    for inc in includes {
                        cmd.arg("-I").arg(inc);
                    }
                    for inc in system_includes {
                        cmd.arg("-isystem").arg(inc);
                    }
                    cmd.arg("-c").arg(cpp).arg("-o").arg(obj);
                    let out = cmd
                        .output()
                        .map_err(|e| BuildError(format!("failed to run {cxx}: {e}")))?;
                    if !out.status.success() {
                        let stderr = String::from_utf8_lossy(&out.stderr);
                        let stdout = String::from_utf8_lossy(&out.stdout);
                        return Err(BuildError(format!(
                            "C++ compilation failed for {}:\n{}\n{}",
                            cpp.display(),
                            stdout,
                            stderr
                        )));
                    }
                }));
            }
            for h in handles {
                h.join()
                    .map_err(|_| BuildError(String::from("compiler thread panicked")))??;
            }
            Ok(())
        })?;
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
        run_checked(&mut cmd, &format!("ar {name}"))?;
    }
    Ok(())
}

fn main() -> Result<(), BuildError> {
    println!("cargo:rerun-if-env-changed=SMLIB_SRC");
    println!("cargo:rerun-if-env-changed=SMLIB_PREBUILT_DIR");
    println!("cargo:rerun-if-env-changed=CXX");
    println!("cargo:rerun-if-env-changed=AR");

    let manifest_dir = PathBuf::from(
        env::var_os("CARGO_MANIFEST_DIR")
            .ok_or_else(|| BuildError(String::from("CARGO_MANIFEST_DIR is not set")))?,
    );
    let out_dir = PathBuf::from(
        env::var_os("OUT_DIR").ok_or_else(|| BuildError(String::from("OUT_DIR is not set")))?,
    );
    let smlib_src = resolve_smlib_src(&manifest_dir)?;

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
        let smlib_cpps = collect_cpp_files(&smlib_cpp_dir)?;
        compile_parallel(
            &cxx,
            &ar,
            "SMLib",
            &smlib_cpps,
            &upstream_flags,
            &out_dir,
            CompileOptions {
                includes: &[&smlib_inc],
                system_includes: &[],
                force_rebuild: false,
            },
        )?;
        let sm_api_cpps = collect_cpp_files(&sm_api_cpp_dir)?;
        compile_parallel(
            &cxx,
            &ar,
            "SM_API",
            &sm_api_cpps,
            &upstream_flags,
            &out_dir,
            CompileOptions {
                includes: &[&sm_api_inc, &smlib_inc],
                system_includes: &[],
                force_rebuild: false,
            },
        )?;
    }

    // Compile the core shim and every shim_*.cpp module with strict warnings.
    let shim_inc = manifest_dir.join("csrc");
    emit_shim_rerun_if_changed(&shim_inc)?;
    let shim_cpps = collect_shim_cpp_files(&shim_inc)?;
    let shim_flags: Vec<&str> = core_defines
        .iter()
        .copied()
        .chain(["-Wall", "-Wextra", "-Wshadow"])
        .collect();
    compile_parallel(
        &cxx,
        &ar,
        "smlib_shim",
        &shim_cpps,
        &shim_flags,
        &out_dir,
        CompileOptions {
            includes: &[&shim_inc],
            system_includes: &[&sm_api_inc, &smlib_inc],
            force_rebuild: true,
        },
    )?;

    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=smlib_shim");
    println!("cargo:rustc-link-lib=static=SM_API");
    println!("cargo:rustc-link-lib=static=SMLib");
    println!("cargo:rustc-link-lib=stdc++");
    println!("cargo:rustc-link-lib=m");
    Ok(())
}
