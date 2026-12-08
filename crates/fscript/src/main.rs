//! `fscript` — command-line front end for the FeatureScript parser.
//!
//! ```text
//! fscript check <path>...          parse files / directories, report failures
//! fscript dump <file> [--json]     print the AST
//! fscript tokens <file>            print the token stream
//! fscript stats <path>...          summarize declarations across files
//! fscript eval --std <dir> [-m module.fs] <expr>   evaluate an expression against the std library
//! fscript std-check --std <dir> [--verbose]        load the std library, evaluate every constant
//! fscript build <input.json | main.fs> --out <dir> build geometry in isolated workers
//! fscript worker [--job <spec.json>]               execute one worker job
//! fscript diff <ours.json> <ref.json>              compare all verification metrics
//! ```

use fs_syntax::ast::{ItemKind, Module};
use fs_syntax::lexer::Lexer;
use fs_syntax::parse_module;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

fn main() -> ExitCode {
    // Piping into `head` closes stdout early; that is not an error worth a panic.
    #[cfg(unix)]
    unsafe {
        extern "C" {
            fn signal(sig: i32, handler: usize) -> usize;
        }
        signal(13 /* SIGPIPE */, 0 /* SIG_DFL */);
    }
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(cmd) = args.first() else {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    };
    let rest = args.get(1..).unwrap_or(&[]);
    if cmd == "worker" {
        return worker_command(rest);
    }
    if cmd == "build" {
        if rest.iter().any(|arg| arg.ends_with(".json")) {
            return manifest_build_command(rest);
        }
        return legacy_build_command(rest);
    }
    let result = match cmd.as_str() {
        "check" => check(rest),
        "dump" => dump(rest),
        "tokens" => tokens(rest),
        "stats" => stats(rest),
        "eval" => eval(rest),
        "std-check" => std_check(rest),
        "diff" => diff(rest),
        "-h" | "--help" | "help" => {
            println!("{USAGE}");
            Ok(true)
        }
        other => {
            eprintln!("unknown command `{other}`\n{USAGE}");
            Ok(false)
        }
    };
    match result {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::from(2)
        }
    }
}

const USAGE: &str = "usage:
  fscript check <path>...          parse files/directories, report failures (exit 1 if any)
  fscript dump <file> [--json]     print the AST (Rust Debug, or JSON with --json)
  fscript tokens <file>            print the token stream
  fscript stats <path>...          count declarations across files
  fscript eval --std <dir> [-m <module.fs>] <expr>
                                   evaluate <expr> in a std-library module's scope (default geometry.fs)
  fscript std-check --std <dir> [--verbose]
                                   load the whole std library and evaluate every top-level constant
  fscript build --smb <file>[:<name>]... --out <dir> [--step] [--stl] [--report]
                                   [--reproducible] [--keep-smb] [--smlib2step <bin>]
                                   export .smb bodies to STEP AP242, binary STL and report.json
  fscript build <input.json | main.fs> --out <dir> [--std <dir>] [--config <name|all>]
                                   [--step] [--stl] [--gltf] [--report] [--reproducible] [--jobs <N>]
  fscript build --fs <main.fs> --std <dir> [--name <name>] --out <dir> [--step] [--stl]
                                   [--gltf] [--report] [--reproducible] [--keep-smb] [--smlib2step <bin>]
  fscript worker [--job <spec.json>] read one worker job from a file or stdin
  fscript diff <ours.json> <ref.json> [--step <ours.step>] [--stl-ours <a> --stl-ref <b>]
                                   [--json <out.json>] [--html <out.html>] [--smlib2step <bin>]" ;

/// A `usize` as an `f64`, rounded to nearest like the `as` cast.
fn to_f64(n: usize) -> f64 {
    // Split at 2^32 so each half converts exactly; the single final addition
    // rounds once.
    f64::from(u32::try_from(n.checked_shr(32).unwrap_or(0)).unwrap_or(0)) * 4294967296.0
        + f64::from(u32::try_from(n & 0xffff_ffff).unwrap_or(0))
}

/// Expand files and directories into a sorted list of `.fs` files.
fn collect_files(paths: &[String]) -> std::io::Result<Vec<PathBuf>> {
    let mut out = Vec::new();
    for p in paths {
        let path = Path::new(p);
        if path.is_dir() {
            walk_dir(path, &mut out)?;
        } else {
            out.push(path.to_path_buf());
        }
    }
    out.sort();
    Ok(out)
}

fn walk_dir(dir: &Path, out: &mut Vec<PathBuf>) -> std::io::Result<()> {
    for entry in std::fs::read_dir(dir)? {
        let entry = entry?;
        let path = entry.path();
        if path.is_dir() {
            if entry.file_name() != ".git" {
                walk_dir(&path, out)?;
            }
        } else if path.extension().is_some_and(|e| e == "fs") {
            out.push(path);
        }
    }
    Ok(())
}

fn read(path: &Path) -> std::io::Result<String> {
    std::fs::read_to_string(path)
}

fn check(paths: &[String]) -> std::io::Result<bool> {
    if paths.is_empty() {
        eprintln!("check: no paths given");
        return Ok(false);
    }
    let files = collect_files(paths)?;
    let mut failed = 0usize;
    let start = std::time::Instant::now();
    let mut bytes = 0usize;
    for file in &files {
        let src = read(file)?;
        bytes = bytes.saturating_add(src.len());
        if let Err(e) = parse_module(&src) {
            failed = failed.saturating_add(1);
            eprintln!("{}", e.render(&file.display().to_string(), &src));
        }
    }
    let elapsed = start.elapsed();
    println!(
        "{} files, {} ok, {} failed ({:.1} KB in {:.0} ms)",
        files.len(),
        files.len().saturating_sub(failed),
        failed,
        to_f64(bytes) / 1024.0,
        elapsed.as_secs_f64() * 1000.0
    );
    Ok(failed == 0)
}

fn dump(args: &[String]) -> std::io::Result<bool> {
    let json = args.iter().any(|a| a == "--json");
    let Some(file) = args.iter().find(|a| !a.starts_with("--")) else {
        eprintln!("dump: expected a file");
        return Ok(false);
    };
    let src = read(Path::new(file))?;
    match parse_module(&src) {
        Ok(module) => {
            if json {
                let json = serde_json::to_string_pretty(&module).map_err(std::io::Error::other)?;
                println!("{json}");
            } else {
                println!("{module:#?}");
            }
            Ok(true)
        }
        Err(e) => {
            eprintln!("{}", e.render(file, &src));
            Ok(false)
        }
    }
}

fn tokens(args: &[String]) -> std::io::Result<bool> {
    let Some(file) = args.first() else {
        eprintln!("tokens: expected a file");
        return Ok(false);
    };
    let src = read(Path::new(file))?;
    let index = fs_syntax::LineIndex::new(&src);
    match Lexer::new(&src).tokenize() {
        Ok(toks) => {
            for t in toks {
                println!(
                    "{:>6}  {:?}",
                    index.line_col(t.span.start).to_string(),
                    t.kind
                );
            }
            Ok(true)
        }
        Err(e) => {
            eprintln!("{}", e.render(file, &src));
            Ok(false)
        }
    }
}

fn stats(paths: &[String]) -> std::io::Result<bool> {
    let files = collect_files(paths)?;
    let mut counts: BTreeMap<&'static str, usize> = BTreeMap::new();
    let mut exported = 0usize;
    let mut failed = 0usize;
    let mut imports: BTreeMap<String, usize> = BTreeMap::new();
    for file in &files {
        let src = read(file)?;
        let module: Module = match parse_module(&src) {
            Ok(m) => m,
            Err(_) => {
                failed = failed.saturating_add(1);
                continue;
            }
        };
        for item in &module.items {
            let key = match &item.kind {
                ItemKind::Import(i) => {
                    if let Some(p) = i.path() {
                        let imported = imports.entry(p.to_string()).or_default();
                        *imported = imported.saturating_add(1);
                    }
                    "import"
                }
                ItemKind::Function(_) => "function",
                ItemKind::Predicate(_) => "predicate",
                ItemKind::Operator(_) => "operator",
                ItemKind::Type(_) => "type",
                ItemKind::Enum(_) => "enum",
                ItemKind::Const(_) => "const",
                ItemKind::Var(_) => "var",
            };
            let count = counts.entry(key).or_default();
            *count = count.saturating_add(1);
            if item.export {
                exported = exported.saturating_add(1);
            }
        }
    }
    println!("files: {} ({} failed to parse)", files.len(), failed);
    for (k, n) in &counts {
        println!("{k:>10}: {n}");
    }
    println!("  exported: {exported}");
    let mut top: Vec<_> = imports.into_iter().collect();
    top.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    println!("most imported modules:");
    for (p, n) in top.iter().take(10) {
        println!("{n:>6}  {p}");
    }
    Ok(failed == 0)
}

/// `--std <dir>` plus remaining positional arguments.
fn std_args(args: &[String]) -> Result<(String, Vec<String>, Vec<String>), String> {
    let mut std = None;
    let mut positional = Vec::new();
    let mut flags = Vec::new();
    let mut i = 0;
    while i < args.len() {
        let Some(arg) = args.get(i).map(String::as_str) else {
            break;
        };
        match arg {
            "--std" => {
                std = args.get(i.saturating_add(1)).cloned();
                i = i.saturating_add(2);
            }
            f if f.starts_with('-') && f != "-m" => {
                flags.push(f.to_string());
                i = i.saturating_add(1);
            }
            "-m" => {
                flags.push(format!(
                    "-m={}",
                    args.get(i.saturating_add(1)).cloned().unwrap_or_default()
                ));
                i = i.saturating_add(2);
            }
            other => {
                positional.push(other.to_string());
                i = i.saturating_add(1);
            }
        }
    }
    let std = std.ok_or("missing --std <dir> (a checkout of the Onshape std library)")?;
    Ok((std, positional, flags))
}

fn eval(args: &[String]) -> std::io::Result<bool> {
    let (std, positional, flags) = match std_args(args) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("eval: {e}");
            return Ok(false);
        }
    };
    let module = flags
        .iter()
        .find_map(|f| f.strip_prefix("-m="))
        .map(|m| {
            if m.contains('/') {
                m.to_string()
            } else {
                format!("onshape/std/{m}")
            }
        })
        .unwrap_or_else(|| "onshape/std/geometry.fs".to_string());
    let expr = positional.join(" ");
    let mut interp = fs_interp::Interp::with_std_dir(&std);
    let m = match interp.load_module(&module) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("load failed: {e}");
            return Ok(false);
        }
    };
    match interp.eval_in(&m, &expr) {
        Ok(v) => {
            println!("{v}");
            Ok(true)
        }
        Err(e) => {
            eprintln!("error: {e}");
            Ok(false)
        }
    }
}

fn std_check(args: &[String]) -> std::io::Result<bool> {
    let (std, _, flags) = match std_args(args) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("std-check: {e}");
            return Ok(false);
        }
    };
    let verbose = flags.iter().any(|f| f == "--verbose" || f == "-v");
    let mut interp = fs_interp::Interp::with_std_dir(&std);
    let start = std::time::Instant::now();
    if let Err(e) = interp.load_module("onshape/std/geometry.fs") {
        eprintln!("load failed: {e}");
        return Ok(false);
    }
    let modules = interp.modules();
    let load_time = start.elapsed();
    let mut total = 0usize;
    let mut by_kind: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for m in &modules {
        total = total.saturating_add(
            m.globals
                .borrow()
                .values()
                .filter(|s| s.lazy.is_some())
                .count(),
        );
        for (name, err) in interp.force_all_globals(m) {
            let kind = match &err.kind {
                fs_interp::ErrorKind::Unimplemented(b) => format!("unimplemented {b}"),
                fs_interp::ErrorKind::Thrown(_) => "thrown".to_string(),
                fs_interp::ErrorKind::Precondition(_) => "precondition".to_string(),
                fs_interp::ErrorKind::Type(_) => "type".to_string(),
                fs_interp::ErrorKind::Name(_) => "name".to_string(),
                fs_interp::ErrorKind::Load(_) => "load".to_string(),
                fs_interp::ErrorKind::Runtime(_) => "runtime".to_string(),
            };
            let short = m.path.trim_start_matches("onshape/std/");
            by_kind.entry(kind).or_default().push(if verbose {
                format!("{short}:{name}: {err}")
            } else {
                format!("{short}:{name}")
            });
        }
    }
    let failed: usize = by_kind.values().map(|v| v.len()).sum();
    println!(
        "{} modules loaded in {:.0} ms; {} constants, {} evaluated, {} failed",
        modules.len(),
        load_time.as_secs_f64() * 1000.0,
        total,
        total.saturating_sub(failed),
        failed
    );
    for (kind, names) in &by_kind {
        println!("\n[{kind}] ({})", names.len());
        for n in names {
            println!("  {n}");
        }
    }
    Ok(true)
}

// ---- build / diff (M0.5: export & verification spike) ----------------------

fn io_other<E>(e: E) -> std::io::Error
where
    E: Into<Box<dyn std::error::Error + Send + Sync>>,
{
    std::io::Error::other(e)
}

fn build(args: &[String]) -> std::io::Result<bool> {
    use fs_export::BrepExporter;
    let mut smb_inputs: Vec<(PathBuf, String)> = Vec::new();
    let mut fs_main: Option<PathBuf> = None;
    let mut std_dir: Option<PathBuf> = None;
    let mut name: Option<String> = None;
    let mut out_dir: Option<PathBuf> = None;
    let mut tool: Option<PathBuf> = None;
    let mut do_step = false;
    let mut do_stl = false;
    let mut do_gltf = false;
    let mut do_report = false;
    let mut reproducible = false;
    let mut keep_smb = false;

    let mut i = 0_usize;
    while i < args.len() {
        let Some(arg) = args.get(i).map(String::as_str) else {
            break;
        };
        match arg {
            "--smb" => {
                let Some(v) = args.get(i.saturating_add(1)) else {
                    eprintln!("build: --smb needs a path");
                    return Ok(false);
                };
                let (path, name) = match v.split_once(':') {
                    Some((p, n)) => (PathBuf::from(p), n.to_string()),
                    None => {
                        let p = PathBuf::from(v);
                        let n = p
                            .file_stem()
                            .map(|s| s.to_string_lossy().into_owned())
                            .unwrap_or_else(|| "part".to_string());
                        (p, n)
                    }
                };
                smb_inputs.push((path, name));
                i = i.saturating_add(2);
            }
            "--out" => {
                let Some(v) = args.get(i.saturating_add(1)) else {
                    eprintln!("build: --out needs a directory");
                    return Ok(false);
                };
                out_dir = Some(PathBuf::from(v));
                i = i.saturating_add(2);
            }
            "--smlib2step" => {
                let Some(v) = args.get(i.saturating_add(1)) else {
                    eprintln!("build: --smlib2step needs a path");
                    return Ok(false);
                };
                tool = Some(PathBuf::from(v));
                i = i.saturating_add(2);
            }
            "--fs" => {
                let Some(v) = args.get(i.saturating_add(1)) else {
                    eprintln!("build: --fs needs <main.fs>");
                    return Ok(false);
                };
                fs_main = Some(PathBuf::from(v));
                i = i.saturating_add(2);
            }
            "--std" => {
                let Some(v) = args.get(i.saturating_add(1)) else {
                    eprintln!("build: --std needs <dir>");
                    return Ok(false);
                };
                std_dir = Some(PathBuf::from(v));
                i = i.saturating_add(2);
            }
            "--name" => {
                let Some(v) = args.get(i.saturating_add(1)) else {
                    eprintln!("build: --name needs a value");
                    return Ok(false);
                };
                name = Some(v.clone());
                i = i.saturating_add(2);
            }
            "--step" => {
                do_step = true;
                i = i.saturating_add(1);
            }
            "--stl" => {
                do_stl = true;
                i = i.saturating_add(1);
            }
            "--gltf" => {
                do_gltf = true;
                i = i.saturating_add(1);
            }
            "--report" => {
                do_report = true;
                i = i.saturating_add(1);
            }
            "--reproducible" => {
                reproducible = true;
                i = i.saturating_add(1);
            }
            "--keep-smb" => {
                keep_smb = true;
                i = i.saturating_add(1);
            }
            other if other.ends_with(".fs") && fs_main.is_none() && smb_inputs.is_empty() => {
                fs_main = Some(PathBuf::from(other));
                i = i.saturating_add(1);
            }
            other => {
                eprintln!("build: unknown argument `{other}`");
                return Ok(false);
            }
        }
    }

    if smb_inputs.is_empty() && fs_main.is_none() {
        eprintln!("build: an input is required: --smb <file>..., or --fs <main.fs> --std <dir>");
        return Ok(false);
    }
    if !smb_inputs.is_empty() && fs_main.is_some() {
        eprintln!("build: --smb and --fs are exclusive input forms");
        return Ok(false);
    }
    if fs_main.is_some() && std_dir.is_none() {
        eprintln!("build: --fs needs --std <dir> (a checkout of the Onshape std library)");
        return Ok(false);
    }
    if !do_step && !do_stl && !do_gltf && !do_report {
        eprintln!("build: nothing to do; pass --step, --stl, --gltf and/or --report");
        return Ok(false);
    }
    let Some(out_dir) = out_dir else {
        eprintln!("build: --out <dir> is required");
        return Ok(false);
    };
    std::fs::create_dir_all(&out_dir)?;

    let opts = fs_export::ExportOptions {
        reproducible,
        keep_smb,
    };
    if let Some(main_fs) = fs_main {
        let std = std_dir
            .as_deref()
            .ok_or_else(|| std::io::Error::other("build: --fs needs --std"))?;
        let name = name.unwrap_or_else(|| {
            main_fs
                .file_stem()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_else(|| "part".to_string())
        });
        return build_fs(
            &main_fs,
            std,
            &name,
            &out_dir,
            &opts,
            tool.as_deref(),
            do_step,
            do_stl,
            do_gltf,
            do_report,
        )
        .map_err(std::io::Error::other);
    }
    for (path, name) in &smb_inputs {
        let mut brep = smlib::SmBrep::load_smb(path, false, true).map_err(io_other)?;
        if do_step {
            let exporter = fs_export::StepExporter { tool: tool.clone() };
            for artifact in exporter
                .export(&mut brep, name, &out_dir, &opts)
                .map_err(io_other)?
            {
                println!("{name}: {}", artifact_name(&artifact));
            }
        }
        if do_stl {
            let exporter = fs_export::StlExporter;
            for artifact in exporter
                .export(&mut brep, name, &out_dir, &opts)
                .map_err(io_other)?
            {
                println!("{name}: {}", artifact_name(&artifact));
            }
        }
        if do_gltf {
            let exporter = fs_export::GltfExporter::default();
            for artifact in exporter
                .export(&mut brep, name, &out_dir, &opts)
                .map_err(io_other)?
            {
                println!("{name}: {}", artifact_name(&artifact));
            }
        }
        if do_report {
            let exporter = fs_export::report::ReportExporter::default();
            for artifact in exporter
                .export(&mut brep, name, &out_dir, &opts)
                .map_err(io_other)?
            {
                println!("{name}: {}", artifact_name(&artifact));
            }
        }
    }
    Ok(true)
}

/// The end-to-end path (M0.G): a FeatureScript `build(context)` runs on the
/// kernel against the real standard library, and every solid body it makes is
/// exported. A failed build aborts its open features and reports the error.
#[allow(clippy::too_many_arguments, reason = "one call site, explicit flags")]
fn build_fs(
    main_fs: &Path,
    std: &Path,
    name: &str,
    out_dir: &Path,
    opts: &fs_export::ExportOptions,
    tool: Option<&Path>,
    do_step: bool,
    do_stl: bool,
    do_gltf: bool,
    do_report: bool,
) -> Result<bool, String> {
    use fs_export::BrepExporter;
    let src = read(main_fs).map_err(|e| e.to_string())?;
    let mut loader = fs_interp::MemoryLoader::default();
    loader.modules.insert("main.fs".to_string(), src);
    loader.fallback = Some(Box::new(fs_interp::DirLoader {
        root: std.to_path_buf(),
    }));
    let mut interp =
        fs_interp::Interp::new(Box::new(fs_kernel::CadKernel::new()), Box::new(loader));
    let module = interp.load_module("main.fs").map_err(|e| e.to_string())?;
    let ctx_value = interp
        .eval_in(&module, "newContextWithDefaults()")
        .map_err(|e| e.to_string())?;
    let build = interp
        .eval_in(&module, "build")
        .map_err(|e| e.to_string())?;
    let result = interp.call(&build, vec![ctx_value.clone()]);
    let Some(kernel) = interp
        .kernel
        .as_any()
        .downcast_ref::<fs_kernel::CadKernel>()
    else {
        return Err("the interpreter does not host the CAD kernel".to_string());
    };
    let Some(ctx) = ctx_value.as_native::<fs_kernel::CadContext>() else {
        return Err("newContextWithDefaults did not return a Context".to_string());
    };
    if let Err(error) = result {
        // M0.G: a failed build rolls its open features back before reporting.
        kernel.abort_open_features(ctx);
        return Err(format!("build failed: {error}"));
    }

    let mut parts: Vec<fs_export::PartReport> = Vec::new();
    let mut solid_index = 0_usize;
    for body_id in ctx.body_ids() {
        let Some(fs_kernel::BodyKind::Solid) = ctx.body_kind(body_id) else {
            continue;
        };
        let part_name = if solid_index == 0 {
            name.to_string()
        } else {
            format!("{name}_{solid_index}")
        };
        let Some(cloned) = ctx.with_brep(body_id, |b| b.try_clone()) else {
            return Err("a body disappeared during export".to_string());
        };
        let mut brep = cloned.map_err(|e| e.to_string())?;
        if do_step {
            let exporter = fs_export::StepExporter {
                tool: tool.map(Path::to_path_buf),
            };
            for artifact in exporter
                .export(&mut brep, &part_name, out_dir, opts)
                .map_err(|e| e.to_string())?
            {
                println!("{part_name}: {}", artifact_name(&artifact));
            }
        }
        if do_stl {
            let exporter = fs_export::StlExporter;
            for artifact in exporter
                .export(&mut brep, &part_name, out_dir, opts)
                .map_err(|e| e.to_string())?
            {
                println!("{part_name}: {}", artifact_name(&artifact));
            }
        }
        if do_gltf {
            let exporter = fs_export::GltfExporter::default();
            for artifact in exporter
                .export(&mut brep, &part_name, out_dir, opts)
                .map_err(|e| e.to_string())?
            {
                println!("{part_name}: {}", artifact_name(&artifact));
            }
        }
        if do_report {
            let part = fs_export::PartReport::from_brep(&mut brep, &part_name, 1.0e-6)
                .map_err(|e| e.to_string())?;
            parts.push(part);
        }
        solid_index = solid_index.saturating_add(1);
    }
    if solid_index == 0 {
        return Err("the build produced no solid body".to_string());
    }
    if do_report {
        let report = fs_export::Report {
            schema: fs_export::report::REPORT_SCHEMA.to_string(),
            parts,
            features: Vec::new(),
            stubs_used: kernel.stubs_used().into_iter().collect(),
            variables: BTreeMap::new(),
        };
        let path = out_dir.join(format!("{name}.report.json"));
        report.write(&path).map_err(|e| e.to_string())?;
        println!("{name}: REPORT {}", path.display());
    }
    Ok(true)
}

fn legacy_build_command(args: &[String]) -> ExitCode {
    match build(args) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(3),
        Err(error) => {
            let code = if error.kind() == std::io::ErrorKind::Other {
                2
            } else {
                3
            };
            eprintln!("error: {error}");
            ExitCode::from(code)
        }
    }
}

fn manifest_build_command(args: &[String]) -> ExitCode {
    match build_manifest(args) {
        Ok(code) => ExitCode::from(code),
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::from(error.exit_code())
        }
    }
}

fn build_manifest(args: &[String]) -> fs_driver::Result<u8> {
    use fs_driver::schema::OutputFormat;

    let mut input = None;
    let mut out_dir = None;
    let mut std_dir = None;
    let mut configuration = None;
    let mut name = None;
    let mut tool = None;
    let mut jobs = 1_usize;
    let mut formats = Vec::new();
    let mut reproducible = false;
    let mut keep_smb = false;
    let mut i = 0_usize;
    while i < args.len() {
        let Some(argument) = args.get(i).map(String::as_str) else {
            break;
        };
        let value = |flag: &str| -> fs_driver::Result<String> {
            args.get(i.saturating_add(1))
                .cloned()
                .ok_or_else(|| fs_driver::DriverError::input(format!("{flag} needs a value")))
        };
        match argument {
            "--out" => {
                out_dir = Some(PathBuf::from(value("--out")?));
                i = i.saturating_add(2);
            }
            "--std" => {
                std_dir = Some(PathBuf::from(value("--std")?));
                i = i.saturating_add(2);
            }
            "--config" => {
                configuration = Some(value("--config")?);
                i = i.saturating_add(2);
            }
            "--name" => {
                name = Some(value("--name")?);
                i = i.saturating_add(2);
            }
            "--jobs" => {
                jobs = value("--jobs")?.parse().map_err(|_| {
                    fs_driver::DriverError::input("--jobs must be a positive integer")
                })?;
                if jobs == 0 {
                    return Err(fs_driver::DriverError::input(
                        "--jobs must be a positive integer",
                    ));
                }
                i = i.saturating_add(2);
            }
            "--smlib2step" => {
                tool = Some(PathBuf::from(value("--smlib2step")?));
                i = i.saturating_add(2);
            }
            "--step" => {
                formats.push(OutputFormat::Step);
                i = i.saturating_add(1);
            }
            "--stl" => {
                formats.push(OutputFormat::Stl);
                i = i.saturating_add(1);
            }
            "--gltf" => {
                formats.push(OutputFormat::Gltf);
                i = i.saturating_add(1);
            }
            "--report" => {
                formats.push(OutputFormat::Report);
                i = i.saturating_add(1);
            }
            "--reproducible" => {
                reproducible = true;
                i = i.saturating_add(1);
            }
            "--keep-smb" => {
                keep_smb = true;
                i = i.saturating_add(1);
            }
            other if other.ends_with(".json") && input.is_none() => {
                input = Some(PathBuf::from(other));
                i = i.saturating_add(1);
            }
            other => {
                return Err(fs_driver::DriverError::input(format!(
                    "build: unknown argument `{other}`"
                )))
            }
        }
    }
    let input = input.ok_or_else(|| fs_driver::DriverError::input("build: expected input.json"))?;
    let out_dir =
        out_dir.ok_or_else(|| fs_driver::DriverError::input("build: --out is required"))?;
    let std_dir = std_dir
        .or_else(|| std::env::var_os("FS_STD_DIR").map(PathBuf::from))
        .or_else(|| std::env::var_os("FS_STD_CORPUS").map(PathBuf::from))
        .ok_or_else(|| fs_driver::DriverError::input("build: --std is required"))?;
    let base_dir = input
        .parent()
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."));
    let manifest = fs_driver::Manifest::read(&input)?;
    let resolved = match configuration {
        Some(selection) => fs_driver::schema::expand_configurations(&manifest, &selection)?,
        None => fs_driver::schema::default_jobs(&manifest)?,
    };
    let multiple = resolved.len() > 1;
    let specs = resolved
        .into_iter()
        .map(|job| {
            let mut manifest = job.manifest;
            if !formats.is_empty() {
                manifest.outputs.formats = formats.clone();
            }
            manifest.outputs.reproducible |= reproducible;
            let out_dir = if multiple {
                out_dir.join(&job.name)
            } else {
                out_dir.clone()
            };
            fs_driver::runner::JobSpec {
                manifest,
                std_dir: std_dir.clone(),
                base_dir: base_dir.clone(),
                out_dir,
                name: name.clone(),
                configuration: job.name,
                keep_smb,
                smlib2step: tool.clone(),
            }
        })
        .collect();
    let executable = std::env::current_exe()
        .map_err(|error| fs_driver::DriverError::worker(error.to_string()))?;
    let results = fs_driver::worker::WorkerPool::new(executable, jobs).run(specs)?;
    let mut code = 0_u8;
    for result in results {
        if let Some(error) = &result.error {
            eprintln!("{}: {error}", result.configuration);
        }
        for artifact in &result.artifacts {
            println!("{}: {}", result.configuration, artifact.display());
        }
        code = code.max(match result.code {
            4 => 4,
            3 if code != 4 => 3,
            2 if code == 0 => 2,
            _ => 0,
        });
    }
    Ok(code)
}

fn worker_command(args: &[String]) -> ExitCode {
    let outcome = (|| -> fs_driver::Result<fs_driver::runner::JobResult> {
        let mut job_path = None;
        let mut i = 0_usize;
        while i < args.len() {
            match args.get(i).map(String::as_str) {
                Some("--job") => {
                    job_path = args.get(i.saturating_add(1)).map(PathBuf::from);
                    if job_path.is_none() {
                        return Err(fs_driver::DriverError::input("worker: --job needs a file"));
                    }
                    i = i.saturating_add(2);
                }
                Some(other) => {
                    return Err(fs_driver::DriverError::input(format!(
                        "worker: unknown argument `{other}`"
                    )))
                }
                None => break,
            }
        }
        let text = match job_path {
            Some(path) => std::fs::read_to_string(path)?,
            None => {
                let mut text = String::new();
                std::io::Read::read_to_string(&mut std::io::stdin(), &mut text)?;
                text
            }
        };
        let spec: fs_driver::runner::JobSpec = serde_json::from_str(&text)?;
        fs_driver::runner::run_job(&spec)
    })();
    let result = match outcome {
        Ok(result) => result,
        Err(error) => {
            fs_driver::runner::JobResult::failed("default", error.exit_code(), error.to_string())
        }
    };
    let code = result.code;
    match serde_json::to_string(&result) {
        Ok(json) => println!("{json}"),
        Err(error) => {
            eprintln!("worker: cannot serialize result: {error}");
            return ExitCode::from(3);
        }
    }
    ExitCode::from(code)
}

fn artifact_name(artifact: &fs_export::Artifact) -> String {
    match artifact {
        fs_export::Artifact::Step(p) => format!("STEP {}", p.display()),
        fs_export::Artifact::Stl(p) => format!("STL {}", p.display()),
        fs_export::Artifact::Gltf(p) => format!("GLTF {}", p.display()),
        fs_export::Artifact::Smb(p) => format!("SMB {}", p.display()),
        fs_export::Artifact::Report(p) => format!("REPORT {}", p.display()),
    }
}

fn diff(args: &[String]) -> std::io::Result<bool> {
    let mut positionals: Vec<String> = Vec::new();
    let mut step_path: Option<PathBuf> = None;
    let mut stl_ours: Option<PathBuf> = None;
    let mut stl_reference: Option<PathBuf> = None;
    let mut json_path: Option<PathBuf> = None;
    let mut html_path: Option<PathBuf> = None;
    let mut i = 0_usize;
    while i < args.len() {
        let Some(arg) = args.get(i).map(String::as_str) else {
            break;
        };
        let target = match arg {
            "--step" => &mut step_path,
            "--stl-ours" => &mut stl_ours,
            "--stl-ref" => &mut stl_reference,
            "--json" => &mut json_path,
            "--html" => &mut html_path,
            "--smlib2step" => {
                if args.get(i.saturating_add(1)).is_none() {
                    eprintln!("diff: --smlib2step needs a path");
                    return Ok(false);
                }
                i = i.saturating_add(2);
                continue;
            }
            f if f.starts_with('-') => {
                eprintln!("diff: unknown argument `{f}`");
                return Ok(false);
            }
            other => {
                positionals.push(other.to_string());
                i = i.saturating_add(1);
                continue;
            }
        };
        let Some(value) = args.get(i.saturating_add(1)) else {
            eprintln!("diff: {arg} needs a path");
            return Ok(false);
        };
        *target = Some(PathBuf::from(value));
        i = i.saturating_add(2);
    }
    if positionals.len() != 2 {
        eprintln!("diff: expected <ours.json> <ref.json>");
        return Ok(false);
    }
    if stl_ours.is_some() != stl_reference.is_some() {
        eprintln!("diff: --stl-ours and --stl-ref must be supplied together");
        return Ok(false);
    }
    let (Some(ours_path), Some(ref_path)) = (positionals.first(), positionals.get(1)) else {
        return Ok(false);
    };
    let ours = fs_export::Report::read(Path::new(ours_path)).map_err(io_other)?;
    let reference = fs_export::Report::read(Path::new(ref_path)).map_err(io_other)?;
    let tol = fs_verify::Tolerances::default();
    let mut findings = fs_verify::compare_reports(&ours, &reference, &tol);
    for part in &ours.parts {
        let Some(ref_part) = reference.parts.iter().find(|p| p.name == part.name) else {
            continue;
        };
        if let Some(step) = &step_path {
            findings
                .extend(fs_verify::verify_step_against(step, ref_part, &tol).map_err(io_other)?);
        }
    }
    if let (Some(ours_path), Some(reference_path)) = (&stl_ours, &stl_reference) {
        let ours_mesh = fs_verify::read_binary_stl(ours_path).map_err(io_other)?;
        let reference_mesh = fs_verify::read_binary_stl(reference_path).map_err(io_other)?;
        let free_form = ours.parts.iter().any(|part| part.bspline_faces > 0);
        findings.push(
            fs_verify::compare_meshes(&ours_mesh, &reference_mesh, free_form, &tol)
                .map_err(io_other)?,
        );
    }
    for finding in &findings {
        println!(
            "{:>32}: ours={:.9e} ref={:.9e} tol={:.1e} {} {}",
            finding.metric,
            finding.ours,
            finding.reference,
            finding.tolerance,
            if finding.ok { "OK" } else { "FAIL" },
            finding.detail
        );
    }
    let report = fs_verify::DiffReport::new(findings);
    if let Some(path) = json_path {
        fs_verify::write_json_report(&path, &report).map_err(io_other)?;
    }
    if let Some(path) = html_path {
        fs_verify::write_html_report(&path, &report).map_err(io_other)?;
    }
    Ok(report.ok)
}
