//! Shared by the tests that run the real standard library on the kernel.

#![allow(dead_code)]

use fs_interp::env::ModuleEnv;
use fs_interp::{DirLoader, EvalResult, Interp, MemoryLoader, Value};
use fs_kernel::{CadContext, CadKernel};
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::{Mutex, MutexGuard, OnceLock};

/// The `onshape-std-library-mirror` checkout next to the workspace. Tests
/// that need it fail, rather than pass vacuously, when there is none.
pub fn std_dir() -> PathBuf {
    if let Ok(path) = std::env::var("FS_STD_CORPUS") {
        return PathBuf::from(path);
    }
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../onshape-std-library-mirror");
    assert!(
        dir.is_dir(),
        "standard library not found at {}; set FS_STD_CORPUS",
        dir.display()
    );
    dir
}

/// SMLib has one context for the whole process, and freeing a body calls into
/// it too. Take this before the first body is made, and keep it until the
/// last is gone: taken first, it is dropped last.
pub fn kernel() -> MutexGuard<'static, ()> {
    static KERNEL: OnceLock<Mutex<()>> = OnceLock::new();
    KERNEL
        .get_or_init(|| Mutex::new(()))
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// An interpreter over the kernel, whose module `test/main.fs` is `src`, with
/// the standard library behind it.
pub fn load(src: &str) -> (Interp, Rc<ModuleEnv>) {
    let mut loader = MemoryLoader::default();
    loader
        .modules
        .insert("test/main.fs".into(), src.to_string());
    loader.fallback = Some(Box::new(DirLoader { root: std_dir() }));
    let mut interp = Interp::new(Box::new(CadKernel::new()), Box::new(loader));
    let module = interp
        .load_module("test/main.fs")
        .unwrap_or_else(|error| panic!("load test module: {error}"));
    (interp, module)
}

/// Call the FeatureScript function `name`, declared in `module`, with `args`.
pub fn call(
    interp: &mut Interp,
    module: &Rc<ModuleEnv>,
    name: &str,
    args: Vec<Value>,
) -> EvalResult<Value> {
    let function = interp.eval_in(module, name)?;
    interp.call(&function, args)
}

/// The kernel's `Context` behind a value the standard library passed on.
pub fn context(value: &Value) -> &CadContext {
    value
        .as_native::<CadContext>()
        .expect("a Context made by @newContext")
}

/// The builtins the kernel was asked for and does not implement.
pub fn unhandled(interp: &Interp) -> Vec<(String, u64)> {
    interp
        .kernel
        .as_any()
        .downcast_ref::<CadKernel>()
        .expect("the CAD kernel")
        .unhandled()
}

pub fn id(parts: &[&str]) -> Vec<String> {
    parts.iter().map(|part| part.to_string()).collect()
}

pub fn near(a: f64, b: f64, relative: f64) -> bool {
    (a - b).abs() <= relative * b.abs().max(f64::MIN_POSITIVE)
}
