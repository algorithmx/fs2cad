//! The tree-walking evaluator.
//!
//! * `mod.rs`  — the [`Interp`] struct, module loading, top-level
//!   declarations, function calls, overload resolution, `is`/`as`.
//! * `expr.rs` — expression evaluation and assignment targets.
//! * `stmt.rs` — statements, blocks, predicate/precondition mode.

mod expr;
mod stmt;

use crate::env::{Env, LazyGlobal, Lookup, ModuleEnv};
use crate::error::{Error, ErrorKind, EvalResult, Flow, SourcePos, StackFrame, MAX_STACK_FRAMES};
use crate::intrinsics;
use crate::kernel::{BuiltinResult, Host, Kernel};
use crate::loader::{DirLoader, ImportRef, ModuleLoader};
use crate::num::to_f64;
use crate::value::{EnumDef, FnKind, Function, Overload, TypeDef, Value};
use fs_syntax::ast::{Block, FunctionSig, ItemKind, Module, Stmt, StmtKind, Version};
use fs_syntax::{parse_module, LineIndex, Span};
use std::collections::HashMap;
use std::path::PathBuf;
use std::rc::Rc;

pub struct Interp {
    pub kernel: Rc<dyn Kernel>,
    loader: Box<dyn ModuleLoader>,
    modules: HashMap<String, Rc<ModuleEnv>>,
    /// Line index of each loaded module's source, for error positions.
    sources: HashMap<String, LineIndex>,
    /// Function calls in flight; also bounds recursion.
    call_stack: Vec<String>,
    pub max_call_depth: usize,
    /// How many `@builtin` dispatches may be in flight at once. A kernel
    /// builtin that calls back into FeatureScript which reaches another
    /// `@builtin` nests them; this bounds the nesting.
    pub max_kernel_depth: usize,
    kernel_depth: usize,
    /// Module whose code is currently executing (for `@getLanguageVersion`).
    current_module: Option<Rc<ModuleEnv>>,
    /// The text that spans of the code currently executing refer to: a module
    /// path, or the label of an expression given to [`Interp::eval_in`].
    current_text: Option<String>,
    /// Bumped whenever a module is loaded; invalidates overload caches.
    generation: u64,
}

/// Builtin type names accepted by `is` / `as`.
const BUILTIN_TYPES: &[&str] = &[
    "number",
    "string",
    "boolean",
    "array",
    "map",
    "box",
    "function",
    "undefined",
];

impl Interp {
    pub fn new(kernel: Box<dyn Kernel>, loader: Box<dyn ModuleLoader>) -> Interp {
        Interp {
            kernel: Rc::from(kernel),
            loader,
            modules: HashMap::new(),
            sources: HashMap::new(),
            call_stack: Vec::new(),
            max_call_depth: 2000,
            max_kernel_depth: 64,
            kernel_depth: 0,
            current_module: None,
            current_text: None,
            generation: 0,
        }
    }

    /// Convenience: a stub kernel and a std-library directory.
    pub fn with_std_dir(root: impl Into<PathBuf>) -> Interp {
        Interp::new(
            Box::new(crate::kernel::StubKernel::new()),
            Box::new(DirLoader { root: root.into() }),
        )
    }

    pub fn module(&self, path: &str) -> Option<&Rc<ModuleEnv>> {
        self.modules.get(path)
    }

    /// All loaded modules, in load order.
    pub fn modules(&self) -> Vec<Rc<ModuleEnv>> {
        let mut v: Vec<_> = self.modules.values().cloned().collect();
        v.sort_by(|a, b| a.path.cmp(&b.path));
        v
    }

    // ------------------------------------------------------------------
    // Module loading
    // ------------------------------------------------------------------

    /// Load (or fetch from cache) the module at an import path such as
    /// `onshape/std/geometry.fs`.
    pub fn load_module(&mut self, path: &str) -> EvalResult<Rc<ModuleEnv>> {
        self.load_import(&ImportRef::new(path))
    }

    /// Resolve an import through the loader and load what it names. A module
    /// reached by several import paths (two spellings of one cross-document
    /// import) is loaded once, under its canonical path.
    fn load_import(&mut self, import: &ImportRef) -> EvalResult<Rc<ModuleEnv>> {
        if let Some(m) = self.modules.get(&import.path) {
            return Ok(m.clone());
        }
        let resolved = self.loader.resolve(import).map_err(|e| {
            let err = Error::new(ErrorKind::Load(e.to_string()));
            if import.span.is_empty() {
                err
            } else {
                err.at(import.span)
            }
        })?;
        let canonical = resolved.canonical_path.as_deref().unwrap_or(&import.path);
        if let Some(m) = self.modules.get(canonical) {
            return Ok(m.clone());
        }
        let ast = parse_module(&resolved.source).map_err(|e| {
            Error::new(ErrorKind::Load(
                e.render(canonical, &resolved.source).to_string(),
            ))
        })?;
        self.sources
            .insert(canonical.to_string(), LineIndex::new(&resolved.source));
        self.load_parsed(canonical, Rc::new(ast))
    }

    /// Load a module from an already-parsed AST under the given path.
    pub fn load_parsed(&mut self, path: &str, ast: Rc<Module>) -> EvalResult<Rc<ModuleEnv>> {
        self.generation = self.generation.saturating_add(1);
        let module = ModuleEnv::new(path);
        // Register before evaluating so circular imports resolve to this
        // (partially initialised) module instead of recursing forever.
        self.modules.insert(path.to_string(), module.clone());
        *module.ast.borrow_mut() = Some(ast.clone());
        if let Some(h) = &ast.header {
            *module.language_version.borrow_mut() = match h.version {
                Version::Number(n) => Some(n),
                Version::Sparkle => None,
            };
        }
        let scope = Env::module_scope(module.clone());

        // Pass 1: functions, predicates, operators, enums, types. These need
        // no evaluation, so declaring them first lets circular imports find
        // them even while this module is still loading.
        for item in &ast.items {
            match &item.kind {
                ItemKind::Function(f) => {
                    let ov = self.make_overload(&f.sig, &scope, &module, FnKind::Function);
                    module.declare_overload(&f.name.name, ov, item.export);
                }
                ItemKind::Operator(o) => {
                    let ov = self.make_overload(&o.sig, &scope, &module, FnKind::Function);
                    module.declare_overload(&format!("operator{}", o.op), ov, item.export);
                }
                ItemKind::Predicate(p) => {
                    let sig = Rc::new(FunctionSig {
                        params: p.params.clone(),
                        returns: None,
                        precondition: p.precondition.clone(),
                        body: p.body.clone(),
                        span: p.span,
                    });
                    let ov = Rc::new(Overload {
                        sig,
                        env: scope.clone(),
                        module: module.clone(),
                        kind: FnKind::Predicate,
                        text: path.to_string(),
                    });
                    module.declare_overload(&p.name.name, ov, item.export);
                }
                ItemKind::Enum(e) => {
                    let def = Rc::new(EnumDef {
                        name: e.name.name.clone(),
                        members: e.members.iter().map(|m| m.name.name.clone()).collect(),
                        module: path.to_string(),
                    });
                    module.declare(&e.name.name, Value::EnumType(def), true, item.export);
                }
                ItemKind::Type(t) => {
                    let def = Rc::new(TypeDef {
                        name: t.name.name.clone(),
                        typecheck: t.typecheck.as_ref().map(|i| i.name.clone()),
                        module: path.to_string(),
                    });
                    module.declare(&t.name.name, Value::Type(def), true, item.export);
                }
                ItemKind::Import(_) | ItemKind::Const(_) | ItemKind::Var(_) => {}
            }
        }

        // Pass 2: imports.
        for item in &ast.items {
            if let ItemKind::Import(imp) = &item.kind {
                let target = imp.path().ok_or_else(|| {
                    Error::new(ErrorKind::Load("import without a path".into())).at(imp.span)
                })?;
                let dep = self
                    .load_import(&ImportRef {
                        path: target.to_string(),
                        version: imp.version().map(str::to_string),
                        span: imp.span,
                    })
                    .map_err(|e| self.locate(e, path, path))?;
                module.imports.borrow_mut().push(dep.clone());
                if item.export {
                    module.reexports.borrow_mut().push(dep);
                }
            }
        }

        // Pass 3: constants and variables are registered lazily and evaluated
        // on first use. This matches Onshape: the standard library both
        // forward-references constants declared later in the same file and
        // has constants whose initialisers would throw if evaluated (e.g.
        // `tolerance.fs` packages a precondition by calling a one-parameter
        // function with no arguments).
        for item in &ast.items {
            if let ItemKind::Const(v) | ItemKind::Var(v) = &item.kind {
                let is_const = matches!(item.kind, ItemKind::Const(_));
                module.declare_lazy(
                    &v.name.name,
                    LazyGlobal {
                        init: v.init.clone(),
                        ty: v.ty.clone(),
                        span: v.span,
                        evaluating: std::cell::Cell::new(false),
                    },
                    is_const,
                    item.export,
                );
            }
        }
        Ok(module)
    }

    /// Evaluate every top-level constant of a module now, returning the
    /// errors (name → error) for the ones that fail. Useful for diagnostics.
    pub fn force_all_globals(&mut self, module: &Rc<ModuleEnv>) -> Vec<(String, Error)> {
        let names: Vec<String> = module.globals.borrow().keys().cloned().collect();
        let mut failures = Vec::new();
        for name in names {
            if module.lazy(&name).is_some() {
                if let Err(e) = self.force_global(module, &name) {
                    failures.push((name, self.locate(e, &module.path, &module.path)));
                }
            }
        }
        failures
    }

    /// Evaluate a lazily-declared top-level constant, if not done already.
    fn force_global(&mut self, module: &Rc<ModuleEnv>, name: &str) -> EvalResult<Value> {
        let Some(lazy) = module.lazy(name) else {
            return Ok(match module.lookup(name) {
                Some(Lookup::Value(v)) => v,
                _ => Value::Undefined,
            });
        };
        if lazy.evaluating.get() {
            return Err(Error::runtime(format!(
                "constant `{name}` depends on itself during initialisation"
            ))
            .at(lazy.span));
        }
        lazy.evaluating.set(true);
        let scope = Env::module_scope(module.clone());
        let saved = self.current_module.replace(module.clone());
        let saved_text = self.current_text.replace(module.path.clone());
        let result = (|| {
            let mut value = match &lazy.init {
                Some(e) => self.eval(e, &scope)?,
                None => Value::Undefined,
            };
            value.set_function_name(name);
            if let Some(ty) = &lazy.ty {
                if !self.check_type(&value, &ty.name, &scope)? {
                    return Err(
                        Error::type_error(format!("`{name}` is not a {}", ty.name)).at(lazy.span)
                    );
                }
            }
            Ok(value)
        })();
        self.current_module = saved;
        self.current_text = saved_text;
        lazy.evaluating.set(false);
        let value = result?;
        module.resolve_lazy(name, value.clone());
        Ok(value)
    }

    /// Resolve a name from a scope, forcing lazy globals.
    pub(crate) fn lookup(&mut self, env: &Rc<Env>, name: &str) -> EvalResult<Option<Value>> {
        match env.lookup(name) {
            None => Ok(None),
            Some(Lookup::Value(v)) => Ok(Some(v)),
            Some(Lookup::Lazy(module, name)) => self.force_global(&module, &name).map(Some),
        }
    }

    pub(crate) fn overloads(&self, env: &Rc<Env>, name: &str) -> Rc<Vec<Rc<Overload>>> {
        env.module.collect_overloads(name, self.generation)
    }

    fn make_overload(
        &self,
        sig: &FunctionSig,
        env: &Rc<Env>,
        module: &Rc<ModuleEnv>,
        kind: FnKind,
    ) -> Rc<Overload> {
        Rc::new(Overload {
            sig: Rc::new(sig.clone()),
            env: env.clone(),
            module: module.clone(),
            kind,
            text: module.path.clone(),
        })
    }

    /// Attribute an error to `module` when its module is not known yet, and
    /// resolve its position in `text`: the source its span refers to.
    fn locate(&self, mut e: Error, module: &str, text: &str) -> Error {
        if e.module.is_none() {
            e.module = Some(module.to_string());
        }
        if e.position.is_none() {
            if let Some(span) = e.span {
                e.position = self.position(text, span);
            }
        }
        e
    }

    /// The start of a span in a loaded source, as a line and column.
    fn position(&self, text: &str, span: Span) -> Option<Box<SourcePos>> {
        let line_col = self.sources.get(text)?.line_col(span.start);
        Some(Box::new(SourcePos {
            module: text.to_string(),
            line: line_col.line,
            column: line_col.col,
            span,
        }))
    }

    // ------------------------------------------------------------------
    // Public evaluation entry points
    // ------------------------------------------------------------------

    /// Evaluate an expression in the top-level scope of a loaded module. An
    /// error raised in the expression itself is positioned in its own text,
    /// reported as `<expr <module>>`.
    pub fn eval_in(&mut self, module: &Rc<ModuleEnv>, src: &str) -> EvalResult<Value> {
        let expr = fs_syntax::parse_expr(src)
            .map_err(|e| Error::new(ErrorKind::Load(e.render("<expr>", src).to_string())))?;
        let text = format!("<expr {}>", module.path);
        self.sources.insert(text.clone(), LineIndex::new(src));
        let scope = Env::module_scope(module.clone());
        let saved = self.current_module.replace(module.clone());
        let saved_text = self.current_text.replace(text.clone());
        let r = self.eval(&expr, &scope);
        self.current_module = saved;
        self.current_text = saved_text;
        r.map_err(|e| self.locate(e, &module.path, &text))
    }

    /// Call a function value with arguments.
    pub fn call(&mut self, func: &Value, args: Vec<Value>) -> EvalResult<Value> {
        self.call_value(func, args, None)
    }

    // ------------------------------------------------------------------
    // Calls
    // ------------------------------------------------------------------

    pub(crate) fn call_value(
        &mut self,
        callee: &Value,
        args: Vec<Value>,
        span: Option<Span>,
    ) -> EvalResult<Value> {
        match callee.untagged() {
            Value::Function(f) => self.call_overloads(&f.name, &f.overloads, args, span),
            other => Err(Error::type_error(format!(
                "cannot call a {}",
                other.type_name()
            ))),
        }
    }

    /// Pick the best overload for `args` and run it.
    pub(crate) fn call_overloads(
        &mut self,
        name: &str,
        overloads: &[Rc<Overload>],
        args: Vec<Value>,
        span: Option<Span>,
    ) -> EvalResult<Value> {
        let chosen = self.select_overload(overloads, &args)?.ok_or_else(|| {
            let types: Vec<String> = args.iter().map(|a| a.type_name()).collect();
            Error::type_error(format!(
                "no overload of `{name}` accepts ({})",
                types.join(", ")
            ))
        })?;
        self.invoke(name, &chosen, args, span)
    }

    /// Overload resolution: arity must match and every `is Type` parameter
    /// constraint must hold; among candidates the one satisfying the most
    /// typed parameters wins, ties going to the earliest declaration.
    fn select_overload(
        &mut self,
        overloads: &[Rc<Overload>],
        args: &[Value],
    ) -> EvalResult<Option<Rc<Overload>>> {
        let mut best: Option<(usize, Rc<Overload>)> = None;
        for ov in overloads {
            if ov.sig.params.len() != args.len() {
                continue;
            }
            let mut score = 0usize;
            let mut ok = true;
            for (p, a) in ov.sig.params.iter().zip(args) {
                if let Some(ty) = &p.ty {
                    if self.check_type(a, &ty.name, &ov.env)? {
                        score = score.saturating_add(1);
                    } else {
                        ok = false;
                        break;
                    }
                }
            }
            if ok && best.as_ref().is_none_or(|(s, _)| score > *s) {
                best = Some((score, ov.clone()));
            }
        }
        Ok(best.map(|(_, ov)| ov))
    }

    fn invoke(
        &mut self,
        name: &str,
        ov: &Rc<Overload>,
        args: Vec<Value>,
        span: Option<Span>,
    ) -> EvalResult<Value> {
        if self.call_stack.len() >= self.max_call_depth {
            return Err(Error::runtime(format!(
                "call depth exceeded ({}) calling `{name}`",
                self.max_call_depth
            )));
        }
        let scope = Env::child(&ov.env);
        for (p, a) in ov.sig.params.iter().zip(args) {
            scope.declare(&p.name.name, a, false);
        }
        self.call_stack.push(format!("{name}@{}", ov.module.path));
        // Spans in the body refer to the text the function was parsed from;
        // once it returns they are the caller's again, for the call site.
        let saved = self.current_module.replace(ov.module.clone());
        let saved_text = self.current_text.replace(ov.text.clone());
        let result = self.run_body(name, ov, &scope);
        self.current_module = saved;
        self.current_text = saved_text;
        self.call_stack.pop();
        result.map_err(|mut e| {
            // An error that has no span yet was raised before the body ran
            // (binding the arguments): its position is the call site, in the
            // caller's text, and it belongs to the caller.
            let raised_in_body = e.span.is_some();
            if let Some(s) = span {
                e = e.at(s);
            }
            if e.module.is_none() {
                let caller = self.current_module.as_ref().filter(|_| !raised_in_body);
                e.module = Some(caller.map_or(&ov.module.path, |m| &m.path).clone());
            }
            if e.position.is_none() {
                let text = if raised_in_body {
                    Some(ov.text.clone())
                } else {
                    self.current_text.clone()
                };
                if let (Some(text), Some(span)) = (text, e.span) {
                    e.position = self.position(&text, span);
                }
            }
            if e.call_stack.len() < MAX_STACK_FRAMES {
                let call = span.and_then(|span| {
                    let text = self.current_text.as_deref()?;
                    self.position(text, span)
                });
                e.call_stack.push(StackFrame {
                    function: name.to_string(),
                    module: ov.module.path.clone(),
                    call,
                });
            }
            e
        })
    }

    fn run_body(&mut self, name: &str, ov: &Rc<Overload>, scope: &Rc<Env>) -> EvalResult<Value> {
        if let Some(pre) = &ov.sig.precondition {
            if !self.check_block(pre, scope)? {
                return Err(
                    Error::precondition(format!("precondition of `{name}` failed")).at(pre.span),
                );
            }
        }
        let value = match ov.kind {
            FnKind::Predicate => Value::Bool(self.check_block(&ov.sig.body, scope)?),
            FnKind::Function | FnKind::Lambda => match self.exec_block(&ov.sig.body, scope) {
                Ok(()) => Value::Undefined,
                Err(Flow::Return(v)) => v,
                Err(Flow::Error(e)) => return Err(e),
                Err(Flow::Break) | Err(Flow::Continue) => {
                    return Err(Error::runtime("`break`/`continue` outside of a loop"));
                }
            },
        };
        let Some(returns) = &ov.sig.returns else {
            return Ok(value);
        };
        if BUILTIN_TYPES.contains(&returns.name.as_str()) {
            if value.type_name() == returns.name {
                return Ok(value);
            }
            return Err(Error::type_error(format!(
                "return value of `{name}` is {}, not declared `{}`",
                value.type_name(),
                returns.name
            ))
            .at(returns.span));
        }
        self.cast(value, &returns.name, &ov.env)
            .map_err(|e| e.at(returns.span))
    }

    /// Run a predicate or precondition block: every expression statement
    /// must evaluate to `true`. Returns `false` on the first failure.
    pub(crate) fn check_block(&mut self, block: &Block, scope: &Rc<Env>) -> EvalResult<bool> {
        let inner = Env::child(scope);
        match self.exec_stmts_checking(&block.stmts, &inner) {
            Ok(ok) => Ok(ok),
            Err(Flow::Error(e)) => Err(e),
            Err(Flow::Return(_)) => Err(Error::runtime("`return` inside a predicate")),
            Err(Flow::Break) | Err(Flow::Continue) => {
                Err(Error::runtime("`break`/`continue` outside of a loop"))
            }
        }
    }

    /// `@name(args)`: intrinsics first, then the kernel.
    pub(crate) fn call_builtin(
        &mut self,
        name: &str,
        args: Vec<Value>,
        span: Span,
    ) -> EvalResult<Value> {
        match name {
            "@print" => {
                let text = args.first().map(|v| v.to_fs_string()).unwrap_or_default();
                self.kernel.print(&text);
                return Ok(Value::Undefined);
            }
            "@getLanguageVersion" => {
                let v = self
                    .current_module
                    .as_ref()
                    .and_then(|m| *m.language_version.borrow());
                return Ok(v
                    .map(|n| Value::Number(to_f64(usize::try_from(n).unwrap_or(usize::MAX))))
                    .unwrap_or(Value::Undefined));
            }
            "@internalType" => {
                return Ok(Value::from(
                    args.first().map(|v| v.type_name()).unwrap_or_default(),
                ));
            }
            _ => {}
        }
        if let Some(r) = intrinsics::call(name, &args).or_else(|| crate::matrix::call(name, &args))
        {
            return r.map_err(|e| e.at(span));
        }
        // The kernel may call back into the interpreter, and so reach this
        // dispatch again before returning; the depth bound keeps a re-entrant
        // loop from exhausting the stack.
        if self.kernel_depth >= self.max_kernel_depth {
            return Err(Error::runtime(format!(
                "kernel re-entrancy depth exceeded ({}) at `{name}`",
                self.max_kernel_depth
            ))
            .at(span));
        }
        self.kernel_depth = self.kernel_depth.saturating_add(1);
        let result = self.kernel.clone().builtin(name, &args, self);
        self.kernel_depth = self.kernel_depth.saturating_sub(1);
        match result {
            BuiltinResult::Value(v) => Ok(v),
            BuiltinResult::NotHandled => Err(Error::unimplemented(name).at(span)),
            BuiltinResult::Throw(v) => Err(Error::thrown(v).at(span)),
            BuiltinResult::Error(msg) => Err(Error::runtime(format!("{name}: {msg}")).at(span)),
            BuiltinResult::Fail(e) => Err(e.prefixed(name).at(span)),
        }
    }

    // ------------------------------------------------------------------
    // Types
    // ------------------------------------------------------------------

    /// `value is <type_name>`, resolving custom types/enums in `scope`.
    pub(crate) fn check_type(
        &mut self,
        value: &Value,
        type_name: &str,
        scope: &Rc<Env>,
    ) -> EvalResult<bool> {
        if BUILTIN_TYPES.contains(&type_name) {
            return Ok(value.type_name() == type_name);
        }
        match self.lookup(scope, type_name)? {
            Some(Value::Type(t)) => Ok(value.has_tag(&t)),
            Some(Value::EnumType(def)) => {
                Ok(matches!(value.untagged(), Value::Enum(e) if Rc::ptr_eq(&e.def, &def)))
            }
            Some(other) => Err(Error::type_error(format!(
                "`{type_name}` is not a type (it is a {})",
                other.type_name()
            ))),
            None => Err(Error::name(format!("unknown type `{type_name}`"))),
        }
    }

    /// `value as <type_name>`: builtin types strip tags; custom types run the
    /// typecheck predicate and add the tag.
    pub(crate) fn cast(
        &mut self,
        value: Value,
        type_name: &str,
        scope: &Rc<Env>,
    ) -> EvalResult<Value> {
        if BUILTIN_TYPES.contains(&type_name) {
            let inner = value.untagged().clone();
            if inner.type_name() != type_name {
                return Err(Error::type_error(format!(
                    "cannot cast {} to {type_name}",
                    inner.type_name()
                )));
            }
            return Ok(inner);
        }
        match self.lookup(scope, type_name)? {
            Some(Value::Type(t)) => {
                if value.has_tag(&t) {
                    return Ok(value);
                }
                if let Some(pred_name) = &t.typecheck {
                    let decl_module = self.modules.get(&t.module).cloned().ok_or_else(|| {
                        Error::name(format!(
                            "module `{}` for type `{}` not loaded",
                            t.module, t.name
                        ))
                    })?;
                    let decl_scope = Env::module_scope(decl_module);
                    let pred = self.lookup(&decl_scope, pred_name)?.ok_or_else(|| {
                        Error::name(format!("typecheck predicate `{pred_name}` not found"))
                    })?;
                    let ok = self.call_value(&pred, vec![value.clone()], None)?;
                    if ok.as_bool() != Some(true) {
                        return Err(Error::type_error(format!(
                            "value does not satisfy typecheck `{pred_name}` for `{}`: {value:?}",
                            t.name
                        )));
                    }
                }
                Ok(Value::Tagged(t, Rc::new(value)))
            }
            // `"NAME" as SomeEnum` converts a member name to the member.
            Some(Value::EnumType(def)) => match value.untagged() {
                Value::Enum(e) if Rc::ptr_eq(&e.def, &def) => Ok(value.clone()),
                Value::Str(name) => match def.members.iter().position(|m| m == &**name) {
                    Some(index) => Ok(Value::Enum(crate::value::EnumValue { def, index })),
                    None => Err(Error::type_error(format!(
                        "`{name}` is not a member of enum `{type_name}`"
                    ))),
                },
                other => Err(Error::type_error(format!(
                    "cannot cast {} to enum `{type_name}`",
                    other.type_name()
                ))),
            },
            Some(other) => Err(Error::type_error(format!(
                "`{type_name}` is not a type (it is a {})",
                other.type_name()
            ))),
            None => Err(Error::name(format!("unknown type `{type_name}`"))),
        }
    }

    /// Build a closure for `function(...) {...}` or a lambda.
    pub(crate) fn make_closure(
        &self,
        name: &str,
        sig: Rc<FunctionSig>,
        env: &Rc<Env>,
        kind: FnKind,
    ) -> Value {
        Value::Function(Rc::new(Function {
            name: name.to_string(),
            overloads: vec![Rc::new(Overload {
                sig,
                env: env.clone(),
                module: env.module.clone(),
                kind,
                text: self
                    .current_text
                    .clone()
                    .unwrap_or_else(|| env.module.path.clone()),
            })],
        }))
    }
}

impl Interp {
    /// Scope used to resolve names for [`Host`] calls: the module currently
    /// executing, or the first loaded module.
    fn host_scope(&self) -> Option<Rc<Env>> {
        self.current_module
            .clone()
            .or_else(|| self.modules().into_iter().next())
            .map(Env::module_scope)
    }

    fn host_lookup(&mut self, name: &str) -> EvalResult<Value> {
        if let Some(scope) = self.host_scope() {
            if let Some(v) = self.lookup(&scope, name)? {
                return Ok(v);
            }
        }
        for m in self.modules() {
            if m.exports.borrow().contains(name) {
                let scope = Env::module_scope(m.clone());
                if let Some(v) = self.lookup(&scope, name)? {
                    return Ok(v);
                }
            }
        }
        Err(Error::name(format!(
            "host: `{name}` is not defined in any loaded module"
        )))
    }
}

impl Host for Interp {
    fn call(&mut self, name: &str, args: Vec<Value>) -> EvalResult<Value> {
        // Merge overloads across modules the way a call site would.
        if let Some(scope) = self.host_scope() {
            let overloads = self.overloads(&scope, name);
            if !overloads.is_empty() {
                return self.call_overloads(name, &overloads, args, None);
            }
        }
        let f = self.host_lookup(name)?;
        self.call_value(&f, args, None)
    }

    fn global(&mut self, name: &str) -> EvalResult<Value> {
        self.host_lookup(name)
    }

    fn cast(&mut self, value: Value, type_name: &str) -> EvalResult<Value> {
        let ty = self.host_lookup(type_name)?;
        let Value::Type(t) = ty else {
            return Err(Error::type_error(format!(
                "host: `{type_name}` is not a type"
            )));
        };
        // Cast in the declaring module's scope so the typecheck resolves.
        let module = self
            .modules
            .get(&t.module)
            .cloned()
            .ok_or_else(|| Error::name(format!("module `{}` not loaded", t.module)))?;
        let scope = Env::module_scope(module);
        Interp::cast(self, value, type_name, &scope)
    }

    fn is_type(&mut self, value: &Value, type_name: &str) -> EvalResult<bool> {
        let ty = self.host_lookup(type_name)?;
        match ty {
            Value::Type(t) => Ok(value.has_tag(&t)),
            Value::EnumType(def) => {
                Ok(matches!(value.untagged(), Value::Enum(e) if Rc::ptr_eq(&e.def, &def)))
            }
            _ => Err(Error::type_error(format!(
                "host: `{type_name}` is not a type"
            ))),
        }
    }
}

/// Wrap a lambda's expression body as `{ return expr; }`.
pub(crate) fn return_block(expr: &fs_syntax::ast::Expr) -> Block {
    Block {
        stmts: vec![Stmt {
            annotation: None,
            kind: StmtKind::Return(Some(expr.clone())),
            span: expr.span,
        }],
        span: expr.span,
    }
}
