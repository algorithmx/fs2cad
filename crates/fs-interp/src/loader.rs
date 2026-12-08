//! Module loaders.
//!
//! * [`DirLoader`] and [`MemoryLoader`] serve a directory of `.fs` files and
//!   in-memory modules, by path.
//! * [`ImportMapLoader`] resolves what a headless run meets: the standard
//!   library, local studios, and imports of other Onshape documents mapped to
//!   local copies.

use fs_syntax::Span;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::fmt;
use std::path::{Path, PathBuf};
use std::rc::Rc;

/// Supplies module source text for an import.
pub trait ModuleLoader {
    fn source(&self, path: &str) -> Option<String>;
    /// Resolve an import, version included. The default ignores the version
    /// and defers to [`ModuleLoader::source`].
    fn resolve(&self, import: &ImportRef) -> Result<ResolvedModule, ImportError> {
        self.source(&import.path)
            .map(|source| ResolvedModule {
                source,
                canonical_path: None,
            })
            .ok_or_else(|| ImportError::not_found(&import.path))
    }
}

/// An `import(path : ..., version : ...)` as written in a module.
#[derive(Debug, Clone, Default)]
pub struct ImportRef {
    pub path: String,
    pub version: Option<String>,
    /// The `import` statement, for error positions.
    pub span: Span,
}

impl ImportRef {
    pub fn new(path: impl Into<String>) -> Self {
        ImportRef {
            path: path.into(),
            ..Default::default()
        }
    }
}

/// A resolved import: its source, and the module identity to share with other
/// imports of the same module when that differs from the import path.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResolvedModule {
    pub source: String,
    pub canonical_path: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ImportError {
    /// Nothing could supply this path.
    NotFound(String),
    /// A cross-document import (`did/wid/eid` or `eid`) with no entry in the
    /// import map.
    UnresolvedExternal {
        path: String,
        version: Option<String>,
    },
    /// The import names a version other than the one pinned for it.
    VersionMismatch {
        path: String,
        requested: String,
        pinned: String,
    },
    /// The import is mapped, but its studio is missing or unreadable.
    Unreadable {
        path: String,
        studio: String,
        error: String,
    },
}

impl ImportError {
    pub fn not_found(path: &str) -> Self {
        ImportError::NotFound(path.to_string())
    }
}

impl fmt::Display for ImportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ImportError::NotFound(path) => write!(f, "module not found: {path}"),
            ImportError::UnresolvedExternal { path, version } => write!(
                f,
                "unresolved import `{path}` (version `{}`): a cross-document import, \
                 with no entry in the import map",
                version.as_deref().unwrap_or("")
            ),
            ImportError::VersionMismatch {
                path,
                requested,
                pinned,
            } => write!(
                f,
                "import `{path}` asks for version `{requested}`, but the import map pins `{pinned}`"
            ),
            ImportError::Unreadable {
                path,
                studio,
                error,
            } => write!(
                f,
                "import `{path}` maps to studio `{studio}`, which cannot be read: {error}"
            ),
        }
    }
}

/// Loads `onshape/std/<name>.fs` from a directory (e.g. a checkout of the
/// standard library mirror). Other paths are taken relative to the same root.
pub struct DirLoader {
    pub root: PathBuf,
}

impl ModuleLoader for DirLoader {
    fn source(&self, path: &str) -> Option<String> {
        let rel = path.strip_prefix("onshape/std/").unwrap_or(path);
        std::fs::read_to_string(self.root.join(rel)).ok()
    }
}

/// In-memory modules, for tests and embedding.
#[derive(Default)]
pub struct MemoryLoader {
    pub modules: BTreeMap<String, String>,
    /// Consulted for paths not in `modules`.
    pub fallback: Option<Box<dyn ModuleLoader>>,
}

impl ModuleLoader for MemoryLoader {
    fn source(&self, path: &str) -> Option<String> {
        self.modules
            .get(path)
            .cloned()
            .or_else(|| self.fallback.as_ref().and_then(|f| f.source(path)))
    }
}

/// What an import's `path` refers to (Onshape, "Direct FeatureScript
/// imports").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImportTarget<'a> {
    /// `onshape/std/<file>`: the standard library.
    Std(&'a str),
    /// `import(path : "<eid>")`: a tab of the same workspace.
    Element(&'a str),
    /// `import(path : "<did>/<wid>/<eid>")`: a tab of another document, at a
    /// version.
    Document {
        did: &'a str,
        wid: &'a str,
        eid: &'a str,
    },
    /// Any other path: a module on disk, or a studio registered under it.
    Module(&'a str),
}

/// Onshape ids are hexadecimal (`990d0d558752560035c1bc8e`).
fn is_id(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|b| b.is_ascii_hexdigit())
}

/// Classify the `path` of an `import`.
pub fn classify_import(path: &str) -> ImportTarget<'_> {
    if let Some(file) = path.strip_prefix("onshape/std/") {
        return ImportTarget::Std(file);
    }
    let mut parts = path.split('/');
    let ids = (parts.next(), parts.next(), parts.next(), parts.next());
    match ids {
        (Some(did), Some(wid), Some(eid), None) if is_id(did) && is_id(wid) && is_id(eid) => {
            ImportTarget::Document { did, wid, eid }
        }
        (Some(eid), None, None, None) if is_id(eid) => ImportTarget::Element(eid),
        _ => ImportTarget::Module(path),
    }
}

/// Where a studio's source comes from.
#[derive(Debug, Clone)]
pub enum StudioSource {
    File(PathBuf),
    Text(String),
}

impl StudioSource {
    fn read(&self) -> Result<String, String> {
        match self {
            StudioSource::File(path) => std::fs::read_to_string(path).map_err(|e| e.to_string()),
            StudioSource::Text(text) => Ok(text.clone()),
        }
    }
}

/// A cross-document import mapped to a local studio.
#[derive(Debug, Clone)]
pub struct ImportMapping {
    pub studio: String,
    /// The version the import must name. `None` accepts any.
    pub version: Option<String>,
}

/// Resolves imports for a headless run.
///
/// * `onshape/std/*` comes from `std_dir`.
/// * A cross-document import — `did/wid/eid`, or a bare `eid` — is looked up
///   in the import map under that exact path, then (for a document import)
///   under `did/eid` and under `eid`, since an element id alone names the tab.
/// * Any other path is a studio registered under it, or a file under
///   `local_root`.
/// * Whatever is left goes to `fallback`.
///
/// A studio reached through the map is one module however it is imported, so
/// two spellings of one import share its enums and types.
#[derive(Default)]
pub struct ImportMapLoader {
    /// Checkout of the standard library, serving `onshape/std/*`.
    pub std_dir: Option<PathBuf>,
    /// Base directory for relative module paths.
    pub local_root: Option<PathBuf>,
    studios: BTreeMap<String, StudioSource>,
    imports: BTreeMap<String, ImportMapping>,
    /// Consulted when nothing above resolves an import.
    pub fallback: Option<Box<dyn ModuleLoader>>,
    /// Imports resolved through the map: import path → studio key.
    resolved: Rc<RefCell<BTreeMap<String, String>>>,
}

impl ImportMapLoader {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_std_dir(std_dir: impl Into<PathBuf>) -> Self {
        ImportMapLoader {
            std_dir: Some(std_dir.into()),
            ..Default::default()
        }
    }

    /// Serve `onshape/std/*` from this directory.
    pub fn std_dir(&mut self, std_dir: impl Into<PathBuf>) -> &mut Self {
        self.std_dir = Some(std_dir.into());
        self
    }

    /// Resolve relative module paths against this directory.
    pub fn local_root(&mut self, local_root: impl Into<PathBuf>) -> &mut Self {
        self.local_root = Some(local_root.into());
        self
    }

    /// Register a studio under a key, which an import map entry names.
    pub fn studio(&mut self, key: impl Into<String>, source: StudioSource) -> &mut Self {
        self.studios.insert(key.into(), source);
        self
    }

    /// Map a cross-document import (`did/wid/eid`, `did/eid` or `eid`) to a
    /// registered studio, whatever version it names.
    pub fn map_import(
        &mut self,
        target: impl Into<String>,
        studio: impl Into<String>,
    ) -> &mut Self {
        self.imports.insert(
            target.into(),
            ImportMapping {
                studio: studio.into(),
                version: None,
            },
        );
        self
    }

    /// Map a cross-document import to a registered studio, and require it to
    /// name `version`: a studio written against another version of the
    /// library is refused instead of silently regenerated.
    pub fn map_import_at_version(
        &mut self,
        target: impl Into<String>,
        studio: impl Into<String>,
        version: impl Into<String>,
    ) -> &mut Self {
        self.imports.insert(
            target.into(),
            ImportMapping {
                studio: studio.into(),
                version: Some(version.into()),
            },
        );
        self
    }

    /// Consulted when nothing else resolves an import.
    pub fn fallback(&mut self, loader: Box<dyn ModuleLoader>) -> &mut Self {
        self.fallback = Some(loader);
        self
    }

    /// Imports of other documents resolved through the import map so far,
    /// `(import path, studio key)` in path order.
    pub fn resolved(&self) -> Vec<(String, String)> {
        self.resolved
            .borrow()
            .iter()
            .map(|(path, studio)| (path.clone(), studio.clone()))
            .collect()
    }

    /// The same log, shared, so that it can be read while the interpreter
    /// owns the loader (for a build report).
    pub fn resolved_log(&self) -> Rc<RefCell<BTreeMap<String, String>>> {
        self.resolved.clone()
    }

    fn plain(source: String) -> ResolvedModule {
        ResolvedModule {
            source,
            canonical_path: None,
        }
    }

    fn studio_source(
        &self,
        import: &ImportRef,
        key: &str,
        source: &StudioSource,
    ) -> Result<ResolvedModule, ImportError> {
        let text = source.read().map_err(|error| ImportError::Unreadable {
            path: import.path.clone(),
            studio: key.to_string(),
            error,
        })?;
        Ok(ResolvedModule {
            source: text,
            canonical_path: Some(format!("studio:{key}")),
        })
    }

    /// Resolve a cross-document import through the first of `keys` (most
    /// specific first) that the import map has.
    fn mapped(&self, import: &ImportRef, keys: &[&str]) -> Result<ResolvedModule, ImportError> {
        let found = keys
            .iter()
            .find_map(|key| self.imports.get(*key).map(|mapping| (*key, mapping)));
        let Some((key, mapping)) = found else {
            return self
                .fallback
                .as_ref()
                .and_then(|f| f.resolve(import).ok())
                .ok_or(ImportError::UnresolvedExternal {
                    path: import.path.clone(),
                    version: import.version.clone(),
                });
        };
        if let (Some(pinned), Some(requested)) = (&mapping.version, &import.version) {
            if pinned != requested {
                return Err(ImportError::VersionMismatch {
                    path: import.path.clone(),
                    requested: requested.clone(),
                    pinned: pinned.clone(),
                });
            }
        }
        let unreadable = || ImportError::Unreadable {
            path: import.path.clone(),
            studio: mapping.studio.clone(),
            error: format!(
                "studio `{}` is not registered (import map key `{key}`)",
                mapping.studio
            ),
        };
        // The studio, not the import map entry, is the module's identity:
        // two spellings of one import share it.
        let source = self.studios.get(&mapping.studio).ok_or_else(unreadable)?;
        let resolved = self.studio_source(import, &mapping.studio, source)?;
        self.resolved
            .borrow_mut()
            .insert(import.path.clone(), mapping.studio.clone());
        Ok(resolved)
    }
}

impl ModuleLoader for ImportMapLoader {
    fn source(&self, path: &str) -> Option<String> {
        self.resolve(&ImportRef::new(path)).ok().map(|r| r.source)
    }

    fn resolve(&self, import: &ImportRef) -> Result<ResolvedModule, ImportError> {
        let read = |path: &Path| std::fs::read_to_string(path).ok();
        let own = match classify_import(&import.path) {
            ImportTarget::Std(file) => self
                .std_dir
                .as_ref()
                .and_then(|root| read(&root.join(file)))
                .map(Self::plain),
            ImportTarget::Element(eid) => return self.mapped(import, &[eid]),
            ImportTarget::Document { did, wid, eid } => {
                let full = format!("{did}/{wid}/{eid}");
                let document = format!("{did}/{eid}");
                return self.mapped(import, &[&full, &document, eid]);
            }
            ImportTarget::Module(path) => match self.studios.get(path) {
                Some(source) => return self.studio_source(import, path, source),
                None => self
                    .local_root
                    .as_ref()
                    .and_then(|root| read(&root.join(path)))
                    .map(Self::plain),
            },
        };
        own.or_else(|| self.fallback.as_ref().and_then(|f| f.resolve(import).ok()))
            .ok_or_else(|| ImportError::not_found(&import.path))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies_import_paths() {
        assert_eq!(
            classify_import("onshape/std/geometry.fs"),
            ImportTarget::Std("geometry.fs")
        );
        assert_eq!(
            classify_import("990d0d558752560035c1bc8e"),
            ImportTarget::Element("990d0d558752560035c1bc8e")
        );
        assert_eq!(
            classify_import(
                "62bfa9d164ac3029984f7b53/c28fe04f33cbfe2c69f4e894/aa388ed6ebc848668b717010"
            ),
            ImportTarget::Document {
                did: "62bfa9d164ac3029984f7b53",
                wid: "c28fe04f33cbfe2c69f4e894",
                eid: "aa388ed6ebc848668b717010"
            }
        );
        assert_eq!(
            classify_import("lib/tools.fs"),
            ImportTarget::Module("lib/tools.fs")
        );
        assert_eq!(
            classify_import("deadbeef.fs"),
            ImportTarget::Module("deadbeef.fs")
        );
        assert_eq!(classify_import(""), ImportTarget::Module(""));
        assert_eq!(classify_import("abc/def"), ImportTarget::Module("abc/def"));
        assert_eq!(
            classify_import("abc/def/ghi/jkl"),
            ImportTarget::Module("abc/def/ghi/jkl")
        );
    }
}
