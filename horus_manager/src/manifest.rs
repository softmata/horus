//! Typed manifest for HORUS projects (`horus.toml`).
//!
//! `horus.toml` is the **single source of truth** for a horus project:
//! metadata, dependencies, drivers, ignores, scripts, and feature flags.
//!
//! Dependencies are declared here and native build files (`.horus/Cargo.toml`,
//! `.horus/pyproject.toml`) are generated from them automatically.
//!
//! ## File format
//!
//! ```toml
//! [package]
//! name = "my-robot"
//! version = "0.1.0"
//! description = "A mobile robot controller"
//! package-type = "node"
//! categories = ["robotics", "navigation"]
//!
//! [dependencies]
//! horus_library = "0.2.0"
//! serde = { version = "1.0", features = ["derive"], source = "crates.io" }
//! numpy = { version = ">=1.24", source = "pypi" }
//!
//! [dev-dependencies]
//! criterion = { version = "0.5", source = "crates.io" }
//!
//! [drivers]
//! camera = "opencv"
//! lidar = "rplidar-a2"
//!
//! [scripts]
//! release = "horus run --release"
//! deploy-pi = "horus deploy robot@192.168.1.5 --release"
//!
//! [ignore]
//! files = ["debug_*.py"]
//!
//! enable = ["cuda"]
//! ```

use anyhow::{anyhow, Context, Result};
use colored::*;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

#[cfg(feature = "schema")]
use schemars::JsonSchema;

// ─── Constants ───────────────────────────────────────────────────────────────

/// Primary manifest filename.
pub const HORUS_TOML: &str = "horus.toml";

// ─── Language detection ──────────────────────────────────────────────────────

/// Project language, auto-detected from native build files.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Language {
    Rust,
    Python,
    Cpp,
    Ros2,
}

impl fmt::Display for Language {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Rust => write!(f, "rust"),
            Self::Python => write!(f, "python"),
            Self::Cpp => write!(f, "cpp"),
            Self::Ros2 => write!(f, "ros2"),
        }
    }
}

/// Detect project languages from native build files in the given directory.
///
/// Returns all detected languages. An empty Vec means no recognized build files exist.
/// Extensions that make a directory a C++ project.
///
/// Headers count: a project can legitimately be header-only, and a tree with
/// `include/*.hpp` and no `.cpp` is still C++ for the purposes of formatting
/// and linting.
pub const CPP_SOURCE_EXTENSIONS: &[&str] = &["cpp", "cc", "cxx", "hpp", "hh", "hxx"];

pub fn detect_languages(project_dir: &Path) -> Vec<Language> {
    let mut languages = Vec::new();

    // Rust: root Cargo.toml (legacy), .horus/Cargo.toml (generated), or .rs source files
    let has_rust = project_dir.join("Cargo.toml").exists()
        || project_dir.join(".horus/Cargo.toml").exists()
        || has_files_with_ext(project_dir, "rs");
    if has_rust {
        languages.push(Language::Rust);
    }

    // Python: root pyproject.toml (legacy), .horus/pyproject.toml (generated), setup.py,
    // requirements.txt, or .py source files
    let has_python = project_dir.join("pyproject.toml").exists()
        || project_dir.join(".horus/pyproject.toml").exists()
        || project_dir.join("setup.py").exists()
        || project_dir.join("requirements.txt").exists()
        || has_files_with_ext(project_dir, "py");
    if has_python {
        languages.push(Language::Python);
    }

    // C++ detection.
    //
    // Rust and Python each get three ways to be found — legacy root manifest,
    // generated `.horus/` manifest, or a source file. C++ got one: a root
    // `CMakeLists.txt`, which no HORUS C++ project has. `horus new --cpp`
    // scaffolds `horus.toml` + `src/main.cpp`, and `cmake_gen` writes its
    // CMakeLists into `.horus/`. So this returned "no languages" for every C++
    // project ever generated, and everything downstream drew the obvious
    // conclusion: `horus fmt` and `horus lint` said "No source files detected",
    // and `horus deploy` fell through to the Rust builder and demanded a
    // Cargo.toml.
    //
    // `horus build` worked the whole time because it uses a third detector
    // (`run::deps::detect_language`) that does check extensions.
    let has_cpp = project_dir.join("CMakeLists.txt").exists()
        || project_dir.join(".horus/CMakeLists.txt").exists()
        || CPP_SOURCE_EXTENSIONS
            .iter()
            .any(|ext| has_files_with_ext(project_dir, ext));
    if has_cpp {
        languages.push(Language::Cpp);
    }
    if project_dir.join("package.xml").exists() {
        languages.push(Language::Ros2);
    }

    languages
}

/// Check if a directory contains files with the given extension (root + src/).
fn has_files_with_ext(dir: &Path, ext: &str) -> bool {
    let check = |d: &Path| -> bool {
        if let Ok(entries) = std::fs::read_dir(d) {
            for entry in entries.flatten() {
                if let Some(e) = entry.path().extension() {
                    if e == ext {
                        return true;
                    }
                }
            }
        }
        false
    };
    check(dir) || check(&dir.join("src"))
}

/// Detect languages or return an error with a helpful message.
#[cfg(test)]
pub fn detect_languages_or_error(project_dir: &Path) -> Result<Vec<Language>> {
    let languages = detect_languages(project_dir);
    if languages.is_empty() {
        Err(anyhow!(
            "No build files found in {}. Expected one of: {}, {}, {}, {}",
            project_dir.display(),
            "Cargo.toml".cyan(),
            "pyproject.toml".cyan(),
            "CMakeLists.txt".cyan(),
            "package.xml".cyan(),
        ))
    } else {
        Ok(languages)
    }
}

// ─── Top-level manifest ─────────────────────────────────────────────────────

/// The typed representation of a `horus.toml` manifest.
///
/// Single source of truth for a horus project: metadata, dependencies,
/// drivers, scripts, ignore patterns, and feature flags.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct HorusManifest {
    /// `[package]` -- project metadata. Required for single-package projects.
    /// For virtual workspaces (only `[workspace]`), this defaults to empty.
    #[serde(default)]
    pub package: PackageInfo,

    /// `[workspace]` -- multi-crate workspace configuration (optional).
    /// When present, this manifest is a workspace root.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workspace: Option<WorkspaceConfig>,

    /// `[robot]` -- robot model configuration (optional).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub robot: Option<RobotConfig>,

    /// `[dependencies]` -- project dependencies (all sources).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub dependencies: BTreeMap<String, DependencyValue>,

    /// `[dev-dependencies]` -- dev-only dependencies (not included in publish/deploy).
    #[serde(
        default,
        skip_serializing_if = "BTreeMap::is_empty",
        rename = "dev-dependencies"
    )]
    pub dev_dependencies: BTreeMap<String, DependencyValue>,

    /// `[sim-dependencies]` -- simulation asset dependencies, installed by the
    /// simulation tooling. (There is no `horus sim` subcommand in this CLI; the
    /// doc named one that does not exist.)
    ///
    /// Package types: robot, world, sensor-preset, task, actuator-preset.
    /// Resolved from horus-registry and cached in `.horus/packages/`.
    #[serde(
        default,
        skip_serializing_if = "BTreeMap::is_empty",
        rename = "sim-dependencies"
    )]
    pub sim_dependencies: BTreeMap<String, DependencyValue>,

    /// `[hardware]` -- hardware node configuration (preferred).
    /// Falls back to `[drivers]` for backward compatibility.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub hardware: BTreeMap<String, DriverValue>,

    /// `[drivers]` -- legacy hardware driver configuration (use [hardware] instead).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub drivers: BTreeMap<String, DriverValue>,

    /// `[sim-drivers]` -- legacy simulation overrides (use `sim = true` in [hardware] instead).
    #[serde(
        default,
        skip_serializing_if = "BTreeMap::is_empty",
        rename = "sim-drivers"
    )]
    pub sim_drivers: BTreeMap<String, DriverValue>,

    /// `[scripts]` -- custom project commands (like npm scripts / just).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub scripts: BTreeMap<String, String>,

    /// `[ignore]` -- patterns to exclude during scanning.
    #[serde(default, skip_serializing_if = "IgnoreConfig::is_empty")]
    pub ignore: IgnoreConfig,

    /// `enable = ["cuda", "editor"]` -- capabilities to enable.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub enable: Vec<String>,

    /// `[cpp]` -- C++ build configuration (compiler override, cmake args, toolchain).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpp: Option<CppConfig>,

    /// `[rust]` -- Cargo settings spliced into the generated `.horus/Cargo.toml`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rust: Option<RustConfig>,

    /// `[hooks]` -- pre/post action hooks for run/build/test.
    #[serde(default, skip_serializing_if = "HooksConfig::is_empty")]
    pub hooks: HooksConfig,

    /// `[network]` -- LAN replication configuration (optional).
    /// When present, configures horus_net for cross-machine topic sharing.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub network: Option<NetworkConfig>,
}

/// Network replication configuration for horus_net.
///
/// Parsed from `[network]` in horus.toml. All fields optional — defaults are
/// sensible for zero-config LAN operation.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct NetworkConfig {
    /// Enable/disable networking. Default: true. Env override: HORUS_NO_NETWORK=1.
    #[serde(default)]
    pub enabled: Option<bool>,
    /// Import control: "auto" (default), "deny", or list of topic patterns.
    ///
    /// `toml::Value` has no `JsonSchema` impl, so under the `schema` feature it
    /// is described as an arbitrary JSON value — which is accurate: this field
    /// is deliberately polymorphic (a string or a list of patterns).
    #[cfg_attr(feature = "schema", schemars(with = "Option<serde_json::Value>"))]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub import: Option<toml::Value>,
    /// Export deny patterns (e.g., ["camera.*", "debug.*"]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub deny_export: Option<Vec<String>>,
    /// Shared secret for peer filtering (NOT security).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub secret: Option<String>,
    /// Enabled optimizers (e.g., ["fusion", "spatial"]).
    ///
    /// "delta" is NOT supported: it encodes but never decodes, so enabling it
    /// corrupts replicated data. `OptimizerChain::from_config` refuses it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optimize: Option<Vec<String>>,
    /// Safety heartbeat settings.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub safety: Option<NetworkSafetyConfig>,
}

/// Safety heartbeat configuration within [network].
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct NetworkSafetyConfig {
    /// Heartbeat interval in ms (default: 50).
    pub heartbeat_ms: Option<u64>,
    /// Missed heartbeats before link-dead (default: 3).
    pub missed_threshold: Option<u32>,
    /// Action on link loss: "warn", "safe_state", "stop" (default: "warn").
    pub on_link_lost: Option<String>,
}

#[cfg(test)]
impl HorusManifest {
    /// Get all crates.io dependencies (for Cargo.toml generation).
    pub fn crates_io_deps(&self) -> BTreeMap<&str, &DependencyValue> {
        self.dependencies
            .iter()
            .filter(|(_, v)| v.is_crates_io())
            .map(|(k, v)| (k.as_str(), v))
            .collect()
    }

    /// Get all PyPI dependencies (for pyproject.toml generation).
    pub fn pypi_deps(&self) -> BTreeMap<&str, &DependencyValue> {
        self.dependencies
            .iter()
            .filter(|(_, v)| v.is_pypi())
            .map(|(k, v)| (k.as_str(), v))
            .collect()
    }

    /// Get all registry dependencies.
    pub fn registry_deps(&self) -> BTreeMap<&str, &DependencyValue> {
        self.dependencies
            .iter()
            .filter(|(_, v)| v.is_registry())
            .map(|(k, v)| (k.as_str(), v))
            .collect()
    }

    /// Get all path dependencies.
    pub fn path_deps(&self) -> BTreeMap<&str, &DependencyValue> {
        self.dependencies
            .iter()
            .filter(|(_, v)| v.is_path())
            .map(|(k, v)| (k.as_str(), v))
            .collect()
    }

    /// Detect languages from declared dependencies.
    ///
    /// If any dep has source = "crates.io", the project uses Rust.
    /// If any dep has source = "pypi", the project uses Python.
    pub fn languages_from_deps(&self) -> Vec<Language> {
        let mut langs = Vec::new();
        let has_rust = self.dependencies.values().any(|v| v.is_crates_io());
        let has_python = self.dependencies.values().any(|v| v.is_pypi());
        if has_rust {
            langs.push(Language::Rust);
        }
        if has_python {
            langs.push(Language::Python);
        }
        langs
    }
}

// ─── [robot] ───────────────────────────────────────────────────────────────

/// Robot model configuration under `[robot]`.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotConfig {
    /// Robot name used in topic naming (e.g., `"turtlebot"`).
    pub name: String,
    /// Path to URDF/Xacro file, relative to project root.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    /// Simulator plugin to use with `horus run --sim`.
    /// When absent, defaults to `"sim3d"` at runtime.
    /// Examples: `"sim3d"`, `"mujoco"`, `"isaac"`, `"gazebo"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub simulator: Option<String>,
}

// ─── [package] ──────────────────────────────────────────────────────────────

/// Project metadata under `[package]`.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PackageInfo {
    /// Package name (2-64 chars, lowercase alphanumeric + hyphens/underscores).
    pub name: String,

    /// Semantic version string (e.g., `"0.1.0"`).
    pub version: String,

    /// Human-readable description.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,

    /// List of authors (e.g., `["Jane Doe <jane@example.com>"]`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub authors: Vec<String>,

    /// SPDX license identifier (e.g., `"Apache-2.0"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub license: Option<String>,

    /// Manifest schema edition for forward compatibility.
    #[serde(
        default = "default_edition",
        skip_serializing_if = "is_default_edition"
    )]
    pub edition: String,

    /// Source code repository URL.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub repository: Option<String>,

    /// Package type for the registry.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "package-type"
    )]
    pub package_type: Option<PackageType>,

    /// Registry categories (comma-separated or array).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub categories: Vec<String>,

    /// C++ language standard (e.g., `"c++17"`, `"c++20"`, `"c++23"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub standard: Option<String>,

    /// Rust edition override (e.g., `"2021"`). Used by cargo_gen.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rust_edition: Option<String>,

    /// Crate target type: "bin" (default), "lib", or "both".
    #[serde(
        default,
        skip_serializing_if = "TargetType::is_default",
        rename = "type"
    )]
    pub target_type: TargetType,
}

impl Default for PackageInfo {
    fn default() -> Self {
        Self {
            name: String::new(),
            version: "0.0.0".to_string(),
            description: None,
            authors: vec![],
            license: None,
            edition: default_edition(),
            repository: None,
            package_type: None,
            categories: vec![],
            standard: None,
            rust_edition: None,
            target_type: TargetType::default(),
        }
    }
}

/// Crate target type.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum TargetType {
    #[default]
    Bin,
    Lib,
    Both,
}

impl TargetType {
    fn is_default(&self) -> bool {
        *self == Self::Bin
    }
}

/// Multi-crate workspace configuration under `[workspace]`.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkspaceConfig {
    /// Glob patterns for workspace members (e.g., `["crates/*"]`).
    #[serde(default)]
    pub members: Vec<String>,

    /// Glob patterns to exclude from membership.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub exclude: Vec<String>,

    /// Shared dependencies inherited by members via `workspace = true`.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub dependencies: BTreeMap<String, DependencyValue>,
}

fn default_edition() -> String {
    "1".to_string()
}

fn is_default_edition(s: &str) -> bool {
    s == "1"
}

/// Package type for registry classification.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PackageType {
    Node,
    Driver,
    Tool,
    Algorithm,
    Model,
    Message,
    App,
}

impl fmt::Display for PackageType {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Node => write!(f, "node"),
            Self::Driver => write!(f, "driver"),
            Self::Tool => write!(f, "tool"),
            Self::Algorithm => write!(f, "algorithm"),
            Self::Model => write!(f, "model"),
            Self::Message => write!(f, "message"),
            Self::App => write!(f, "app"),
        }
    }
}

// ─── C++ configuration ──────────────────────────────────────────────────────

/// C++ build configuration under `[cpp]` in horus.toml.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CppConfig {
    /// Override the C++ compiler (e.g., `"clang++"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub compiler: Option<String>,

    /// Additional CMake arguments injected into the generated CMakeLists.txt.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cmake_args: Vec<String>,

    /// Cross-compilation toolchain target (e.g., `"aarch64"`, `"armv7"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub toolchain: Option<String>,

    /// How the HORUS C++ runtime is linked: `"static"` (default) or
    /// `"shared"`.
    ///
    /// Static linking puts the whole runtime in every node binary — about
    /// 2.0 MB stripped per binary in release, and 78 MB in debug. A robot
    /// running a dozen nodes pays that a dozen times, which is the difference
    /// between fitting on a flash partition and not. `"shared"` links
    /// `libhorus_cpp.so` instead and leaves the node binary at tens of
    /// kilobytes, at the cost of having to ship the library beside it.
    ///
    /// `run_cpp` reads this key out of the manifest directly rather than
    /// through this struct, so it worked before this field existed — but
    /// `manifest_lint` did not know the key, so `horus check` reported a
    /// working setting as an unknown key with "it has no effect". Accepting a
    /// setting that does nothing and rejecting one that works are the same
    /// lie; the field is here so the schema, `horus check` and `horus doctor`
    /// all agree with the build.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub link: Option<String>,
}

/// `[rust]` — Rust/Cargo build configuration in horus.toml.
///
/// `.horus/Cargo.toml` is generated from `horus.toml` and rewritten whenever
/// `horus.toml` is newer, so anything added to it by hand is destroyed on the
/// next build. `[cpp]` has forwarded settings to CMake all along; Rust had no
/// equivalent, which left a cargo feature, a profile setting or an extra patch
/// with no supported way to be expressed. The documentation's own answer was to
/// edit the generated file.
///
/// Contents are merged verbatim into the generated manifest — all but
/// `rustflags`, which Cargo.toml cannot express at all and which goes to a
/// generated `.cargo/config.toml` instead. Kept to the sections HORUS
/// does not itself write, so there is nothing to conflict with:
/// `[dependencies]` is deliberately absent, because `horus.toml` already has a
/// `[dependencies]` table that `horus cargo add` round-trips through, and a
/// second channel would let the same crate be written twice.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct RustConfig {
    /// Rust edition for the generated package. Overrides `[package].rust_edition`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edition: Option<String>,

    /// `[features]` — name to list of enabled features.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg_attr(feature = "schema", schemars(with = "Option<serde_json::Value>"))]
    pub features: Option<toml::value::Table>,

    /// `[profile.*]` — `opt-level`, `lto`, `debug`, `panic`, and friends.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg_attr(feature = "schema", schemars(with = "Option<serde_json::Value>"))]
    pub profile: Option<toml::value::Table>,

    /// `[patch.*]` — merged with the patches HORUS emits for its own git
    /// sources. HORUS's entries win a key collision, with a warning.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg_attr(feature = "schema", schemars(with = "Option<serde_json::Value>"))]
    pub patch: Option<toml::value::Table>,

    /// `[build-dependencies]`.
    #[serde(
        default,
        rename = "build-dependencies",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "schema", schemars(with = "Option<serde_json::Value>"))]
    pub build_dependencies: Option<toml::value::Table>,

    /// `[lints]`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg_attr(feature = "schema", schemars(with = "Option<serde_json::Value>"))]
    pub lints: Option<toml::value::Table>,

    /// `[target.*]` — per-target dependencies and settings.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg_attr(feature = "schema", schemars(with = "Option<serde_json::Value>"))]
    pub target: Option<toml::value::Table>,

    /// `rustflags` — flags handed to every `rustc` invocation for this project.
    ///
    /// The odd one out in this struct: everything above is a Cargo.toml
    /// section and rides the passthrough into the generated manifest, but
    /// Cargo.toml has no rustflags slot at all. The only homes cargo offers are
    /// the `RUSTFLAGS` environment variable and `[build] rustflags` in a cargo
    /// *config* file, so this one is emitted to a generated
    /// `.cargo/config.toml` in the project root instead — see
    /// `cargo_gen::write_cargo_config` for why cargo finds it there and not
    /// under `.horus/`, and for what happens when the project already has a
    /// `.cargo/config.toml` of its own. An exported `RUSTFLAGS` still wins,
    /// because that is cargo's own precedence and quietly overriding a variable
    /// the user set by hand would be the worse surprise.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rustflags: Vec<String>,
}

impl RustConfig {
    /// Nothing to emit.
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }
}

// ─── Dependency types ────────────────────────────────────────────────────────

/// Source of a dependency.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
#[derive(Default)]
pub enum DepSource {
    /// Horus registry (default when no source specified).
    #[default]
    Registry,
    /// Rust crates from crates.io.
    #[serde(rename = "crates.io")]
    CratesIo,
    /// Python packages from PyPI.
    #[serde(rename = "pypi")]
    PyPI,
    /// System package (apt, brew, etc.).
    System,
    /// Local path dependency.
    Path,
    /// Git repository dependency.
    Git,
}

impl std::fmt::Display for DepSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Registry => write!(f, "registry"),
            Self::CratesIo => write!(f, "crates.io"),
            Self::PyPI => write!(f, "pypi"),
            Self::System => write!(f, "system"),
            Self::Path => write!(f, "path"),
            Self::Git => write!(f, "git"),
        }
    }
}

/// Detailed dependency specification.
///
/// Used when a dependency needs more than just a version string.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct DetailedDependency {
    /// Version requirement (e.g., "1.0", ">=1.24", "^2.0").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub version: Option<String>,

    /// Dependency source.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<DepSource>,

    /// Cargo/Python features to enable.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub features: Vec<String>,

    /// Whether this dependency is optional.
    #[serde(default, skip_serializing_if = "is_false")]
    pub optional: bool,

    /// Local path (for source = "path").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path: Option<String>,

    /// Git repository URL (for source = "git").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub git: Option<String>,

    /// Git branch (for source = "git").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub branch: Option<String>,

    /// Git tag (for source = "git").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tag: Option<String>,

    /// Git revision (for source = "git").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rev: Option<String>,

    /// Apt package name for system dependencies (e.g., `"libeigen3-dev"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub apt: Option<String>,

    /// CMake package name for `find_package()` (e.g., `"Eigen3"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cmake_package: Option<String>,

    /// Language this dependency belongs to (e.g., `"cpp"`, `"rust"`, `"python"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lang: Option<String>,

    /// Inherit version/source/features from `[workspace.dependencies]`.
    #[serde(default, skip_serializing_if = "is_false")]
    pub workspace: bool,
}

fn is_false(b: &bool) -> bool {
    !*b
}

impl DetailedDependency {
    /// Resolve the effective source of this dependency.
    ///
    /// If `source` is explicitly set, use it.
    /// Otherwise, infer from `path` / `git` fields, defaulting to Registry.
    pub fn effective_source(&self) -> DepSource {
        if let Some(ref s) = self.source {
            return s.clone();
        }
        if self.path.is_some() {
            return DepSource::Path;
        }
        if self.git.is_some() {
            return DepSource::Git;
        }
        DepSource::Registry
    }
}

/// Dependency value: either a simple version string or a detailed table.
///
/// - Simple: `serde = "1.0"` → `DependencyValue::Simple("1.0")`
/// - Detailed: `serde = { version = "1.0", features = ["derive"] }` → `DependencyValue::Detailed(...)`
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(untagged)]
#[allow(clippy::large_enum_variant)]
pub enum DependencyValue {
    /// Version string only (e.g., `"1.0"`, `">=1.24"`, `"^2.0"`).
    /// Defaults to horus registry source.
    Simple(String),

    /// Full dependency specification.
    Detailed(DetailedDependency),
}

impl DependencyValue {
    /// Get the version string, if any.
    pub fn version(&self) -> Option<&str> {
        match self {
            Self::Simple(v) => Some(v),
            Self::Detailed(d) => d.version.as_deref(),
        }
    }

    /// Get the effective source of this dependency.
    pub fn effective_source(&self) -> DepSource {
        match self {
            Self::Simple(_) => DepSource::Registry,
            Self::Detailed(d) => d.effective_source(),
        }
    }

    /// Get features, if any.
    pub fn features(&self) -> &[String] {
        match self {
            Self::Simple(_) => &[],
            Self::Detailed(d) => &d.features,
        }
    }

    /// Check if this is a crates.io dependency.
    pub fn is_crates_io(&self) -> bool {
        self.effective_source() == DepSource::CratesIo
    }

    /// Check if this is a PyPI dependency.
    pub fn is_pypi(&self) -> bool {
        self.effective_source() == DepSource::PyPI
    }

    /// Check if this is a registry dependency.
    pub fn is_registry(&self) -> bool {
        self.effective_source() == DepSource::Registry
    }

    /// Check if this is a path dependency.
    pub fn is_path(&self) -> bool {
        self.effective_source() == DepSource::Path
    }
}

// ─── Driver values ──────────────────────────────────────────────────────────

/// Driver configuration value.
///
/// Three forms:
/// - Config table: `[drivers.arm]` with a source key (`use`/`package`/`node`) + params
/// - Simple string: `camera = "opencv"` (backend name → feature flags)
/// - Enable bool: `camera = true` (enable with default backend)
///
/// The `Config` variant must be first — `#[serde(untagged)]` tries variants
/// in order, and TOML tables must match before scalar strings/bools.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(untagged)]
#[allow(clippy::large_enum_variant)]
pub enum DriverValue {
    /// Config table: `[drivers.arm]` with a source key + params.
    Config(DriverTableConfig),
    /// Backend name string, e.g., `"opencv"`.
    Backend(String),
    /// Enable with default backend.
    Enabled(bool),
}

/// Structured driver configuration from a `[drivers.NAME]` TOML table.
///
/// Use exactly one source key — `use` (the unified key), `package`, or `node`.
/// The legacy shortname key is read as a fallback for `use`. All other keys are
/// captured in `params` and passed to the driver factory at runtime.
///
/// # Examples
///
/// ```toml
/// # Built-in driver (pre-installed hardware support)
/// [drivers.arm]
/// use = "dynamixel"
/// port = "/dev/ttyUSB0"
/// baudrate = 1000000
/// servo_ids = [1, 2, 3, 4, 5, 6]
///
/// # Registry package (community/vendor driver)
/// [drivers.force_sensor]
/// package = "horus-driver-ati-netft"
/// address = "192.168.1.100"
///
/// # Local code (user's own driver registered via register_driver!)
/// [drivers.conveyor]
/// node = "ConveyorDriver"
/// port = "/dev/ttyACM0"
/// baudrate = 57600
/// ```
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DriverTableConfig {
    /// Node type name — the new unified source key (e.g., `"dynamixel"`, `"rplidar"`).
    /// Replaces the legacy source keys.
    #[serde(default, skip_serializing_if = "Option::is_none", rename = "use")]
    pub use_name: Option<String>,
    /// Simulation flag — when true, replaced by sim stub when `horus run --sim`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sim: Option<bool>,
    /// Legacy driver shortname — use `use` instead.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub terra: Option<String>,
    /// Registry package name (e.g., `"horus-driver-ati-netft"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub package: Option<String>,
    /// Local node struct name registered via `register_driver!` (e.g., `"ConveyorDriver"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub node: Option<String>,
    /// HORUS topic for sensor data output (e.g., `"sensors/imu"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub topic: Option<String>,
    /// HORUS topic for joint/state output (e.g., `"arm/joint_states"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub topic_state: Option<String>,
    /// HORUS topic for command input (e.g., `"arm/joint_commands"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub topic_command: Option<String>,
    /// Rust crate name from crates.io — `crate = "rplidar-driver"`.
    #[serde(default, skip_serializing_if = "Option::is_none", rename = "crate")]
    pub crate_name: Option<String>,
    /// Crate source identifier (e.g., `"crates-io"`). Implied when `crate` is present.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Python package name from PyPI — `pip = "adafruit-bno055"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pip: Option<String>,
    /// External binary path — `exec = "./realsense_bridge"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exec: Option<String>,
    /// Simulated by a simulator plugin — `simulated = true`.
    #[serde(default, skip_serializing_if = "Option::is_none", alias = "sim3d")]
    pub simulated: Option<bool>,
    /// CLI arguments for exec drivers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub args: Option<Vec<String>>,
    /// All remaining keys — passed to the driver factory as `DriverParams`.
    ///
    /// `toml::Value` has no `JsonSchema` impl, and `#[serde(flatten)]` forces
    /// schemars to describe the field, so under the `schema` feature this is
    /// modelled as an arbitrary JSON map — which is what it is: driver-defined
    /// keys with no fixed shape.
    #[cfg_attr(
        feature = "schema",
        schemars(with = "std::collections::HashMap<String, serde_json::Value>")
    )]
    #[serde(flatten)]
    pub params: std::collections::HashMap<String, toml::Value>,
}

// ─── [hooks] ────────────────────────────────────────────────────────────────

/// Pre/post action hooks that run automatically before/after commands.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct HooksConfig {
    /// Hooks to run before `horus run` (e.g., `["fmt", "lint"]`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pre_run: Vec<String>,

    /// Hooks to run before `horus build`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pre_build: Vec<String>,

    /// Hooks to run before `horus test`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pre_test: Vec<String>,

    /// Hooks to run after `horus test`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub post_test: Vec<String>,

    /// Hooks to run after `horus run` exits.
    ///
    /// Only `test` had a post hook, so the one point a robotics user most
    /// wants — teardown after a run, to release hardware, park an arm or
    /// power down a bus — did not exist, and nothing explained the asymmetry.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub post_run: Vec<String>,

    /// Hooks to run after `horus build`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub post_build: Vec<String>,
}

impl HooksConfig {
    pub fn is_empty(&self) -> bool {
        self.pre_run.is_empty()
            && self.post_run.is_empty()
            && self.post_build.is_empty()
            && self.pre_build.is_empty()
            && self.pre_test.is_empty()
            && self.post_test.is_empty()
    }
}

// ─── [ignore] ───────────────────────────────────────────────────────────────

/// Patterns to exclude during file scanning.
#[cfg_attr(feature = "schema", derive(JsonSchema))]
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct IgnoreConfig {
    /// File glob patterns to ignore (e.g., `["debug_*.py", "**/experiments/**"]`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub files: Vec<String>,

    /// Directory names to ignore (e.g., `["old/", "experiments/"]`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub directories: Vec<String>,

    /// Package names to skip during auto-install (e.g., `["ipython"]`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub packages: Vec<String>,
}

impl IgnoreConfig {
    pub fn is_empty(&self) -> bool {
        self.files.is_empty() && self.directories.is_empty() && self.packages.is_empty()
    }
}

/// What is wrong with a manifest, as opposed to where.
///
/// The three cases need different words. A file that omits `name` parsed
/// perfectly well, so calling it a "parse error" sends the reader looking for a
/// syntax mistake that is not there; a file with an unclosed string genuinely
/// did not parse. Reporting both as the same thing left them indistinguishable.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ManifestErrorKind {
    /// Valid TOML, but a key the schema requires is absent.
    ///
    /// `table` is the `[section]` the key belongs to, when it can be recovered.
    /// It is the only way to tell `[package].name` from `[robot].name`: `toml`
    /// reports both as ``missing field `name` `` and suppresses its own
    /// `in `...`` hint whenever a span is available.
    MissingField {
        field: String,
        table: Option<String>,
    },
    /// Valid TOML that does not match the schema — wrong type, unknown key,
    /// duplicate key.
    Schema,
    /// Not TOML at all.
    Syntax,
}

/// One validation finding, and the manifest key it is about.
///
/// The key is what lets a caller turn "Version 'x' is not valid semver" into
/// `horus.toml:3:1: ...` — it is looked up with
/// [`crate::manifest_lint::locate_key`]. Dotted, as the user would search for
/// it: `package.version`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ManifestIssue {
    pub message: String,
    pub key: Option<String>,
}

impl ManifestIssue {
    /// A finding about `key`.
    pub fn about(key: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            key: Some(key.into()),
        }
    }
}

impl std::fmt::Display for ManifestIssue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

/// A manifest that could not be loaded, with the position of the problem.
///
/// Carried through `anyhow` rather than stringified at the throw site, so a
/// caller that wants to react to the *kind* of failure — `horus doctor` wants
/// to say something different for each — can recover it with
/// [`anyhow::Error::downcast_ref`], and one that only wants to print it can use
/// `Display` and get the same text as before.
#[derive(Debug, Clone)]
pub struct ManifestError {
    pub kind: ManifestErrorKind,
    /// The file the problem is in. Its parent is the project root, which is how
    /// a caller recovers the root when loading failed.
    pub file: PathBuf,
    pub line: Option<usize>,
    pub col: Option<usize>,
    /// `toml`'s own message, e.g. ``missing field `name` ``.
    pub detail: String,
}

impl ManifestError {
    /// `path:line:col`, or just `path` when the error carries no span.
    pub fn location(&self) -> String {
        match (self.line, self.col) {
            (Some(line), Some(col)) => format!("{}:{line}:{col}", self.file.display()),
            _ => self.file.display().to_string(),
        }
    }

    /// A one-line summary naming the *class* of problem, for callers that show
    /// a heading and the detail separately.
    pub fn headline(&self) -> &'static str {
        match self.kind {
            ManifestErrorKind::MissingField { .. } => "horus.toml is missing a required field",
            ManifestErrorKind::Schema => "horus.toml does not match the schema",
            ManifestErrorKind::Syntax => "horus.toml is not valid TOML",
        }
    }
}

impl std::fmt::Display for ManifestError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.location(), self.detail)?;
        if let ManifestErrorKind::MissingField {
            table: Some(table), ..
        } = &self.kind
        {
            write!(f, " in table {table}")?;
        }
        if matches!(self.kind, ManifestErrorKind::MissingField { .. }) {
            write!(
                f,
                "\n\nThe file is valid TOML — a required key is absent.\n\
                 Add it, or run `horus new` to generate a complete manifest."
            )?;
        }
        Ok(())
    }
}

impl std::error::Error for ManifestError {}

/// Convert a byte offset into a 1-based line and column.
///
/// Used to turn `toml`'s spans into a location a user can jump to.
fn line_col(content: &str, offset: usize) -> (usize, usize) {
    let offset = offset.min(content.len());
    let before = &content[..offset];
    let line = before.matches('\n').count() + 1;
    let col = before
        .rfind('\n')
        .map(|nl| offset - nl)
        .unwrap_or(offset + 1);
    (line, col)
}

/// The `[section]` header a span points into, if it points at one.
///
/// For a missing required key, `toml` spans the containing table, so the span
/// text begins with the header itself. That is the whole recovery: take the
/// first line and stop at its closing bracket.
///
/// It deliberately declines to guess in the two cases where the span is not a
/// header — an inline table (`package = { version = "0.1.0" }` spans
/// `{ version = "0.1.0" }`) and a dotted key (`package.version = "0.1.0"` spans
/// `package`). Naming a table there would be a fabrication, and `None` reads
/// correctly as "cannot tell".
fn table_header(content: &str, span: &std::ops::Range<usize>) -> Option<String> {
    let text = content.get(span.clone())?.trim_start();
    if !text.starts_with('[') {
        return None;
    }
    let first = text.lines().next()?.trim_end();
    // `[package]` and `[[bin]]` alike: stop after the last consecutive `]`.
    let close = first.find(']')?;
    let end = first[close..].chars().take_while(|c| *c == ']').count() + close;
    Some(first[..end].to_string())
}

/// Where the generated `horus.toml` schema is published.
///
/// `horus schema` printed a schema no URL served, so every project had to
/// vendor its own copy and each one went stale on its own schedule. The
/// documentation site deploys from `horus-docs`, so a file committed under its
/// `public/` directory is live at this address on the next merge, and
/// `published_schema_is_current` in `tests/docs_manifest.rs` fails the build if
/// the committed copy stops matching what the structs generate.
///
/// The host is the documentation site's own, because that site is what serves
/// `public/`. It used to point at a retired hostname long after horus-docs made
/// `docs.horusrobotics.dev` canonical (its commit 2adcb0c pointed the
/// canonicals, sitemap and robots there), which left the one URL `horus schema`
/// stamps into every `$schema` field as the only address in this repository
/// that no longer resolved to the docs — and made
/// `the_configuration_page_publishes_the_schema_url` fail against a page that
/// was in fact publishing the right one.
pub const MANIFEST_SCHEMA_URL: &str =
    "https://docs.horusrobotics.dev/schema/horus.toml.schema.json";

// ─── Unknown-key warning on load ────────────────────────────────────────────

thread_local! {
    /// Manifests already warned about in this process.
    ///
    /// A single command loads the same `horus.toml` several times (feature
    /// resolution, dependency sync, the run itself); repeating the warning once
    /// per load would bury it.
    static LINTED: std::cell::RefCell<std::collections::HashSet<PathBuf>> =
        std::cell::RefCell::new(std::collections::HashSet::new());

    /// Depth of active [`ManifestLintSilence`] guards.
    static LINT_SILENCED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Suppresses the automatic unknown-key warning while it is alive.
///
/// `horus check` reports unknown keys itself — with every line, a
/// did-you-mean, and an exit code — so the terse stderr version would be a
/// second, worse copy printed beside it.
pub struct ManifestLintSilence(());

impl ManifestLintSilence {
    /// Silence the load-time warning until the returned guard is dropped.
    pub fn new() -> Self {
        LINT_SILENCED.with(|c| c.set(c.get() + 1));
        Self(())
    }
}

impl Default for ManifestLintSilence {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for ManifestLintSilence {
    fn drop(&mut self) {
        LINT_SILENCED.with(|c| c.set(c.get().saturating_sub(1)));
    }
}

/// Print unknown keys in `content` to stderr, once per `path` per process.
fn warn_unknown_keys_once(path: &Path, content: &str) {
    if LINT_SILENCED.with(|c| c.get()) > 0 {
        return;
    }
    let first_time = LINTED.with(|seen| seen.borrow_mut().insert(path.to_path_buf()));
    if !first_time {
        return;
    }
    let unknown = crate::manifest_lint::find_unknown_keys(content);
    if unknown.is_empty() {
        return;
    }
    eprintln!(
        "warning: {} has {} key(s) HORUS does not understand",
        path.display(),
        unknown.len()
    );
    for key in &unknown {
        eprintln!("  {}", key.at(path));
    }
    eprintln!("  {}", crate::manifest_lint::UnknownKey::severity_notice());
}

// ─── HorusManifest: loading ─────────────────────────────────────────────────

impl HorusManifest {
    /// Every hardware entry: `[hardware]` plus the legacy `[drivers]` behind it.
    ///
    /// `[hardware]` is the preferred spelling and `[drivers]` the compatibility
    /// one, so a consumer that reads only `drivers` makes the *preferred*
    /// spelling do strictly less than the legacy one. That is what happened:
    /// `doctor` and `native_sync` merged the two, while `cargo_gen` and
    /// `pyproject_gen` read `drivers` alone, so a driver declared under
    /// `[hardware]` generated no Cargo dependency and no PyPI dependency.
    /// Everything that wants "the hardware the project declares" goes through
    /// here so the two spellings cannot drift apart again.
    ///
    /// A name present in both resolves to the `[hardware]` entry.
    pub fn hardware_entries(&self) -> BTreeMap<&str, &DriverValue> {
        let mut merged: BTreeMap<&str, &DriverValue> = BTreeMap::new();
        for (name, value) in &self.hardware {
            merged.insert(name.as_str(), value);
        }
        for (name, value) in &self.drivers {
            merged.entry(name.as_str()).or_insert(value);
        }
        merged
    }
    /// Load manifest from a TOML file path.
    ///
    /// Warns on stderr about keys HORUS does not understand, once per file per
    /// process. Every command reaches a manifest through here, which is the
    /// point: `horus run` and `horus build` used to read a manifest with a
    /// misspelled key and say nothing at all, so the setting did nothing and
    /// the only command that would tell you was `horus check` — the one you had
    /// no reason to run, because everything appeared to work.
    pub fn load_from(path: &Path) -> Result<Self> {
        let content = fs::read_to_string(path)
            .with_context(|| format!("Failed to read manifest: {}", path.display()))?;
        let manifest = Self::parse_str(&content, path)?;
        warn_unknown_keys_once(path, &content);
        Ok(manifest)
    }

    /// Parse manifest text, attributing failures to `path`.
    ///
    /// Split out from [`Self::load_from`] so the diagnostics below are testable
    /// without touching the filesystem.
    pub fn parse_str(content: &str, path: &Path) -> Result<Self> {
        toml::from_str(content).map_err(|e| Self::describe_parse_error(e, content, path))
    }

    /// Turn a `toml` deserialization failure into a message that says what is
    /// actually wrong and where.
    ///
    /// Previously every failure — malformed syntax and a missing required field
    /// alike — surfaced as `TOML parse error: Failed to parse ./horus.toml`,
    /// with no line, no column and no field name. A manifest that simply
    /// omitted `name` was reported as a parse error even though the TOML was
    /// syntactically valid, leaving the two cases indistinguishable.
    fn describe_parse_error(err: toml::de::Error, content: &str, path: &Path) -> anyhow::Error {
        let detail = err.message().trim().to_string();
        let span = err.span();

        // `toml` reports the offending byte range; a line and column is what a
        // user can act on, so convert rather than discard it.
        let (line, col) = match &span {
            Some(s) => {
                let (l, c) = line_col(content, s.start);
                (Some(l), Some(c))
            }
            None => (None, None),
        };

        let kind = if let Some(field) = detail
            .strip_prefix("missing field")
            .map(|rest| rest.trim().trim_matches('`').to_string())
        {
            ManifestErrorKind::MissingField {
                field,
                table: span.as_ref().and_then(|s| table_header(content, s)),
            }
        } else if detail.starts_with("invalid type")
            || detail.starts_with("unknown field")
            || detail.starts_with("duplicate key")
            || detail.starts_with("invalid length")
            || detail.starts_with("invalid value")
        {
            // The TOML parsed; it just does not describe a HORUS manifest.
            ManifestErrorKind::Schema
        } else {
            ManifestErrorKind::Syntax
        };

        anyhow::Error::new(ManifestError {
            kind,
            file: path.to_path_buf(),
            line,
            col,
            detail,
        })
    }

    /// Search upward from the current directory to find and load a manifest.
    ///
    /// Searches for `horus.toml` in the current directory and parent directories.
    /// Returns the manifest and the directory it was found in.
    pub fn find_and_load() -> Result<(Self, PathBuf)> {
        Self::find_and_load_from(std::env::current_dir()?)
    }

    /// Search upward from `start_dir` to find and load a manifest.
    pub fn find_and_load_from(start_dir: PathBuf) -> Result<(Self, PathBuf)> {
        let mut current = start_dir;

        for _ in 0..10 {
            let toml_path = current.join(HORUS_TOML);
            if toml_path.exists() {
                let manifest = Self::load_from(&toml_path)?;
                return Ok((manifest, current));
            }

            if let Some(parent) = current.parent() {
                current = parent.to_path_buf();
            } else {
                break;
            }
        }

        Err(anyhow!(
            "No horus.toml found. Run {} to create a project.",
            "horus new".cyan(),
        ))
    }

    /// Save manifest as TOML to a file path.
    pub fn save_to(&self, path: &Path) -> Result<()> {
        let content =
            toml::to_string_pretty(self).context("Failed to serialize manifest to TOML")?;
        // Atomic write: temp file + rename, so an interrupt mid-write can't corrupt the
        // manifest (see Lockfile::save_to). `rename(2)` is atomic within a filesystem.
        let tmp = path.with_file_name(format!(
            "{}.tmp",
            path.file_name().and_then(|n| n.to_str()).unwrap_or("toml")
        ));
        fs::write(&tmp, &content).with_context(|| format!("Failed to write {}", tmp.display()))?;
        fs::rename(&tmp, path).with_context(|| format!("Failed to persist {}", path.display()))?;
        Ok(())
    }

    // ── Validation ──────────────────────────────────────────────────────

    /// Validate the manifest and return warnings (errors are returned as Err).
    ///
    /// Kept as it was for the callers that only want a yes/no and a message.
    /// Anything that reports *findings* — `horus check` and its `--json` — uses
    /// [`Self::validate_issues`] instead, so each problem keeps the key it is
    /// about and can be printed against the line it is on.
    pub fn validate(&self) -> Result<Vec<String>> {
        let (errors, warnings) = self.validate_issues();
        if !errors.is_empty() {
            let msg = errors
                .iter()
                .enumerate()
                .map(|(i, e)| format!("  {}. {}", i + 1, e.message))
                .collect::<Vec<_>>()
                .join("\n");
            return Err(anyhow!("Manifest validation failed:\n{}", msg));
        }
        Ok(warnings.into_iter().map(|w| w.message).collect())
    }

    /// Validation findings as `(errors, warnings)`, one entry per problem.
    ///
    /// Each finding names the key it is about. `validate()` joined every error
    /// into one string, which is why `horus check --json` reported a single
    /// diagnostic with no line for a manifest with three separate mistakes —
    /// the position was never lost, it was never computed.
    pub fn validate_issues(&self) -> (Vec<ManifestIssue>, Vec<ManifestIssue>) {
        let mut warnings = Vec::new();
        let mut errors = Vec::new();

        // `[sim-drivers]` parses and is then read by nothing. Saying so here
        // means every path that validates a manifest says it, rather than the
        // user discovering it when a real motor moves under `--sim`.
        if !self.sim_drivers.is_empty() {
            warnings.push(ManifestIssue::about(
                "sim-drivers",
                "[sim-drivers] is no longer consulted by any code path — move each \
                 override onto its [hardware] entry as `sim = true`, or `--sim` will \
                 run the real driver",
            ));
        }

        // Virtual workspace: skip package validation, validate workspace config
        if self.is_virtual_workspace() {
            let ws = self.workspace.as_ref().unwrap();
            if ws.members.is_empty() {
                errors.push(ManifestIssue::about(
                    "workspace.members",
                    "Workspace has no members",
                ));
            }
            return (errors, warnings);
        }

        // No workspace and no package name → invalid
        if self.package.name.is_empty() && self.workspace.is_none() {
            errors.push(ManifestIssue::about(
                "package",
                "Missing [package] section with a name",
            ));
        }

        // Name validation
        if !self.package.name.is_empty()
            && (self.package.name.len() < 2 || self.package.name.len() > 64)
        {
            errors.push(ManifestIssue::about(
                "package.name",
                format!(
                    "Package name '{}' must be 2-64 characters",
                    self.package.name
                ),
            ));
        }

        // Check for valid characters
        if !self.package.name.chars().all(|c| {
            c.is_ascii_lowercase()
                || c.is_ascii_digit()
                || c == '-'
                || c == '_'
                || c == '@'
                || c == '/'
        }) {
            errors.push(ManifestIssue::about(
                "package.name",
                format!(
                    "Package name '{}' must contain only lowercase letters, digits, hyphens, underscores, '@', and '/'",
                    self.package.name
                ),
            ));
        }

        // Reserved names
        let reserved = [
            "horus", "core", "std", "lib", "test", "main", "admin", "api", "root", "system",
            "internal", "config", "setup", "install",
        ];
        if reserved.contains(&self.package.name.as_str()) {
            errors.push(ManifestIssue::about(
                "package.name",
                format!("Package name '{}' is reserved", self.package.name),
            ));
        }

        // Version validation
        if semver::Version::parse(&self.package.version).is_err() {
            errors.push(ManifestIssue::about(
                "package.version",
                format!(
                    "Version '{}' is not valid semver (expected e.g., '0.1.0')",
                    self.package.version
                ),
            ));
        }

        // Version strings that reach a native build file verbatim.
        //
        // `horus add pkg@latest` accepts "latest", the registry resolves it,
        // and nothing rejected it in a manifest — but `.horus/Cargo.toml` is
        // generated by copying the string across, so a crates.io dependency
        // written `version = "latest"` produces `serde = "latest"` and cargo
        // answers `failed to parse the version requirement`. The manifest was
        // accepted, `horus check` said "All checks passed!", and the build
        // broke somewhere else entirely.
        for (name, dep) in self
            .dependencies
            .iter()
            .chain(self.dev_dependencies.iter())
            .chain(self.sim_dependencies.iter())
        {
            let Some(version) = dep.version() else {
                continue;
            };
            if version == "*" || semver::VersionReq::parse(version).is_ok() {
                continue;
            }
            let advice = if version == "latest" {
                "write `\"*\"` instead — it means the same thing to the registry and is \
                 the only spelling cargo and pip also accept"
            } else {
                "expected a semver requirement such as `\"1.2\"`, `\"^1.2\"` or `\"*\"`"
            };
            let issue = ManifestIssue::about(
                format!("dependencies.{name}"),
                format!(
                    "Dependency '{name}' has version \"{version}\", which is not a version \
                     requirement: {advice}"
                ),
            );
            // For crates.io and PyPI the string is copied into the generated
            // build file, where cargo and pip reject it outright — that is a
            // broken build, not a style note. The registry resolves "latest"
            // itself, so there it is only non-portable.
            match dep.effective_source() {
                DepSource::CratesIo | DepSource::PyPI => errors.push(issue),
                DepSource::Registry => warnings.push(issue),
                _ => {}
            }
        }

        // Edition validation
        let known_editions = ["1"];
        if !known_editions.contains(&self.package.edition.as_str()) {
            warnings.push(ManifestIssue::about(
                "package.edition",
                format!(
                    "Unknown edition '{}'. Known editions: {}",
                    self.package.edition,
                    known_editions.join(", ")
                ),
            ));
        }

        (errors, warnings)
    }

    // ── Workspace helpers ──────────────────────────────────────────────────

    /// Whether this manifest represents a workspace (virtual or root-package).
    pub fn is_workspace(&self) -> bool {
        self.workspace.is_some()
    }

    /// Whether this is a virtual workspace (has `[workspace]` but no `[package]` name).
    pub fn is_virtual_workspace(&self) -> bool {
        self.workspace.is_some() && self.package.name.is_empty()
    }
}

// ─── Workspace resolution ───────────────────────────────────────────────────

/// Expand workspace member glob patterns and load each member's `horus.toml`.
///
/// Returns `(relative_path, member_manifest)` pairs.
pub fn resolve_workspace_members(
    workspace: &WorkspaceConfig,
    project_dir: &Path,
) -> Result<Vec<(PathBuf, HorusManifest)>> {
    let mut members = Vec::new();
    let mut seen = std::collections::HashSet::new();

    for pattern in &workspace.members {
        let full_pattern = project_dir.join(pattern);
        let pattern_str = full_pattern.to_string_lossy().to_string();

        for entry in glob::glob(&pattern_str)
            .with_context(|| format!("Invalid glob pattern: {}", pattern))?
        {
            let entry = entry?;
            if !entry.is_dir() {
                continue;
            }

            let member_toml = entry.join(HORUS_TOML);
            if !member_toml.exists() {
                continue;
            }

            let relative = entry
                .strip_prefix(project_dir)
                .unwrap_or(&entry)
                .to_path_buf();
            let rel_str = relative.to_string_lossy().to_string();

            // Check exclude patterns
            let excluded = workspace.exclude.iter().any(|exc| {
                glob::Pattern::new(exc)
                    .map(|p| p.matches(&rel_str))
                    .unwrap_or(false)
            });
            if excluded {
                continue;
            }

            if seen.insert(entry.clone()) {
                let manifest = HorusManifest::load_from(&member_toml)?;
                members.push((relative, manifest));
            }
        }
    }

    // Deterministic order. `glob` walks the filesystem, so two calls for the
    // same workspace could return the members in different orders — and both
    // `generate_workspace` and its callers pair this list with the generated
    // member names positionally. A reshuffle there pairs one member's manifest
    // with another member's directory.
    members.sort_by(|a, b| a.0.cmp(&b.0));

    Ok(members)
}

/// Resolve a `workspace = true` dependency from `[workspace.dependencies]`.
///
/// Merges member-specific features on top of the workspace dep.
pub fn resolve_workspace_dep(
    name: &str,
    member_dep: &DetailedDependency,
    workspace_deps: &BTreeMap<String, DependencyValue>,
) -> Result<DependencyValue> {
    let ws_dep = workspace_deps.get(name).ok_or_else(|| {
        anyhow!(
            "Dependency '{}' uses `workspace = true` but not found in [workspace.dependencies]",
            name
        )
    })?;

    if member_dep.features.is_empty() {
        return Ok(ws_dep.clone());
    }

    // Merge member features on top of workspace features
    let mut resolved = ws_dep.clone();
    match &mut resolved {
        DependencyValue::Simple(v) => {
            resolved = DependencyValue::Detailed(DetailedDependency {
                version: Some(v.clone()),
                features: member_dep.features.clone(),
                ..DetailedDependency::default()
            });
        }
        DependencyValue::Detailed(d) => {
            for f in &member_dep.features {
                if !d.features.contains(f) {
                    d.features.push(f.clone());
                }
            }
        }
    }
    Ok(resolved)
}

// ─── Surgical manifest editing (preserves comments/formatting) ───────────────
//
// `save_to` reserializes the whole typed struct via serde, which DESTROYS
// comments, blank lines, key ordering, and any TOML keys the struct does not
// model (e.g. a `[plugin]` section read by the plugin system). The
// `horus add` / `horus remove` commands only mutate a single dependency, so
// instead of round-tripping through the struct they load the manifest as a
// `toml_edit::DocumentMut`, apply a surgical edit to one key, and write the DOM
// back — leaving everything else byte-for-byte identical.
//
// `save_to` remains the right tool for brand-new manifests (`horus new`,
// `horus migrate`) where there is no existing formatting to preserve.

/// Load an existing manifest file as an editable TOML document (preserving
/// comments, blank lines, and ordering).
fn load_manifest_document(path: &Path) -> Result<toml_edit::DocumentMut> {
    let content = fs::read_to_string(path)
        .with_context(|| format!("Failed to read manifest: {}", path.display()))?;
    // Same reasoning as `describe_parse_error`: `toml_edit::TomlError` knows the
    // byte offset of the problem, and `.context("Failed to parse …")` replaced
    // it with a sentence that names neither the line nor the mistake.
    content.parse::<toml_edit::DocumentMut>().map_err(|e| {
        let position = match e.span() {
            Some(span) => {
                let (line, col) = line_col(&content, span.start);
                format!("{}:{line}:{col}", path.display())
            }
            None => path.display().to_string(),
        };
        anyhow!("{position}: {}", e.message())
    })
}

/// Write an editable TOML document back atomically (temp file + rename), so an
/// interrupt mid-write can't corrupt the manifest. Mirrors [`HorusManifest::save_to`].
fn write_manifest_document(path: &Path, doc: &toml_edit::DocumentMut) -> Result<()> {
    let content = doc.to_string();
    let tmp = path.with_file_name(format!(
        "{}.tmp",
        path.file_name().and_then(|n| n.to_str()).unwrap_or("toml")
    ));
    fs::write(&tmp, &content).with_context(|| format!("Failed to write {}", tmp.display()))?;
    fs::rename(&tmp, path).with_context(|| format!("Failed to persist {}", path.display()))?;
    Ok(())
}

/// Recursively convert a parsed [`toml::Value`] into a [`toml_edit::Value`],
/// rendering nested tables as *inline* tables — the conventional, compact form
/// for a dependency entry (`serde = { version = "1.0", features = [...] }`).
fn toml_value_to_edit_value(value: &toml::Value) -> toml_edit::Value {
    match value {
        toml::Value::String(s) => toml_edit::Value::from(s.as_str()),
        toml::Value::Integer(i) => toml_edit::Value::from(*i),
        toml::Value::Float(f) => toml_edit::Value::from(*f),
        toml::Value::Boolean(b) => toml_edit::Value::from(*b),
        toml::Value::Datetime(dt) => {
            // Dependency/driver values never contain datetimes in practice; parse
            // the canonical string form, falling back to a plain string on any
            // error so this can never panic.
            dt.to_string()
                .parse::<toml_edit::Value>()
                .unwrap_or_else(|_| toml_edit::Value::from(dt.to_string()))
        }
        toml::Value::Array(arr) => {
            let mut out = toml_edit::Array::new();
            for elem in arr {
                out.push(toml_value_to_edit_value(elem));
            }
            toml_edit::Value::Array(out)
        }
        toml::Value::Table(map) => {
            let mut inline = toml_edit::InlineTable::new();
            for (k, v) in map {
                inline.insert(k, toml_value_to_edit_value(v));
            }
            toml_edit::Value::InlineTable(inline)
        }
    }
}

/// Serialize any manifest value (`DependencyValue`, `DriverValue`, …) into a
/// `toml_edit::Item` ready for insertion, honoring serde `skip_serializing_if`
/// so absent/default fields are omitted.
fn serialize_to_edit_item<T: Serialize>(value: &T) -> Result<toml_edit::Item> {
    let value =
        toml::Value::try_from(value).context("Failed to serialize dependency value to TOML")?;
    Ok(toml_edit::Item::Value(toml_value_to_edit_value(&value)))
}

/// Surgically insert or update `key` in the `[table]` section of an existing
/// manifest file, preserving comments, blank lines, key ordering, and any
/// unmodeled keys elsewhere in the file.
///
/// - Creates the `[table]` section if absent (appended at end of file).
/// - If `key` already exists, its value is replaced in place; the key's leading
///   comments are retained (its own trailing inline comment, if any, is lost).
/// - `value` is any `Serialize` type; detailed forms render as inline tables.
///
/// The caller is responsible for ensuring `path` exists — this is a
/// mutate-existing helper, never a create path.
pub fn upsert_manifest_entry<T: Serialize>(
    path: &Path,
    table: &str,
    key: &str,
    value: &T,
) -> Result<()> {
    let mut doc = load_manifest_document(path)?;
    let item = serialize_to_edit_item(value)?;

    let root = doc.as_table_mut();
    if root.get(table).is_none() {
        root.insert(table, toml_edit::Item::Table(toml_edit::Table::new()));
    }
    let tbl = root
        .get_mut(table)
        .and_then(|it| it.as_table_mut())
        .ok_or_else(|| {
            anyhow!(
                "`[{}]` in {} is not a table; cannot edit",
                table,
                path.display()
            )
        })?;
    // Update in place when the key already exists — replacing only the value
    // slot keeps the existing key's leading decor (comments/blank lines).
    // `Table::insert` would instead reset that decor, so it is only used to
    // append a brand-new key.
    match tbl.get_mut(key) {
        Some(existing) => *existing = item,
        None => {
            tbl.insert(key, item);
        }
    }

    write_manifest_document(path, &doc)
}

/// Surgically remove `key` from any of the given `tables` in an existing
/// manifest file, preserving formatting. Returns the names of the tables the
/// key was actually removed from.
///
/// Empty tables are intentionally left in place: pruning them would delete the
/// table header's leading comments, which the caller may want to keep.
pub fn remove_manifest_entry(path: &Path, tables: &[&str], key: &str) -> Result<Vec<String>> {
    let mut doc = load_manifest_document(path)?;
    let root = doc.as_table_mut();
    let mut removed = Vec::new();

    for &table in tables {
        if let Some(tbl) = root.get_mut(table).and_then(|it| it.as_table_mut()) {
            if tbl.remove(key).is_some() {
                removed.push(table.to_string());
            }
        }
    }

    if !removed.is_empty() {
        write_manifest_document(path, &doc)?;
    }
    Ok(removed)
}

// ─── Schema generation ──────────────────────────────────────────────────────

/// Generate a JSON Schema for the `horus.toml` manifest format.
///
/// Requires the `schema` feature to be enabled.
#[cfg(feature = "schema")]
pub fn generate_manifest_schema() -> String {
    let mut schema = schemars::schema_for!(HorusManifest);
    // The identity of the schema, not a decoration: an editor that has fetched
    // it once can tell the file it has is this schema, and a reader who finds a
    // vendored copy can tell where the current one lives. The URL is served
    // from the documentation site, which deploys on every merge — see
    // MANIFEST_SCHEMA_URL.
    schema.insert(
        "$id".to_string(),
        serde_json::Value::String(MANIFEST_SCHEMA_URL.to_string()),
    );
    serde_json::to_string_pretty(&schema).expect("Failed to serialize JSON Schema")
}

#[cfg(all(test, feature = "schema"))]
#[test]
fn schema_generation_works() {
    let schema = generate_manifest_schema();
    assert!(schema.contains("HorusManifest"));
    assert!(schema.contains("package"));
    assert!(schema.contains("drivers"));
}

// ─── Tests ──────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    /// `glob` walks the filesystem, so the member list has to be sorted or two
    /// resolutions of one workspace can disagree — and both the workspace
    /// generator and its callers pair the list with generated names
    /// positionally.
    #[test]
    fn resolve_workspace_members_is_sorted_and_stable() {
        let dir = tempfile::tempdir().unwrap();
        for name in ["zzz", "aaa", "mmm"] {
            let member = dir.path().join("crates").join(name);
            std::fs::create_dir_all(&member).unwrap();
            std::fs::write(
                member.join("horus.toml"),
                format!("[package]\nname = \"{name}\"\nversion = \"0.1.0\"\n"),
            )
            .unwrap();
        }
        let ws = WorkspaceConfig {
            members: vec!["crates/*".to_string()],
            exclude: vec![],
            dependencies: std::collections::BTreeMap::new(),
        };

        let first = resolve_workspace_members(&ws, dir.path()).unwrap();
        let second = resolve_workspace_members(&ws, dir.path()).unwrap();
        let names: Vec<String> = first
            .iter()
            .map(|(dir, _)| dir.file_name().unwrap().to_string_lossy().to_string())
            .collect();
        assert_eq!(names, vec!["aaa", "mmm", "zzz"], "members are not sorted");
        assert_eq!(
            first.iter().map(|(d, _)| d.clone()).collect::<Vec<_>>(),
            second.iter().map(|(d, _)| d.clone()).collect::<Vec<_>>(),
            "two resolutions disagreed"
        );
    }

    // ── TOML parsing ────────────────────────────────────────────────────

    #[test]
    fn parse_minimal_toml() {
        let toml = r#"
[package]
name = "my-robot"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        assert_eq!(manifest.package.name, "my-robot");
        assert_eq!(manifest.package.version, "0.1.0");
        assert_eq!(manifest.package.edition, "1");
        assert!(manifest.drivers.is_empty());
        assert!(manifest.enable.is_empty());
    }

    #[test]
    fn parse_full_toml() {
        let toml = r#"
enable = ["cuda", "editor"]

[package]
name = "advanced-robot"
version = "1.0.0"
description = "A mobile robot controller"
authors = ["Jane Doe <jane@example.com>"]
license = "Apache-2.0"
edition = "1"
repository = "https://github.com/org/robot"
package-type = "node"
categories = ["robotics", "navigation"]

[drivers]
camera = "opencv"
lidar = "rplidar-a2"

[ignore]
files = ["debug_*.py"]
directories = ["old/"]
packages = ["ipython"]
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        assert_eq!(manifest.package.name, "advanced-robot");
        assert_eq!(manifest.package.package_type, Some(PackageType::Node));
        assert_eq!(manifest.package.categories, vec!["robotics", "navigation"]);
        assert_eq!(manifest.drivers.len(), 2);
        assert_eq!(manifest.ignore.files.len(), 1);
        assert_eq!(manifest.ignore.directories.len(), 1);
        assert_eq!(manifest.ignore.packages.len(), 1);
        assert_eq!(manifest.enable, vec!["cuda", "editor"]);
    }

    #[test]
    fn parse_drivers_both_forms() {
        let toml = r#"
[package]
name = "test"
version = "0.1.0"

[drivers]
camera = "opencv"
gps = true
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        assert_eq!(manifest.drivers.len(), 2);
        assert!(matches!(manifest.drivers["camera"], DriverValue::Backend(ref s) if s == "opencv"));
        assert!(matches!(
            manifest.drivers["gps"],
            DriverValue::Enabled(true)
        ));
    }

    // ── Validation ──────────────────────────────────────────────────────

    #[test]
    fn validate_valid_manifest() {
        let toml = r#"
[package]
name = "my-robot"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        manifest.validate().unwrap();
    }

    #[test]
    fn validate_rejects_short_name() {
        let toml = r#"
[package]
name = "x"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        manifest.validate().unwrap_err();
    }

    #[test]
    fn validate_rejects_reserved_name() {
        let toml = r#"
[package]
name = "horus"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        manifest.validate().unwrap_err();
    }

    #[test]
    fn validate_rejects_bad_version() {
        let toml = r#"
[package]
name = "my-robot"
version = "not-semver"
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        manifest.validate().unwrap_err();
    }

    // ── Round-trip ──────────────────────────────────────────────────────

    #[test]
    fn toml_roundtrip() {
        let manifest = HorusManifest {
            package: PackageInfo {
                name: "test-project".to_string(),
                version: "0.1.0".to_string(),
                description: Some("A test project".to_string()),
                authors: vec!["Test Author".to_string()],
                license: Some("MIT".to_string()),
                edition: "1".to_string(),
                repository: None,
                package_type: None,
                categories: vec![],
                standard: None,
                rust_edition: None,
                target_type: TargetType::default(),
            },
            workspace: None,
            robot: None,
            dependencies: BTreeMap::new(),
            dev_dependencies: BTreeMap::new(),
            sim_dependencies: BTreeMap::new(),
            hardware: BTreeMap::new(),
            drivers: {
                let mut d = BTreeMap::new();
                d.insert("camera".into(), DriverValue::Backend("opencv".into()));
                d
            },
            sim_drivers: BTreeMap::new(),
            scripts: BTreeMap::new(),
            ignore: IgnoreConfig::default(),
            enable: vec!["cuda".into()],
            cpp: None,
            rust: None,
            hooks: Default::default(),
            network: None,
        };

        let serialized = toml::to_string_pretty(&manifest).unwrap();
        let deserialized: HorusManifest = toml::from_str(&serialized).unwrap();
        assert_eq!(deserialized.package.name, "test-project");
        assert_eq!(deserialized.drivers.len(), 1);
        assert_eq!(deserialized.enable, vec!["cuda"]);
    }

    // ── E2E lifecycle ─────────────────────────────────────────────────

    #[test]
    fn e2e_lifecycle_create_load_save_reload() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(HORUS_TOML);

        // 1. Create manifest programmatically and save
        let manifest = HorusManifest {
            package: PackageInfo {
                name: "lifecycle-test".to_string(),
                version: "0.1.0".to_string(),
                description: Some("E2E lifecycle test".to_string()),
                authors: vec![],
                license: None,
                edition: "1".to_string(),
                repository: None,
                package_type: Some(PackageType::Node),
                categories: vec!["robotics".into()],
                standard: None,
                rust_edition: None,
                target_type: TargetType::default(),
            },
            workspace: None,
            robot: None,
            dependencies: BTreeMap::new(),
            dev_dependencies: BTreeMap::new(),
            sim_dependencies: BTreeMap::new(),
            hardware: BTreeMap::new(),
            drivers: {
                let mut d = BTreeMap::new();
                d.insert("camera".into(), DriverValue::Enabled(true));
                d.insert("lidar".into(), DriverValue::Backend("rplidar-a2".into()));
                d
            },
            sim_drivers: BTreeMap::new(),
            scripts: BTreeMap::new(),
            ignore: IgnoreConfig::default(),
            enable: vec!["cuda".into()],
            cpp: None,
            rust: None,
            hooks: Default::default(),
            network: None,
        };
        manifest.save_to(&path).unwrap();
        assert!(path.exists());

        // 2. Load from disk
        let loaded = HorusManifest::load_from(&path).unwrap();
        assert_eq!(loaded.package.name, "lifecycle-test");
        assert_eq!(loaded.drivers.len(), 2);
        assert_eq!(loaded.enable, vec!["cuda"]);
        assert_eq!(loaded.package.package_type, Some(PackageType::Node));

        // 3. Validate
        let warnings = loaded.validate().unwrap();
        assert!(warnings.is_empty(), "unexpected warnings: {:?}", warnings);
    }

    // ── Language detection ───────────────────────────────────────────────

    #[test]
    fn detect_rust_project() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(
            dir.path().join("Cargo.toml"),
            "[package]\nname = \"test\"\n",
        )
        .unwrap();
        let langs = detect_languages(dir.path());
        assert_eq!(langs, vec![Language::Rust]);
    }

    #[test]
    fn detect_python_project_pyproject() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(
            dir.path().join("pyproject.toml"),
            "[project]\nname = \"test\"\n",
        )
        .unwrap();
        let langs = detect_languages(dir.path());
        assert_eq!(langs, vec![Language::Python]);
    }

    #[test]
    fn detect_python_project_requirements() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(dir.path().join("requirements.txt"), "numpy\n").unwrap();
        let langs = detect_languages(dir.path());
        assert_eq!(langs, vec![Language::Python]);
    }

    #[test]
    fn detect_mixed_project() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(dir.path().join("Cargo.toml"), "[package]\n").unwrap();
        fs::write(dir.path().join("pyproject.toml"), "[project]\n").unwrap();
        let langs = detect_languages(dir.path());
        assert_eq!(langs, vec![Language::Rust, Language::Python]);
    }

    #[test]
    fn detect_cpp_project() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(
            dir.path().join("CMakeLists.txt"),
            "cmake_minimum_required(VERSION 3.20)\n",
        )
        .unwrap();
        let langs = detect_languages(dir.path());
        assert_eq!(langs, vec![Language::Cpp]);
    }

    #[test]
    fn detect_ros2_project() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(dir.path().join("package.xml"), "<package>\n").unwrap();
        let langs = detect_languages(dir.path());
        assert_eq!(langs, vec![Language::Ros2]);
    }

    #[test]
    fn detect_no_build_files() {
        let dir = tempfile::tempdir().unwrap();
        let langs = detect_languages(dir.path());
        assert!(langs.is_empty());
    }

    #[test]
    fn detect_languages_or_error_with_no_files() {
        let dir = tempfile::tempdir().unwrap();
        detect_languages_or_error(dir.path()).unwrap_err();
    }

    #[test]
    fn detect_languages_or_error_with_cargo() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(dir.path().join("Cargo.toml"), "[package]\n").unwrap();
        let langs = detect_languages_or_error(dir.path()).unwrap();
        assert_eq!(langs, vec![Language::Rust]);
    }

    // ── Dependency parsing ────────────────────────────────────────────

    #[test]
    fn parse_dependencies_simple() {
        let toml_str = r#"
[package]
name = "my-robot"
version = "0.1.0"

[dependencies]
horus_library = "0.2.0"
my-sensor = "^2.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.dependencies.len(), 2);

        match &manifest.dependencies["horus_library"] {
            DependencyValue::Simple(v) => assert_eq!(v, "0.2.0"),
            _ => panic!("expected simple dep"),
        }
    }

    #[test]
    fn parse_dependencies_detailed() {
        let toml_str = r#"
[package]
name = "my-robot"
version = "0.1.0"

[dependencies]
serde = { version = "1.0", features = ["derive"], source = "crates.io" }
numpy = { version = ">=1.24", source = "pypi" }
my-lib = { path = "../my-lib" }
some-fork = { git = "https://github.com/org/repo", branch = "main" }
libudev-dev = { source = "system" }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.dependencies.len(), 5);

        // serde is crates.io
        assert!(manifest.dependencies["serde"].is_crates_io());
        assert_eq!(manifest.dependencies["serde"].features(), &["derive"]);

        // numpy is pypi
        assert!(manifest.dependencies["numpy"].is_pypi());
        assert_eq!(manifest.dependencies["numpy"].version(), Some(">=1.24"));

        // my-lib is path
        assert!(manifest.dependencies["my-lib"].is_path());

        // libudev-dev is system
        assert_eq!(
            manifest.dependencies["libudev-dev"].effective_source(),
            DepSource::System
        );
    }

    #[test]
    fn parse_dev_dependencies() {
        let toml_str = r#"
[package]
name = "my-robot"
version = "0.1.0"

[dev-dependencies]
criterion = { version = "0.5", source = "crates.io" }
pytest = { version = ">=7.0", source = "pypi" }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.dev_dependencies.len(), 2);
        assert!(manifest.dev_dependencies["criterion"].is_crates_io());
        assert!(manifest.dev_dependencies["pytest"].is_pypi());
    }

    #[test]
    fn parse_scripts() {
        let toml_str = r#"
[package]
name = "my-robot"
version = "0.1.0"

[scripts]
release = "horus run --release"
deploy-pi = "horus deploy robot@192.168.1.5 --release"
test-hw = "cargo test --features hardware"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.scripts.len(), 3);
        assert_eq!(manifest.scripts["release"], "horus run --release");
    }

    #[test]
    fn dep_source_inference() {
        // path dep inferred from path field
        let dep = DependencyValue::Detailed(DetailedDependency {
            version: None,
            source: None,
            features: vec![],
            optional: false,
            path: Some("../my-lib".to_string()),
            git: None,
            branch: None,
            tag: None,
            rev: None,
            apt: None,
            cmake_package: None,
            lang: None,
            workspace: false,
        });
        assert_eq!(dep.effective_source(), DepSource::Path);

        // git dep inferred from git field
        let dep = DependencyValue::Detailed(DetailedDependency {
            version: None,
            source: None,
            features: vec![],
            optional: false,
            path: None,
            git: Some("https://github.com/org/repo".to_string()),
            branch: Some("main".to_string()),
            tag: None,
            rev: None,
            apt: None,
            cmake_package: None,
            lang: None,
            workspace: false,
        });
        assert_eq!(dep.effective_source(), DepSource::Git);

        // explicit source overrides inference
        let dep = DependencyValue::Detailed(DetailedDependency {
            version: Some("1.0".to_string()),
            source: Some(DepSource::CratesIo),
            features: vec![],
            optional: false,
            path: None,
            git: None,
            branch: None,
            tag: None,
            rev: None,
            apt: None,
            cmake_package: None,
            lang: None,
            workspace: false,
        });
        assert_eq!(dep.effective_source(), DepSource::CratesIo);

        // simple dep defaults to registry
        let dep = DependencyValue::Simple("1.0".to_string());
        assert_eq!(dep.effective_source(), DepSource::Registry);
    }

    #[test]
    fn languages_from_deps_detection() {
        let toml_str = r#"
[package]
name = "mixed-bot"
version = "0.1.0"

[dependencies]
serde = { version = "1.0", source = "crates.io" }
numpy = { version = ">=1.24", source = "pypi" }
my-pkg = "^2.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        let langs = manifest.languages_from_deps();
        assert!(langs.contains(&Language::Rust));
        assert!(langs.contains(&Language::Python));
    }

    #[test]
    fn filter_deps_by_source() {
        let toml_str = r#"
[package]
name = "mixed-bot"
version = "0.1.0"

[dependencies]
horus_library = "0.2.0"
serde = { version = "1.0", source = "crates.io" }
tokio = { version = "1.0", features = ["full"], source = "crates.io" }
numpy = { version = ">=1.24", source = "pypi" }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.crates_io_deps().len(), 2);
        assert_eq!(manifest.pypi_deps().len(), 1);
        assert_eq!(manifest.registry_deps().len(), 1);
    }

    #[test]
    fn backward_compat_no_deps_section() {
        // Old horus.toml without [dependencies] should still load fine
        let toml_str = r#"
[package]
name = "old-project"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert!(manifest.dependencies.is_empty());
        assert!(manifest.dev_dependencies.is_empty());
        assert!(manifest.scripts.is_empty());
    }

    // ── DependencyValue helpers ──────────────────────────────────────

    #[test]
    fn dep_value_simple_version() {
        let dep = DependencyValue::Simple("1.0".to_string());
        assert_eq!(dep.version(), Some("1.0"));
        assert!(dep.features().is_empty());
        assert!(dep.is_registry());
        assert!(!dep.is_crates_io());
        assert!(!dep.is_pypi());
        assert!(!dep.is_path());
    }

    #[test]
    fn dep_value_detailed_optional() {
        let dep = DependencyValue::Detailed(DetailedDependency {
            version: Some("1.0".to_string()),
            source: Some(DepSource::CratesIo),
            features: vec!["derive".to_string(), "serde".to_string()],
            optional: true,
            path: None,
            git: None,
            branch: None,
            tag: None,
            rev: None,
            apt: None,
            cmake_package: None,
            lang: None,
            workspace: false,
        });
        assert_eq!(dep.version(), Some("1.0"));
        assert_eq!(dep.features().len(), 2);
        assert!(dep.is_crates_io());
        match dep {
            DependencyValue::Detailed(d) => assert!(d.optional),
            _ => panic!("expected Detailed"),
        }
    }

    #[test]
    fn dep_value_no_version() {
        let dep = DependencyValue::Detailed(DetailedDependency {
            version: None,
            source: Some(DepSource::System),
            features: vec![],
            optional: false,
            path: None,
            git: None,
            branch: None,
            tag: None,
            rev: None,
            apt: None,
            cmake_package: None,
            lang: None,
            workspace: false,
        });
        assert!(dep.version().is_none());
        assert_eq!(dep.effective_source(), DepSource::System);
    }

    // ── Display impls ─────────────────────────────────────────────────

    #[test]
    fn language_display() {
        assert_eq!(format!("{}", Language::Rust), "rust");
        assert_eq!(format!("{}", Language::Python), "python");
        assert_eq!(format!("{}", Language::Cpp), "cpp");
        assert_eq!(format!("{}", Language::Ros2), "ros2");
    }

    #[test]
    fn dep_source_display() {
        assert_eq!(format!("{}", DepSource::Registry), "registry");
        assert_eq!(format!("{}", DepSource::CratesIo), "crates.io");
        assert_eq!(format!("{}", DepSource::PyPI), "pypi");
        assert_eq!(format!("{}", DepSource::System), "system");
        assert_eq!(format!("{}", DepSource::Path), "path");
        assert_eq!(format!("{}", DepSource::Git), "git");
    }

    #[test]
    fn dep_source_default_is_registry() {
        assert_eq!(DepSource::default(), DepSource::Registry);
    }

    #[test]
    fn package_type_display() {
        assert_eq!(format!("{}", PackageType::Node), "node");
        assert_eq!(format!("{}", PackageType::Driver), "driver");
        assert_eq!(format!("{}", PackageType::Tool), "tool");
        assert_eq!(format!("{}", PackageType::Algorithm), "algorithm");
        assert_eq!(format!("{}", PackageType::Model), "model");
        assert_eq!(format!("{}", PackageType::Message), "message");
        assert_eq!(format!("{}", PackageType::App), "app");
    }

    // ── File I/O ──────────────────────────────────────────────────────

    #[test]
    fn load_from_nonexistent_fails() {
        let result = HorusManifest::load_from(Path::new("/tmp/nonexistent_horus_toml_xyz.toml"));
        result.unwrap_err();
    }

    #[test]
    fn load_from_invalid_toml_fails() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(HORUS_TOML);
        fs::write(&path, "this is not valid toml {{{{").unwrap();
        let result = HorusManifest::load_from(&path);
        result.unwrap_err();
    }

    #[test]
    fn save_and_reload() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(HORUS_TOML);

        let manifest = HorusManifest {
            package: PackageInfo {
                name: "save-test".to_string(),
                version: "1.2.3".to_string(),
                description: None,
                authors: vec![],
                license: None,
                edition: "1".to_string(),
                repository: None,
                package_type: None,
                categories: vec![],
                standard: None,
                rust_edition: None,
                target_type: TargetType::default(),
            },
            workspace: None,
            robot: None,
            dependencies: BTreeMap::new(),
            dev_dependencies: BTreeMap::new(),
            sim_dependencies: BTreeMap::new(),
            hardware: BTreeMap::new(),
            drivers: BTreeMap::new(),
            sim_drivers: BTreeMap::new(),
            scripts: BTreeMap::new(),
            ignore: IgnoreConfig::default(),
            enable: vec![],
            cpp: None,
            rust: None,
            hooks: Default::default(),
            network: None,
        };

        manifest.save_to(&path).unwrap();
        let loaded = HorusManifest::load_from(&path).unwrap();
        assert_eq!(loaded.package.name, "save-test");
        assert_eq!(loaded.package.version, "1.2.3");
    }

    // ── Validation edge cases ─────────────────────────────────────────

    #[test]
    fn validate_rejects_empty_name() {
        let toml = r#"
[package]
name = ""
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        manifest.validate().unwrap_err();
    }

    #[test]
    fn validate_name_at_min_length() {
        let toml = r#"
[package]
name = "ab"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        // 2-char name should pass
        manifest.validate().unwrap();
    }

    #[test]
    fn validate_rejects_core_reserved() {
        let toml = r#"
[package]
name = "core"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml).unwrap();
        manifest.validate().unwrap_err();
    }

    // ── path_deps filter ──────────────────────────────────────────────

    #[test]
    fn path_deps_filter() {
        let toml_str = r#"
[package]
name = "dep-filter"
version = "0.1.0"

[dependencies]
my-lib = { path = "../my-lib" }
serde = { version = "1.0", source = "crates.io" }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        let path = manifest.path_deps();
        assert_eq!(path.len(), 1);
        assert!(path.contains_key("my-lib"));
    }

    #[test]
    fn dep_roundtrip_serialization() {
        let toml_str = r#"
[package]
name = "roundtrip-test"
version = "0.1.0"

[dependencies]
horus_library = "0.2.0"
serde = { version = "1.0", features = ["derive"], source = "crates.io" }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        let serialized = toml::to_string_pretty(&manifest).unwrap();
        let reloaded: HorusManifest = toml::from_str(&serialized).unwrap();
        assert_eq!(reloaded.dependencies.len(), 2);
        assert!(reloaded.dependencies["serde"].is_crates_io());
        assert_eq!(reloaded.dependencies["serde"].features(), &["derive"]);
    }

    // ── Battle-testing: edge cases & robustness ──────────────────────

    /// 1. Parse a manifest with ALL sections populated.
    #[test]
    fn battle_parse_all_sections_populated() {
        let toml_str = r#"
enable = ["cuda", "editor", "profiling"]

[package]
name = "mega-robot"
version = "2.3.1"
description = "All sections populated"
authors = ["Alice <alice@example.com>", "Bob <bob@example.com>"]
license = "MIT"
edition = "1"
repository = "https://github.com/softmata/mega-robot"
package-type = "app"
categories = ["robotics", "planning", "simulation"]

[dependencies]
horus_library = "0.2.0"
serde = { version = "1.0", features = ["derive"], source = "crates.io" }
numpy = { version = ">=1.24", source = "pypi" }
my-lib = { path = "../my-lib" }
some-fork = { git = "https://github.com/org/repo", branch = "dev" }
libudev-dev = { source = "system" }
my-registry-pkg = { version = "^3.0", source = "registry" }

[dev-dependencies]
criterion = { version = "0.5", source = "crates.io" }
pytest = { version = ">=7.0", source = "pypi" }

[drivers]
camera = "opencv"
lidar = "rplidar-a2"
gps = true
imu = false

[scripts]
release = "horus run --release"
deploy-pi = "horus deploy robot@192.168.1.5 --release"
test-hw = "cargo test --features hardware"
lint = "cargo clippy -- -D warnings"

[ignore]
files = ["debug_*.py", "*.bak"]
directories = ["old/", "experiments/"]
packages = ["ipython", "debugpy"]
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();

        // Package
        assert_eq!(manifest.package.name, "mega-robot");
        assert_eq!(manifest.package.version, "2.3.1");
        assert_eq!(
            manifest.package.description.as_deref(),
            Some("All sections populated")
        );
        assert_eq!(manifest.package.authors.len(), 2);
        assert_eq!(manifest.package.license.as_deref(), Some("MIT"));
        assert_eq!(
            manifest.package.repository.as_deref(),
            Some("https://github.com/softmata/mega-robot")
        );
        assert_eq!(manifest.package.package_type, Some(PackageType::App));
        assert_eq!(manifest.package.categories.len(), 3);

        // Dependencies — 7 total with mixed sources
        assert_eq!(manifest.dependencies.len(), 7);
        assert!(manifest.dependencies["horus_library"].is_registry());
        assert!(manifest.dependencies["serde"].is_crates_io());
        assert!(manifest.dependencies["numpy"].is_pypi());
        assert!(manifest.dependencies["my-lib"].is_path());
        assert_eq!(
            manifest.dependencies["some-fork"].effective_source(),
            DepSource::Git
        );
        assert_eq!(
            manifest.dependencies["libudev-dev"].effective_source(),
            DepSource::System
        );
        assert!(manifest.dependencies["my-registry-pkg"].is_registry());

        // Dev deps
        assert_eq!(manifest.dev_dependencies.len(), 2);

        // Drivers — 4 total
        assert_eq!(manifest.drivers.len(), 4);
        assert!(matches!(
            manifest.drivers["camera"],
            DriverValue::Backend(_)
        ));
        assert!(matches!(
            manifest.drivers["gps"],
            DriverValue::Enabled(true)
        ));
        assert!(matches!(
            manifest.drivers["imu"],
            DriverValue::Enabled(false)
        ));

        // Scripts
        assert_eq!(manifest.scripts.len(), 4);
        assert_eq!(manifest.scripts["lint"], "cargo clippy -- -D warnings");

        // Ignore
        assert_eq!(manifest.ignore.files.len(), 2);
        assert_eq!(manifest.ignore.directories.len(), 2);
        assert_eq!(manifest.ignore.packages.len(), 2);

        // Enable
        assert_eq!(manifest.enable, vec!["cuda", "editor", "profiling"]);

        // Validate
        let warnings = manifest.validate().unwrap();
        assert!(warnings.is_empty());
    }

    /// 2. Validate rejects names with uppercase letters.
    #[test]
    fn battle_validate_rejects_uppercase_name() {
        let toml_str = r#"
[package]
name = "MyRobot"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        let err = manifest.validate().unwrap_err();
        let msg = format!("{}", err);
        assert!(
            msg.contains("lowercase"),
            "Error should mention lowercase requirement: {}",
            msg
        );
    }

    #[test]
    fn battle_validate_rejects_mixed_case_name() {
        let toml_str = r#"
[package]
name = "my-Robot"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        manifest.validate().unwrap_err();
    }

    /// 3. Validate rejects names with dots, spaces, or special characters.
    #[test]
    fn battle_validate_rejects_name_with_dot() {
        let toml_str = r#"
[package]
name = "my.robot"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        manifest.validate().unwrap_err();
    }

    #[test]
    fn battle_validate_rejects_name_with_space() {
        let toml_str = r#"
[package]
name = "my robot"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        manifest.validate().unwrap_err();
    }

    #[test]
    fn battle_validate_rejects_name_with_special_chars() {
        for name in &[
            "my!robot", "my#robot", "my$robot", "my%robot", "my+robot", "my=robot",
        ] {
            let toml_str = format!(
                r#"
[package]
name = "{}"
version = "0.1.0"
"#,
                name
            );
            let manifest: HorusManifest = toml::from_str(&toml_str).unwrap();
            assert!(
                manifest.validate().is_err(),
                "Name '{}' should be rejected",
                name
            );
        }
    }

    /// 4. Dependencies with ALL source types parse correctly.
    #[test]
    fn battle_all_dep_source_types() {
        let toml_str = r#"
[package]
name = "all-sources"
version = "0.1.0"

[dependencies]
reg-pkg = "1.0"
crate-pkg = { version = "2.0", source = "crates.io" }
pypi-pkg = { version = ">=3.0", source = "pypi" }
path-pkg = { path = "../local-lib" }
git-pkg = { git = "https://github.com/org/repo" }
sys-pkg = { source = "system" }
explicit-registry = { version = "^4.0", source = "registry" }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.dependencies.len(), 7);

        assert_eq!(
            manifest.dependencies["reg-pkg"].effective_source(),
            DepSource::Registry
        );
        assert_eq!(
            manifest.dependencies["crate-pkg"].effective_source(),
            DepSource::CratesIo
        );
        assert_eq!(
            manifest.dependencies["pypi-pkg"].effective_source(),
            DepSource::PyPI
        );
        assert_eq!(
            manifest.dependencies["path-pkg"].effective_source(),
            DepSource::Path
        );
        assert_eq!(
            manifest.dependencies["git-pkg"].effective_source(),
            DepSource::Git
        );
        assert_eq!(
            manifest.dependencies["sys-pkg"].effective_source(),
            DepSource::System
        );
        assert_eq!(
            manifest.dependencies["explicit-registry"].effective_source(),
            DepSource::Registry
        );
    }

    /// 5. Optional deps parse and round-trip correctly.
    #[test]
    fn battle_optional_dep_roundtrip() {
        let toml_str = r#"
[package]
name = "optional-test"
version = "0.1.0"

[dependencies]
serde = { version = "1.0", source = "crates.io", optional = true }
tokio = { version = "1.0", source = "crates.io", optional = false }
simple-dep = "2.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();

        // Check optional flag parsed
        match &manifest.dependencies["serde"] {
            DependencyValue::Detailed(d) => assert!(d.optional, "serde should be optional"),
            _ => panic!("serde should be Detailed"),
        }
        match &manifest.dependencies["tokio"] {
            DependencyValue::Detailed(d) => assert!(!d.optional, "tokio should not be optional"),
            _ => panic!("tokio should be Detailed"),
        }

        // Round-trip
        let serialized = toml::to_string_pretty(&manifest).unwrap();
        let reloaded: HorusManifest = toml::from_str(&serialized).unwrap();

        match &reloaded.dependencies["serde"] {
            DependencyValue::Detailed(d) => {
                assert!(d.optional, "serde should be optional after roundtrip");
                assert_eq!(d.version.as_deref(), Some("1.0"));
                assert_eq!(d.source, Some(DepSource::CratesIo));
            }
            _ => panic!("serde should remain Detailed after roundtrip"),
        }
        // `optional = false` is skip_serializing_if = is_false, so it gets omitted
        // and re-parsed as default (false) — still correct
        match &reloaded.dependencies["tokio"] {
            DependencyValue::Detailed(d) => assert!(!d.optional),
            _ => panic!("tokio should remain Detailed after roundtrip"),
        }
    }

    /// 6. Git deps with tag, rev, branch all parse correctly.
    #[test]
    fn battle_git_deps_tag_rev_branch() {
        let toml_str = r#"
[package]
name = "git-variants"
version = "0.1.0"

[dependencies]
branch-dep = { git = "https://github.com/org/branch-repo", branch = "develop" }
tag-dep = { git = "https://github.com/org/tag-repo", tag = "v1.2.3" }
rev-dep = { git = "https://github.com/org/rev-repo", rev = "abc123def456" }
bare-git = { git = "https://github.com/org/bare-repo" }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();

        // All are git deps
        for name in &["branch-dep", "tag-dep", "rev-dep", "bare-git"] {
            assert_eq!(
                manifest.dependencies[*name].effective_source(),
                DepSource::Git,
                "{} should be Git source",
                name
            );
        }

        // Check specific git fields
        match &manifest.dependencies["branch-dep"] {
            DependencyValue::Detailed(d) => {
                assert_eq!(d.git.as_deref(), Some("https://github.com/org/branch-repo"));
                assert_eq!(d.branch.as_deref(), Some("develop"));
                assert!(d.tag.is_none());
                assert!(d.rev.is_none());
            }
            _ => panic!("expected Detailed"),
        }
        match &manifest.dependencies["tag-dep"] {
            DependencyValue::Detailed(d) => {
                assert_eq!(d.tag.as_deref(), Some("v1.2.3"));
                assert!(d.branch.is_none());
                assert!(d.rev.is_none());
            }
            _ => panic!("expected Detailed"),
        }
        match &manifest.dependencies["rev-dep"] {
            DependencyValue::Detailed(d) => {
                assert_eq!(d.rev.as_deref(), Some("abc123def456"));
                assert!(d.branch.is_none());
                assert!(d.tag.is_none());
            }
            _ => panic!("expected Detailed"),
        }
        match &manifest.dependencies["bare-git"] {
            DependencyValue::Detailed(d) => {
                assert!(d.branch.is_none());
                assert!(d.tag.is_none());
                assert!(d.rev.is_none());
            }
            _ => panic!("expected Detailed"),
        }
    }

    /// 7. `find_and_load_from` searches upward and finds horus.toml in parent.
    #[test]
    fn battle_find_and_load_from_parent_directory() {
        let root = tempfile::tempdir().unwrap();
        let parent_dir = root.path();
        let child_dir = parent_dir.join("src").join("nested");
        fs::create_dir_all(&child_dir).unwrap();

        // Put horus.toml in the parent (root)
        let toml_content = r#"
[package]
name = "found-in-parent"
version = "0.1.0"
"#;
        fs::write(parent_dir.join(HORUS_TOML), toml_content).unwrap();

        // Search from nested child
        let (manifest, found_dir) = HorusManifest::find_and_load_from(child_dir).unwrap();
        assert_eq!(manifest.package.name, "found-in-parent");
        assert_eq!(found_dir, parent_dir);
    }

    /// 8. `find_and_load_from` returns error when no horus.toml within 10 levels.
    #[test]
    fn battle_find_and_load_from_not_found() {
        let root = tempfile::tempdir().unwrap();
        // Create a deeply nested directory (no horus.toml anywhere)
        let mut deep = root.path().to_path_buf();
        for i in 0..12 {
            deep = deep.join(format!("level{}", i));
        }
        fs::create_dir_all(&deep).unwrap();

        let result = HorusManifest::find_and_load_from(deep);
        assert!(result.is_err());
        let err_msg = format!("{}", result.unwrap_err());
        assert!(
            err_msg.contains("No horus.toml found"),
            "Expected 'No horus.toml found' in error: {}",
            err_msg
        );
    }

    /// 9. Filter methods: crates_io_deps, pypi_deps, registry_deps, path_deps.
    #[test]
    fn battle_filter_deps_comprehensive() {
        let toml_str = r#"
[package]
name = "filter-test"
version = "0.1.0"

[dependencies]
reg-a = "1.0"
reg-b = { version = "2.0", source = "registry" }
crate-a = { version = "1.0", source = "crates.io" }
crate-b = { version = "2.0", source = "crates.io", features = ["full"] }
crate-c = { version = "3.0", source = "crates.io" }
pypi-a = { version = ">=1.0", source = "pypi" }
pypi-b = { version = ">=2.0", source = "pypi" }
path-a = { path = "../lib-a" }
path-b = { path = "../lib-b" }
path-c = { path = "../lib-c" }
path-d = { path = "../lib-d" }
git-dep = { git = "https://github.com/org/repo" }
sys-dep = { source = "system" }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.dependencies.len(), 13);

        let crates = manifest.crates_io_deps();
        assert_eq!(crates.len(), 3);
        assert!(crates.contains_key("crate-a"));
        assert!(crates.contains_key("crate-b"));
        assert!(crates.contains_key("crate-c"));

        let pypi = manifest.pypi_deps();
        assert_eq!(pypi.len(), 2);
        assert!(pypi.contains_key("pypi-a"));
        assert!(pypi.contains_key("pypi-b"));

        let registry = manifest.registry_deps();
        assert_eq!(registry.len(), 2);
        assert!(registry.contains_key("reg-a"));
        assert!(registry.contains_key("reg-b"));

        let path = manifest.path_deps();
        assert_eq!(path.len(), 4);
        assert!(path.contains_key("path-a"));
        assert!(path.contains_key("path-b"));
        assert!(path.contains_key("path-c"));
        assert!(path.contains_key("path-d"));

        // git and system deps should not appear in any of the above filters
        assert!(!crates.contains_key("git-dep"));
        assert!(!pypi.contains_key("git-dep"));
        assert!(!registry.contains_key("git-dep"));
        assert!(!path.contains_key("git-dep"));
        assert!(!crates.contains_key("sys-dep"));
    }

    /// 10. Save -> Load round-trip preserves all fields including optional ones.
    #[test]
    fn battle_full_roundtrip_preserves_all_fields() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(HORUS_TOML);

        let manifest = HorusManifest {
            package: PackageInfo {
                name: "roundtrip-full".to_string(),
                version: "3.2.1".to_string(),
                description: Some("Full roundtrip test".to_string()),
                authors: vec![
                    "Alice <alice@example.com>".to_string(),
                    "Bob <bob@example.com>".to_string(),
                ],
                license: Some("Apache-2.0".to_string()),
                edition: "1".to_string(),
                repository: Some("https://github.com/softmata/roundtrip".to_string()),
                package_type: Some(PackageType::Algorithm),
                categories: vec!["planning".to_string(), "ml".to_string()],
                standard: None,
                rust_edition: None,
                target_type: TargetType::default(),
            },
            workspace: None,
            robot: None,
            dependencies: {
                let mut deps = BTreeMap::new();
                deps.insert(
                    "simple-reg".to_string(),
                    DependencyValue::Simple("1.0".to_string()),
                );
                deps.insert(
                    "crate-dep".to_string(),
                    DependencyValue::Detailed(DetailedDependency {
                        version: Some("2.0".to_string()),
                        source: Some(DepSource::CratesIo),
                        features: vec!["feat-a".to_string(), "feat-b".to_string()],
                        optional: true,
                        path: None,
                        git: None,
                        branch: None,
                        tag: None,
                        rev: None,
                        apt: None,
                        cmake_package: None,
                        lang: None,
                        workspace: false,
                    }),
                );
                deps.insert(
                    "git-dep".to_string(),
                    DependencyValue::Detailed(DetailedDependency {
                        version: None,
                        source: Some(DepSource::Git),
                        features: vec![],
                        optional: false,
                        path: None,
                        git: Some("https://github.com/org/repo".to_string()),
                        branch: None,
                        tag: Some("v1.0.0".to_string()),
                        rev: None,
                        apt: None,
                        cmake_package: None,
                        lang: None,
                        workspace: false,
                    }),
                );
                deps.insert(
                    "path-dep".to_string(),
                    DependencyValue::Detailed(DetailedDependency {
                        version: None,
                        source: None,
                        features: vec![],
                        optional: false,
                        path: Some("../local".to_string()),
                        git: None,
                        branch: None,
                        tag: None,
                        rev: None,
                        apt: None,
                        cmake_package: None,
                        lang: None,
                        workspace: false,
                    }),
                );
                deps
            },
            dev_dependencies: {
                let mut dd = BTreeMap::new();
                dd.insert(
                    "test-crate".to_string(),
                    DependencyValue::Detailed(DetailedDependency {
                        version: Some("0.5".to_string()),
                        source: Some(DepSource::CratesIo),
                        features: vec![],
                        optional: false,
                        path: None,
                        git: None,
                        branch: None,
                        tag: None,
                        rev: None,
                        apt: None,
                        cmake_package: None,
                        lang: None,
                        workspace: false,
                    }),
                );
                dd
            },
            sim_dependencies: BTreeMap::new(),
            hardware: BTreeMap::new(),
            drivers: {
                let mut d = BTreeMap::new();
                d.insert(
                    "camera".to_string(),
                    DriverValue::Backend("opencv".to_string()),
                );
                d.insert("gps".to_string(), DriverValue::Enabled(true));
                d
            },
            sim_drivers: BTreeMap::new(),
            scripts: {
                let mut s = BTreeMap::new();
                s.insert("build".to_string(), "cargo build --release".to_string());
                s.insert("test".to_string(), "cargo test".to_string());
                s
            },
            ignore: IgnoreConfig {
                files: vec!["*.bak".to_string(), "debug_*".to_string()],
                directories: vec!["tmp/".to_string()],
                packages: vec!["ipython".to_string()],
            },
            enable: vec!["cuda".to_string(), "profiling".to_string()],
            cpp: None,
            rust: None,
            hooks: Default::default(),
            network: None,
        };

        manifest.save_to(&path).unwrap();
        let loaded = HorusManifest::load_from(&path).unwrap();

        // Package fields
        assert_eq!(loaded.package.name, "roundtrip-full");
        assert_eq!(loaded.package.version, "3.2.1");
        assert_eq!(
            loaded.package.description.as_deref(),
            Some("Full roundtrip test")
        );
        assert_eq!(loaded.package.authors.len(), 2);
        assert_eq!(loaded.package.license.as_deref(), Some("Apache-2.0"));
        assert_eq!(
            loaded.package.repository.as_deref(),
            Some("https://github.com/softmata/roundtrip")
        );
        assert_eq!(loaded.package.package_type, Some(PackageType::Algorithm));
        assert_eq!(loaded.package.categories, vec!["planning", "ml"]);

        // Dependencies preserved
        assert_eq!(loaded.dependencies.len(), 4);
        assert!(loaded.dependencies["simple-reg"].is_registry());
        assert!(loaded.dependencies["crate-dep"].is_crates_io());
        match &loaded.dependencies["crate-dep"] {
            DependencyValue::Detailed(d) => {
                assert!(d.optional);
                assert_eq!(d.features, vec!["feat-a", "feat-b"]);
            }
            _ => panic!("expected Detailed"),
        }
        match &loaded.dependencies["git-dep"] {
            DependencyValue::Detailed(d) => {
                assert_eq!(d.tag.as_deref(), Some("v1.0.0"));
                assert_eq!(d.git.as_deref(), Some("https://github.com/org/repo"));
            }
            _ => panic!("expected Detailed"),
        }
        assert!(loaded.dependencies["path-dep"].is_path());

        // Dev deps
        assert_eq!(loaded.dev_dependencies.len(), 1);
        assert!(loaded.dev_dependencies["test-crate"].is_crates_io());

        // Drivers
        assert_eq!(loaded.drivers.len(), 2);

        // Scripts
        assert_eq!(loaded.scripts.len(), 2);
        assert_eq!(loaded.scripts["build"], "cargo build --release");

        // Ignore
        assert_eq!(loaded.ignore.files.len(), 2);
        assert_eq!(loaded.ignore.directories, vec!["tmp/"]);
        assert_eq!(loaded.ignore.packages, vec!["ipython"]);

        // Enable
        assert_eq!(loaded.enable, vec!["cuda", "profiling"]);
    }

    /// 11. Empty sections are omitted in serialized output (skip_serializing_if).
    #[test]
    fn battle_empty_sections_omitted_in_serialized() {
        let manifest = HorusManifest {
            package: PackageInfo {
                name: "minimal-out".to_string(),
                version: "0.1.0".to_string(),
                description: None,
                authors: vec![],
                license: None,
                edition: "1".to_string(),
                repository: None,
                package_type: None,
                categories: vec![],
                standard: None,
                rust_edition: None,
                target_type: TargetType::default(),
            },
            workspace: None,
            robot: None,
            dependencies: BTreeMap::new(),
            dev_dependencies: BTreeMap::new(),
            sim_dependencies: BTreeMap::new(),
            hardware: BTreeMap::new(),
            drivers: BTreeMap::new(),
            sim_drivers: BTreeMap::new(),
            scripts: BTreeMap::new(),
            ignore: IgnoreConfig::default(),
            enable: vec![],
            cpp: None,
            rust: None,
            hooks: Default::default(),
            network: None,
        };

        let serialized = toml::to_string_pretty(&manifest).unwrap();

        // Empty sections should NOT appear
        assert!(
            !serialized.contains("[dependencies]"),
            "Empty dependencies should be omitted: {}",
            serialized
        );
        assert!(
            !serialized.contains("[dev-dependencies]"),
            "Empty dev-dependencies should be omitted: {}",
            serialized
        );
        assert!(
            !serialized.contains("[drivers]"),
            "Empty drivers should be omitted: {}",
            serialized
        );
        assert!(
            !serialized.contains("[scripts]"),
            "Empty scripts should be omitted: {}",
            serialized
        );
        assert!(
            !serialized.contains("[ignore]"),
            "Empty ignore should be omitted: {}",
            serialized
        );
        assert!(
            !serialized.contains("enable"),
            "Empty enable should be omitted: {}",
            serialized
        );

        // Optional package fields should also be omitted
        assert!(
            !serialized.contains("description"),
            "None description should be omitted: {}",
            serialized
        );
        assert!(
            !serialized.contains("license"),
            "None license should be omitted: {}",
            serialized
        );
        assert!(
            !serialized.contains("repository"),
            "None repository should be omitted: {}",
            serialized
        );
        assert!(
            !serialized.contains("package-type"),
            "None package_type should be omitted: {}",
            serialized
        );
        assert!(
            !serialized.contains("edition"),
            "Default edition '1' should be omitted: {}",
            serialized
        );

        // But [package], name, version must exist
        assert!(serialized.contains("[package]"));
        assert!(serialized.contains("minimal-out"));
        assert!(serialized.contains("0.1.0"));
    }

    /// 12. Manifest with no dependencies at all is valid.
    #[test]
    fn battle_no_deps_is_valid() {
        let toml_str = r#"
[package]
name = "no-deps"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        let warnings = manifest.validate().unwrap();
        assert!(warnings.is_empty());
        assert!(manifest.dependencies.is_empty());
        assert!(manifest.dev_dependencies.is_empty());
        assert_eq!(manifest.crates_io_deps().len(), 0);
        assert_eq!(manifest.pypi_deps().len(), 0);
        assert_eq!(manifest.registry_deps().len(), 0);
        assert_eq!(manifest.path_deps().len(), 0);
        assert!(manifest.languages_from_deps().is_empty());
    }

    /// 13. Multiple drivers with both Backend and Enabled forms.
    #[test]
    fn battle_multiple_drivers_mixed_forms() {
        let toml_str = r#"
[package]
name = "multi-driver"
version = "0.1.0"

[drivers]
camera = "opencv"
lidar = "rplidar-a2"
gps = true
imu = false
depth-camera = "realsense"
motor-controller = true
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.drivers.len(), 6);

        // Backend forms
        match &manifest.drivers["camera"] {
            DriverValue::Backend(s) => assert_eq!(s, "opencv"),
            _ => panic!("expected Backend"),
        }
        match &manifest.drivers["lidar"] {
            DriverValue::Backend(s) => assert_eq!(s, "rplidar-a2"),
            _ => panic!("expected Backend"),
        }
        match &manifest.drivers["depth-camera"] {
            DriverValue::Backend(s) => assert_eq!(s, "realsense"),
            _ => panic!("expected Backend"),
        }

        // Enabled forms
        assert!(matches!(
            manifest.drivers["gps"],
            DriverValue::Enabled(true)
        ));
        assert!(matches!(
            manifest.drivers["imu"],
            DriverValue::Enabled(false)
        ));
        assert!(matches!(
            manifest.drivers["motor-controller"],
            DriverValue::Enabled(true)
        ));

        // Round-trip drivers
        let serialized = toml::to_string_pretty(&manifest).unwrap();
        let reloaded: HorusManifest = toml::from_str(&serialized).unwrap();
        assert_eq!(reloaded.drivers.len(), 6);
        assert!(matches!(
            reloaded.drivers["camera"],
            DriverValue::Backend(_)
        ));
        assert!(matches!(
            reloaded.drivers["gps"],
            DriverValue::Enabled(true)
        ));
    }

    // ── Driver table config (DriverTableConfig) ──────────────────────

    /// Parse [drivers.arm] table with terra key + params.
    #[test]
    fn parse_driver_table_config_terra() {
        let toml_str = r#"
[package]
name = "test"
version = "0.1.0"

[drivers.arm]
terra = "dynamixel"
port = "/dev/ttyUSB0"
baudrate = 1000000
servo_ids = [1, 2, 3, 4, 5, 6]
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.drivers.len(), 1);
        match &manifest.drivers["arm"] {
            DriverValue::Config(cfg) => {
                assert_eq!(cfg.terra.as_deref(), Some("dynamixel"));
                assert!(cfg.package.is_none());
                assert!(cfg.node.is_none());
                assert_eq!(
                    cfg.params.get("port").and_then(|v| v.as_str()),
                    Some("/dev/ttyUSB0")
                );
                assert_eq!(
                    cfg.params.get("baudrate").and_then(|v| v.as_integer()),
                    Some(1000000)
                );
                let ids = cfg.params.get("servo_ids").unwrap().as_array().unwrap();
                assert_eq!(ids.len(), 6);
            }
            other => panic!("expected Config, got {:?}", other),
        }
    }

    /// Parse [drivers.sensor] table with package key.
    #[test]
    fn parse_driver_table_config_package() {
        let toml_str = r#"
[package]
name = "test"
version = "0.1.0"

[drivers.force_sensor]
package = "horus-driver-ati-netft"
address = "192.168.1.100"
filter_hz = 500
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        match &manifest.drivers["force_sensor"] {
            DriverValue::Config(cfg) => {
                assert!(cfg.terra.is_none());
                assert_eq!(cfg.package.as_deref(), Some("horus-driver-ati-netft"));
                assert!(cfg.node.is_none());
                assert_eq!(
                    cfg.params.get("address").and_then(|v| v.as_str()),
                    Some("192.168.1.100")
                );
                assert_eq!(
                    cfg.params.get("filter_hz").and_then(|v| v.as_integer()),
                    Some(500)
                );
            }
            other => panic!("expected Config, got {:?}", other),
        }
    }

    /// Parse [drivers.conveyor] table with node key (local driver).
    #[test]
    fn parse_driver_table_config_node() {
        let toml_str = r#"
[package]
name = "test"
version = "0.1.0"

[drivers.conveyor]
node = "ConveyorDriver"
port = "/dev/ttyACM0"
baudrate = 57600
belt_length_mm = 2400
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        match &manifest.drivers["conveyor"] {
            DriverValue::Config(cfg) => {
                assert!(cfg.terra.is_none());
                assert!(cfg.package.is_none());
                assert_eq!(cfg.node.as_deref(), Some("ConveyorDriver"));
                assert_eq!(
                    cfg.params.get("baudrate").and_then(|v| v.as_integer()),
                    Some(57600)
                );
            }
            other => panic!("expected Config, got {:?}", other),
        }
    }

    /// Mix simple string/bool drivers with table config drivers.
    #[test]
    fn parse_driver_mixed_simple_and_table() {
        let toml_str = r#"
[package]
name = "test"
version = "0.1.0"

[drivers]
camera = "opencv"
gps = true

[drivers.arm]
terra = "dynamixel"
port = "/dev/ttyUSB0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.drivers.len(), 3);
        assert!(matches!(manifest.drivers["camera"], DriverValue::Backend(ref s) if s == "opencv"));
        assert!(matches!(
            manifest.drivers["gps"],
            DriverValue::Enabled(true)
        ));
        assert!(matches!(manifest.drivers["arm"], DriverValue::Config(_)));
    }

    /// Round-trip: DriverTableConfig survives serialize → deserialize.
    #[test]
    fn driver_table_config_round_trip() {
        let toml_str = r#"
[package]
name = "test"
version = "0.1.0"

[drivers.lidar]
terra = "rplidar"
port = "/dev/ttyUSB1"
scan_mode = "sensitivity"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        let serialized = toml::to_string_pretty(&manifest).unwrap();
        let reloaded: HorusManifest = toml::from_str(&serialized).unwrap();
        match &reloaded.drivers["lidar"] {
            DriverValue::Config(cfg) => {
                assert_eq!(cfg.terra.as_deref(), Some("rplidar"));
                assert_eq!(
                    cfg.params.get("port").and_then(|v| v.as_str()),
                    Some("/dev/ttyUSB1")
                );
                assert_eq!(
                    cfg.params.get("scan_mode").and_then(|v| v.as_str()),
                    Some("sensitivity")
                );
            }
            other => panic!("expected Config after round-trip, got {:?}", other),
        }
    }

    // ── Additional robustness edge cases ─────────────────────────────

    /// Name with allowed special chars: @ and / (scoped names).
    #[test]
    fn battle_validate_accepts_scoped_name() {
        let toml_str = r#"
[package]
name = "@softmata/my-robot"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        manifest.validate().unwrap();
    }

    /// Name at maximum length (64 chars).
    #[test]
    fn battle_validate_name_at_max_length() {
        // 64 chars of lowercase
        let name = "a".repeat(64);
        let toml_str = format!(
            r#"
[package]
name = "{}"
version = "0.1.0"
"#,
            name
        );
        let manifest: HorusManifest = toml::from_str(&toml_str).unwrap();
        manifest.validate().unwrap();
    }

    /// Name exceeding maximum length (65 chars).
    #[test]
    fn battle_validate_name_exceeds_max_length() {
        let name = "a".repeat(65);
        let toml_str = format!(
            r#"
[package]
name = "{}"
version = "0.1.0"
"#,
            name
        );
        let manifest: HorusManifest = toml::from_str(&toml_str).unwrap();
        manifest.validate().unwrap_err();
    }

    /// Git dep with version + features together.
    #[test]
    fn battle_git_dep_with_version_and_features() {
        let toml_str = r#"
[package]
name = "git-feat"
version = "0.1.0"

[dependencies]
complex-git = { git = "https://github.com/org/repo", tag = "v2.0", version = "2.0", features = ["async", "tls"] }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        match &manifest.dependencies["complex-git"] {
            DependencyValue::Detailed(d) => {
                assert_eq!(d.git.as_deref(), Some("https://github.com/org/repo"));
                assert_eq!(d.tag.as_deref(), Some("v2.0"));
                assert_eq!(d.version.as_deref(), Some("2.0"));
                assert_eq!(d.features, vec!["async", "tls"]);
                assert_eq!(d.effective_source(), DepSource::Git);
            }
            _ => panic!("expected Detailed"),
        }
    }

    /// Verify find_and_load_from finds horus.toml in current dir (not just parent).
    #[test]
    fn battle_find_and_load_from_current_directory() {
        let dir = tempfile::tempdir().unwrap();
        let toml_content = r#"
[package]
name = "found-here"
version = "0.1.0"
"#;
        fs::write(dir.path().join(HORUS_TOML), toml_content).unwrap();

        let (manifest, found_dir) =
            HorusManifest::find_and_load_from(dir.path().to_path_buf()).unwrap();
        assert_eq!(manifest.package.name, "found-here");
        assert_eq!(found_dir, dir.path());
    }

    /// All reserved names are rejected.
    #[test]
    fn battle_validate_all_reserved_names() {
        let reserved = [
            "horus", "core", "std", "lib", "test", "main", "admin", "api", "root", "system",
            "internal", "config", "setup", "install",
        ];
        for name in &reserved {
            let toml_str = format!(
                r#"
[package]
name = "{}"
version = "0.1.0"
"#,
                name
            );
            let manifest: HorusManifest = toml::from_str(&toml_str).unwrap();
            assert!(
                manifest.validate().is_err(),
                "Reserved name '{}' should be rejected",
                name
            );
        }
    }

    /// Verify that multiple validation errors are aggregated.
    #[test]
    fn battle_validate_multiple_errors_aggregated() {
        // Name too short AND has uppercase → both errors should be reported
        let toml_str = r#"
[package]
name = "X"
version = "not-semver"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        let err = manifest.validate().unwrap_err();
        let msg = format!("{}", err);
        // Should contain at least 2 error items (name length, name chars, bad version)
        assert!(
            msg.contains("2.") || msg.contains("3."),
            "Should have multiple numbered errors: {}",
            msg
        );
    }

    // ── Workspace TOML parsing ───────────────────────────────────────

    /// 1. Parse a virtual workspace (only [workspace], no [package]).
    #[test]
    fn workspace_parse_virtual_workspace() {
        let toml_str = r#"
[workspace]
members = ["crates/*"]
exclude = ["crates/experimental"]
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert!(manifest.is_workspace());
        assert!(manifest.is_virtual_workspace());
        let ws = manifest.workspace.as_ref().unwrap();
        assert_eq!(ws.members, vec!["crates/*"]);
        assert_eq!(ws.exclude, vec!["crates/experimental"]);
        // Virtual workspace has no package name (defaults to empty)
        assert!(manifest.package.name.is_empty());
    }

    /// 2. Parse a root package with workspace (both [package] and [workspace]).
    #[test]
    fn workspace_parse_root_package_with_workspace() {
        let toml_str = r#"
[package]
name = "my-robot"
version = "0.1.0"

[workspace]
members = ["crates/*"]
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert!(manifest.is_workspace());
        assert!(!manifest.is_virtual_workspace());
        assert_eq!(manifest.package.name, "my-robot");
        assert_eq!(manifest.package.version, "0.1.0");
        let ws = manifest.workspace.as_ref().unwrap();
        assert_eq!(ws.members, vec!["crates/*"]);
    }

    /// 3. Parse [workspace.dependencies] section with Simple and Detailed deps.
    #[test]
    fn workspace_parse_workspace_dependencies() {
        let toml_str = r#"
[workspace]
members = ["crates/*"]

[workspace.dependencies]
serde = { version = "1.0", source = "crates.io", features = ["derive"] }
tokio = "1.35"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert!(manifest.is_workspace());
        let ws = manifest.workspace.as_ref().unwrap();
        assert_eq!(ws.dependencies.len(), 2);

        // serde is Detailed with features
        match &ws.dependencies["serde"] {
            DependencyValue::Detailed(d) => {
                assert_eq!(d.version.as_deref(), Some("1.0"));
                assert_eq!(d.source, Some(DepSource::CratesIo));
                assert_eq!(d.features, vec!["derive"]);
            }
            _ => panic!("expected Detailed for serde"),
        }

        // tokio is Simple
        match &ws.dependencies["tokio"] {
            DependencyValue::Simple(v) => assert_eq!(v, "1.35"),
            _ => panic!("expected Simple for tokio"),
        }
    }

    /// 4. Parse a member manifest with workspace = true dep.
    #[test]
    fn workspace_parse_member_with_workspace_dep() {
        let toml_str = r#"
[package]
name = "my-messages"
version = "0.1.0"
type = "lib"

[dependencies]
serde = { workspace = true }
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.package.name, "my-messages");
        assert_eq!(manifest.package.target_type, TargetType::Lib);

        match &manifest.dependencies["serde"] {
            DependencyValue::Detailed(d) => {
                assert!(d.workspace, "serde should have workspace = true");
                assert!(
                    d.version.is_none(),
                    "workspace dep should have no local version"
                );
            }
            _ => panic!("expected Detailed for serde"),
        }
    }

    /// 5. All TargetType values parse correctly; default is Bin.
    #[test]
    fn workspace_parse_target_type_variants() {
        // type = "lib"
        let toml_str = r#"
[package]
name = "my-lib"
version = "0.1.0"
type = "lib"
"#;
        let m: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(m.package.target_type, TargetType::Lib);

        // type = "bin"
        let toml_str = r#"
[package]
name = "my-bin"
version = "0.1.0"
type = "bin"
"#;
        let m: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(m.package.target_type, TargetType::Bin);

        // type = "both"
        let toml_str = r#"
[package]
name = "my-both"
version = "0.1.0"
type = "both"
"#;
        let m: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(m.package.target_type, TargetType::Both);

        // No type → Bin (default)
        let toml_str = r#"
[package]
name = "my-default"
version = "0.1.0"
"#;
        let m: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(m.package.target_type, TargetType::Bin);
    }

    /// 6. No [workspace] section means single-package project.
    #[test]
    fn workspace_absent_means_single_package() {
        let toml_str = r#"
[package]
name = "solo-bot"
version = "0.1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert!(!manifest.is_workspace());
        assert!(!manifest.is_virtual_workspace());
        assert!(manifest.workspace.is_none());
    }

    // ── Backward compatibility ───────────────────────────────────────

    /// 7. A full existing-style manifest with all sections parses; workspace is None.
    #[test]
    fn workspace_backward_compat_existing_manifest() {
        let toml_str = r#"
enable = ["cuda"]

[package]
name = "compat-bot"
version = "1.0.0"
description = "Full backward compat test"
authors = ["Alice <alice@example.com>"]
license = "MIT"
edition = "1"
package-type = "node"
categories = ["robotics"]

[dependencies]
serde = { version = "1.0", source = "crates.io", features = ["derive"] }
horus_library = "0.2.0"

[dev-dependencies]
criterion = { version = "0.5", source = "crates.io" }

[drivers]
camera = "opencv"
lidar = true

[scripts]
release = "horus run --release"
deploy = "horus deploy"

[ignore]
files = ["*.bak"]
directories = ["tmp/"]
packages = ["debugpy"]

[hooks]
pre_run = ["fmt"]
pre_build = ["lint"]
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert!(
            manifest.workspace.is_none(),
            "workspace should be None for existing-style manifest"
        );
        assert_eq!(manifest.package.name, "compat-bot");
        assert_eq!(manifest.dependencies.len(), 2);
        assert_eq!(manifest.dev_dependencies.len(), 1);
        assert_eq!(manifest.drivers.len(), 2);
        assert_eq!(manifest.scripts.len(), 2);
        assert_eq!(manifest.ignore.files, vec!["*.bak"]);
        assert_eq!(manifest.ignore.directories, vec!["tmp/"]);
        assert_eq!(manifest.ignore.packages, vec!["debugpy"]);
        assert_eq!(manifest.hooks.pre_run, vec!["fmt"]);
        assert_eq!(manifest.hooks.pre_build, vec!["lint"]);
        assert_eq!(manifest.enable, vec!["cuda"]);
    }

    /// 8. Parse → serialize → re-parse roundtrip: all fields match, no [workspace] appears.
    #[test]
    fn workspace_backward_compat_roundtrip() {
        let toml_str = r#"
[package]
name = "roundtrip-compat"
version = "2.0.0"
description = "Roundtrip test"

[dependencies]
serde = { version = "1.0", source = "crates.io" }

[dev-dependencies]
criterion = { version = "0.5", source = "crates.io" }

[drivers]
camera = "opencv"

[scripts]
build = "cargo build"

[ignore]
files = ["*.tmp"]
"#;
        let original: HorusManifest = toml::from_str(toml_str).unwrap();
        let serialized = toml::to_string_pretty(&original).unwrap();

        // [workspace] must NOT appear in serialized output
        assert!(
            !serialized.contains("[workspace]"),
            "Serialized output should not contain [workspace]: {}",
            serialized
        );

        let reparsed: HorusManifest = toml::from_str(&serialized).unwrap();
        assert_eq!(reparsed.package.name, original.package.name);
        assert_eq!(reparsed.package.version, original.package.version);
        assert_eq!(reparsed.package.description, original.package.description);
        assert_eq!(reparsed.dependencies.len(), original.dependencies.len());
        assert_eq!(
            reparsed.dev_dependencies.len(),
            original.dev_dependencies.len()
        );
        assert_eq!(reparsed.drivers.len(), original.drivers.len());
        assert_eq!(reparsed.scripts.len(), original.scripts.len());
        assert_eq!(reparsed.ignore.files, original.ignore.files);
        assert!(reparsed.workspace.is_none());
    }

    // ── Workspace validation ─────────────────────────────────────────

    /// 9. Virtual workspace with members validates OK.
    #[test]
    fn workspace_validate_virtual_ok() {
        let toml_str = r#"
[workspace]
members = ["crates/*"]
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        let warnings = manifest.validate().unwrap();
        assert!(warnings.is_empty());
    }

    /// 10. Virtual workspace with empty members fails validation.
    #[test]
    fn workspace_validate_virtual_no_members_fails() {
        let toml_str = r#"
[workspace]
members = []
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        let err = manifest.validate().unwrap_err();
        let msg = format!("{}", err);
        assert!(
            msg.contains("no members"),
            "Error should mention no members: {}",
            msg
        );
    }

    /// 11. Empty manifest (no [package], no [workspace]) fails validation.
    #[test]
    fn workspace_validate_no_package_no_workspace_fails() {
        // A completely empty TOML still creates a default HorusManifest
        // with empty package name and no workspace.
        let toml_str = "";
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert!(!manifest.is_workspace());
        assert!(manifest.package.name.is_empty());
        let err = manifest.validate().unwrap_err();
        let msg = format!("{}", err);
        assert!(
            msg.contains("Missing") || msg.contains("package"),
            "Error should mention missing package: {}",
            msg
        );
    }

    // ── resolve_workspace_members ────────────────────────────────────

    /// 12. Resolve members from glob pattern, skipping dirs without horus.toml.
    #[test]
    fn workspace_resolve_members_glob() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();

        // Root workspace manifest
        let ws_toml = r#"
[workspace]
members = ["crates/*"]
"#;
        fs::write(root.join(HORUS_TOML), ws_toml).unwrap();

        // Member: messages
        let messages_dir = root.join("crates").join("messages");
        fs::create_dir_all(&messages_dir).unwrap();
        fs::write(
            messages_dir.join(HORUS_TOML),
            r#"
[package]
name = "messages"
version = "0.1.0"
"#,
        )
        .unwrap();

        // Member: driver
        let driver_dir = root.join("crates").join("driver");
        fs::create_dir_all(&driver_dir).unwrap();
        fs::write(
            driver_dir.join(HORUS_TOML),
            r#"
[package]
name = "driver"
version = "0.1.0"
"#,
        )
        .unwrap();

        // Dir with no horus.toml — should be skipped
        let notoml_dir = root.join("crates").join("notoml");
        fs::create_dir_all(&notoml_dir).unwrap();

        let ws_manifest: HorusManifest = toml::from_str(ws_toml).unwrap();
        let ws = ws_manifest.workspace.as_ref().unwrap();
        let members = resolve_workspace_members(ws, root).unwrap();

        assert_eq!(members.len(), 2, "Should find 2 members, got {:?}", members);
        let names: Vec<&str> = members
            .iter()
            .map(|(_, m)| m.package.name.as_str())
            .collect();
        assert!(
            names.contains(&"messages"),
            "Missing 'messages' in {:?}",
            names
        );
        assert!(names.contains(&"driver"), "Missing 'driver' in {:?}", names);
    }

    /// 13. Exclude pattern filters out matching members.
    #[test]
    fn workspace_resolve_members_exclude() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();

        // Member: messages
        let messages_dir = root.join("crates").join("messages");
        fs::create_dir_all(&messages_dir).unwrap();
        fs::write(
            messages_dir.join(HORUS_TOML),
            r#"
[package]
name = "messages"
version = "0.1.0"
"#,
        )
        .unwrap();

        // Member: driver (will be excluded)
        let driver_dir = root.join("crates").join("driver");
        fs::create_dir_all(&driver_dir).unwrap();
        fs::write(
            driver_dir.join(HORUS_TOML),
            r#"
[package]
name = "driver"
version = "0.1.0"
"#,
        )
        .unwrap();

        let ws = WorkspaceConfig {
            members: vec!["crates/*".to_string()],
            exclude: vec!["crates/driver".to_string()],
            dependencies: BTreeMap::new(),
        };

        let members = resolve_workspace_members(&ws, root).unwrap();
        assert_eq!(members.len(), 1);
        assert_eq!(members[0].1.package.name, "messages");
    }

    /// 14. No matching directories returns empty vec.
    #[test]
    fn workspace_resolve_members_empty_dir() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();

        let ws = WorkspaceConfig {
            members: vec!["crates/*".to_string()],
            exclude: vec![],
            dependencies: BTreeMap::new(),
        };

        let members = resolve_workspace_members(&ws, root).unwrap();
        assert!(members.is_empty());
    }

    // ── resolve_workspace_dep ────────────────────────────────────────

    /// 15. Simple workspace dep resolves to version string.
    #[test]
    fn workspace_resolve_dep_simple() {
        let mut ws_deps = BTreeMap::new();
        ws_deps.insert(
            "tokio".to_string(),
            DependencyValue::Simple("1.35".to_string()),
        );

        let member_dep = DetailedDependency {
            workspace: true,
            ..DetailedDependency::default()
        };

        let resolved = resolve_workspace_dep("tokio", &member_dep, &ws_deps).unwrap();
        assert_eq!(resolved.version(), Some("1.35"));
    }

    /// 16. Workspace dep with features merges member-specific features on top.
    #[test]
    fn workspace_resolve_dep_with_features() {
        let mut ws_deps = BTreeMap::new();
        ws_deps.insert(
            "serde".to_string(),
            DependencyValue::Detailed(DetailedDependency {
                version: Some("1.0".to_string()),
                source: Some(DepSource::CratesIo),
                features: vec!["derive".to_string()],
                ..DetailedDependency::default()
            }),
        );

        let member_dep = DetailedDependency {
            workspace: true,
            features: vec!["alloc".to_string()],
            ..DetailedDependency::default()
        };

        let resolved = resolve_workspace_dep("serde", &member_dep, &ws_deps).unwrap();
        match resolved {
            DependencyValue::Detailed(d) => {
                assert_eq!(d.version.as_deref(), Some("1.0"));
                assert_eq!(d.source, Some(DepSource::CratesIo));
                assert!(
                    d.features.contains(&"derive".to_string()),
                    "Should contain workspace feature 'derive': {:?}",
                    d.features
                );
                assert!(
                    d.features.contains(&"alloc".to_string()),
                    "Should contain member feature 'alloc': {:?}",
                    d.features
                );
            }
            _ => panic!("expected Detailed resolved dep"),
        }
    }

    /// 17. Requesting a nonexistent workspace dep returns Err.
    #[test]
    fn workspace_resolve_dep_missing_fails() {
        let ws_deps = BTreeMap::new();
        let member_dep = DetailedDependency {
            workspace: true,
            ..DetailedDependency::default()
        };

        let result = resolve_workspace_dep("nonexistent", &member_dep, &ws_deps);
        assert!(result.is_err());
        let msg = format!("{}", result.unwrap_err());
        assert!(
            msg.contains("nonexistent") && msg.contains("workspace"),
            "Error should mention dep name and workspace: {}",
            msg
        );
    }

    // ── Workspace battle tests ───────────────────────────────────────

    /// 18. Full workspace manifest roundtrip: create, serialize, re-parse, verify.
    #[test]
    fn battle_workspace_toml_full_roundtrip() {
        let manifest = HorusManifest {
            package: PackageInfo {
                name: "ws-root".to_string(),
                version: "1.0.0".to_string(),
                description: Some("Workspace root".to_string()),
                authors: vec!["Dev <dev@example.com>".to_string()],
                license: Some("MIT".to_string()),
                edition: "1".to_string(),
                repository: Some("https://github.com/org/ws".to_string()),
                package_type: Some(PackageType::App),
                categories: vec!["robotics".to_string()],
                standard: None,
                rust_edition: None,
                target_type: TargetType::Lib,
            },
            workspace: Some(WorkspaceConfig {
                members: vec!["crates/*".to_string(), "tools/*".to_string()],
                exclude: vec!["crates/experimental".to_string()],
                dependencies: {
                    let mut deps = BTreeMap::new();
                    deps.insert(
                        "serde".to_string(),
                        DependencyValue::Detailed(DetailedDependency {
                            version: Some("1.0".to_string()),
                            source: Some(DepSource::CratesIo),
                            features: vec!["derive".to_string()],
                            ..DetailedDependency::default()
                        }),
                    );
                    deps.insert(
                        "tokio".to_string(),
                        DependencyValue::Simple("1.35".to_string()),
                    );
                    deps
                },
            }),
            robot: None,
            dependencies: {
                let mut deps = BTreeMap::new();
                deps.insert(
                    "horus_library".to_string(),
                    DependencyValue::Simple("0.2.0".to_string()),
                );
                deps
            },
            dev_dependencies: BTreeMap::new(),
            sim_dependencies: BTreeMap::new(),
            hardware: BTreeMap::new(),
            drivers: BTreeMap::new(),
            sim_drivers: BTreeMap::new(),
            scripts: {
                let mut s = BTreeMap::new();
                s.insert(
                    "build-all".to_string(),
                    "cargo build --workspace".to_string(),
                );
                s
            },
            ignore: IgnoreConfig::default(),
            enable: vec!["cuda".to_string()],
            cpp: None,
            rust: None,
            hooks: Default::default(),
            network: None,
        };

        let serialized = toml::to_string_pretty(&manifest).unwrap();
        let reparsed: HorusManifest = toml::from_str(&serialized).unwrap();

        // Package fields
        assert_eq!(reparsed.package.name, "ws-root");
        assert_eq!(reparsed.package.version, "1.0.0");
        assert_eq!(
            reparsed.package.description.as_deref(),
            Some("Workspace root")
        );
        assert_eq!(reparsed.package.target_type, TargetType::Lib);

        // Workspace config
        assert!(reparsed.is_workspace());
        assert!(!reparsed.is_virtual_workspace());
        let ws = reparsed.workspace.as_ref().unwrap();
        assert_eq!(ws.members, vec!["crates/*", "tools/*"]);
        assert_eq!(ws.exclude, vec!["crates/experimental"]);
        assert_eq!(ws.dependencies.len(), 2);

        // Workspace deps
        match &ws.dependencies["serde"] {
            DependencyValue::Detailed(d) => {
                assert_eq!(d.version.as_deref(), Some("1.0"));
                assert_eq!(d.features, vec!["derive"]);
            }
            _ => panic!("expected Detailed serde"),
        }
        match &ws.dependencies["tokio"] {
            DependencyValue::Simple(v) => assert_eq!(v, "1.35"),
            _ => panic!("expected Simple tokio"),
        }

        // Root deps
        assert_eq!(reparsed.dependencies.len(), 1);
        assert!(reparsed.dependencies["horus_library"].is_registry());

        // Scripts
        assert_eq!(reparsed.scripts.len(), 1);
        assert_eq!(reparsed.scripts["build-all"], "cargo build --workspace");

        // Enable
        assert_eq!(reparsed.enable, vec!["cuda"]);
    }

    /// 19. TargetType::Bin (default) is omitted in serialization; Lib and Both appear.
    #[test]
    fn battle_target_type_default_omitted_in_serialization() {
        // Bin (default) should be omitted
        let manifest_bin = HorusManifest {
            package: PackageInfo {
                name: "tt-bin".to_string(),
                version: "0.1.0".to_string(),
                target_type: TargetType::Bin,
                ..PackageInfo::default()
            },
            workspace: None,
            robot: None,
            dependencies: BTreeMap::new(),
            dev_dependencies: BTreeMap::new(),
            sim_dependencies: BTreeMap::new(),
            hardware: BTreeMap::new(),
            drivers: BTreeMap::new(),
            sim_drivers: BTreeMap::new(),
            scripts: BTreeMap::new(),
            ignore: IgnoreConfig::default(),
            enable: vec![],
            cpp: None,
            rust: None,
            hooks: Default::default(),
            network: None,
        };
        let ser_bin = toml::to_string_pretty(&manifest_bin).unwrap();
        assert!(
            !ser_bin.contains("type"),
            "Default Bin target_type should be omitted: {}",
            ser_bin
        );

        // Lib should appear
        let manifest_lib = HorusManifest {
            package: PackageInfo {
                name: "tt-lib".to_string(),
                version: "0.1.0".to_string(),
                target_type: TargetType::Lib,
                ..PackageInfo::default()
            },
            workspace: None,
            robot: None,
            dependencies: BTreeMap::new(),
            dev_dependencies: BTreeMap::new(),
            sim_dependencies: BTreeMap::new(),
            hardware: BTreeMap::new(),
            drivers: BTreeMap::new(),
            sim_drivers: BTreeMap::new(),
            scripts: BTreeMap::new(),
            ignore: IgnoreConfig::default(),
            enable: vec![],
            cpp: None,
            rust: None,
            hooks: Default::default(),
            network: None,
        };
        let ser_lib = toml::to_string_pretty(&manifest_lib).unwrap();
        assert!(
            ser_lib.contains("type = \"lib\""),
            "Lib target_type should appear in serialized output: {}",
            ser_lib
        );

        // Both should appear
        let manifest_both = HorusManifest {
            package: PackageInfo {
                name: "tt-both".to_string(),
                version: "0.1.0".to_string(),
                target_type: TargetType::Both,
                ..PackageInfo::default()
            },
            workspace: None,
            robot: None,
            dependencies: BTreeMap::new(),
            dev_dependencies: BTreeMap::new(),
            sim_dependencies: BTreeMap::new(),
            hardware: BTreeMap::new(),
            drivers: BTreeMap::new(),
            sim_drivers: BTreeMap::new(),
            scripts: BTreeMap::new(),
            ignore: IgnoreConfig::default(),
            enable: vec![],
            cpp: None,
            rust: None,
            hooks: Default::default(),
            network: None,
        };
        let ser_both = toml::to_string_pretty(&manifest_both).unwrap();
        assert!(
            ser_both.contains("type = \"both\""),
            "Both target_type should appear in serialized output: {}",
            ser_both
        );
    }

    /// 20. DetailedDependency with workspace: false should omit "workspace" in serialized output.
    #[test]
    fn battle_workspace_dep_bool_false_omitted() {
        let dep = DetailedDependency {
            version: Some("1.0".to_string()),
            source: Some(DepSource::CratesIo),
            workspace: false,
            ..DetailedDependency::default()
        };
        let serialized = toml::to_string_pretty(&dep).unwrap();
        assert!(
            !serialized.contains("workspace"),
            "workspace = false should be omitted (skip_serializing_if = is_false): {}",
            serialized
        );

        // workspace = true should appear
        let dep_ws = DetailedDependency {
            workspace: true,
            ..DetailedDependency::default()
        };
        let serialized_ws = toml::to_string_pretty(&dep_ws).unwrap();
        assert!(
            serialized_ws.contains("workspace = true"),
            "workspace = true should appear in serialized output: {}",
            serialized_ws
        );
    }

    // ── Additional manifest parsing tests ────────────────────────────

    #[test]
    fn test_manifest_parse_minimal_toml() {
        let toml_str = "[package]\nname = \"test\"\nversion = \"0.1.0\"";
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.package.name, "test");
        assert_eq!(manifest.package.version, "0.1.0");
        // Defaults are applied for optional fields
        assert!(manifest.package.description.is_none());
        assert!(manifest.package.authors.is_empty());
        assert!(manifest.dependencies.is_empty());
        assert!(manifest.scripts.is_empty());
    }

    #[test]
    fn test_manifest_parse_with_dependencies() {
        let toml_str = r#"
[package]
name = "test-deps"
version = "0.1.0"

[dependencies]
serde = "1.0"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.dependencies.len(), 1);
        match &manifest.dependencies["serde"] {
            DependencyValue::Simple(v) => assert_eq!(v, "1.0"),
            other => panic!("expected Simple(\"1.0\"), got {:?}", other),
        }
        // Simple deps default to Registry source
        assert_eq!(
            manifest.dependencies["serde"].effective_source(),
            DepSource::Registry
        );
    }

    #[test]
    fn test_manifest_parse_with_detailed_dep() {
        let toml_str = r#"
[package]
name = "test-detailed"
version = "0.1.0"

[dependencies.tokio]
version = "1.0"
features = ["full"]
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.dependencies.len(), 1);
        match &manifest.dependencies["tokio"] {
            DependencyValue::Detailed(d) => {
                assert_eq!(d.version.as_deref(), Some("1.0"));
                assert_eq!(d.features, vec!["full"]);
            }
            other => panic!(
                "expected Detailed with version and features, got {:?}",
                other
            ),
        }
    }

    #[test]
    fn test_manifest_parse_with_scripts() {
        let toml_str = r#"
[package]
name = "test-scripts"
version = "0.1.0"

[scripts]
test = "cargo test"
"#;
        let manifest: HorusManifest = toml::from_str(toml_str).unwrap();
        assert_eq!(manifest.scripts.len(), 1);
        assert_eq!(manifest.scripts["test"], "cargo test");
    }

    /// `[rust].rustflags` is the one key in the section that Cargo.toml cannot
    /// hold, so it takes a different route out of the manifest — but it has to
    /// come *in* through the same one.
    #[test]
    fn rustflags_parse_out_of_the_rust_section() {
        let m = HorusManifest::parse_str(
            "[package]\nname = \"x\"\nversion = \"0.1.0\"\n\n\
             [rust]\nrustflags = [\"-C\", \"target-cpu=native\"]\n",
            std::path::Path::new("horus.toml"),
        )
        .expect("[rust].rustflags must parse");

        let rust = m.rust.expect("[rust] must be captured");
        assert_eq!(rust.rustflags, vec!["-C", "target-cpu=native"]);
        assert!(!rust.is_empty(), "a section with rustflags is not empty");
    }

    /// An empty `rustflags` must leave `[rust]` looking untouched, or every
    /// caller that skips an empty section starts doing work for nothing — and
    /// `warn_if_rust_section_is_ignored` starts warning about a section the
    /// user never wrote.
    #[test]
    fn an_absent_rustflags_leaves_the_rust_section_empty() {
        assert!(RustConfig::default().is_empty());
        assert!(RustConfig {
            rustflags: Vec::new(),
            ..Default::default()
        }
        .is_empty());
    }

    /// A scaffolded project must be detected as Python.
    ///
    /// `horus new --python` writes `.horus/pyproject.toml`, not a root one.
    /// `dispatch` carried its own copy of this detector that checked only the
    /// root path, so a generated project was Python here and language-less
    /// there. The copy is gone; this pins the clause that distinguished them.
    #[test]
    fn the_generated_python_layout_is_detected() {
        let tmp = tempfile::TempDir::new().unwrap();
        std::fs::create_dir_all(tmp.path().join(".horus")).unwrap();
        std::fs::write(tmp.path().join(".horus/pyproject.toml"), "[project]\n").unwrap();

        let langs = detect_languages(tmp.path());
        assert!(
            langs.contains(&Language::Python),
            "`.horus/pyproject.toml` is what `horus new` generates; a project \
             built by our own scaffolder must not be invisible to language \
             detection. Got {langs:?}"
        );
    }
}
