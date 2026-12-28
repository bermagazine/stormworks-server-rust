//! Builds the vendored Bullet 2.87 (`vendor/bullet-2.87`, unmodified) and
//! the shim over it (`src/shim.cpp`) as one static library.
//!
//! As the original has it: `BT_USE_DOUBLE_PRECISION`. Bullet's own SIMD
//! paths are for single precision only, so nothing beyond what the
//! compiler does with SSE2 for doubles is assumed. Only the parts a rigid
//! world needs are built: LinearMath, the collision library without
//! GImpact, and the dynamics library without Featherstone, MLCP and the
//! character controller.

use std::path::{Path, PathBuf};

fn sources(dir: &Path, out: &mut Vec<PathBuf>) {
    let mut entries: Vec<PathBuf> = std::fs::read_dir(dir).unwrap_or_else(|e| panic!("{}: {e}", dir.display())).flatten().map(|e| e.path()).collect();
    entries.sort();
    for path in entries {
        if path.extension().is_some_and(|e| e == "cpp") {
            out.push(path);
        }
    }
}

fn main() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let src = root.join("vendor/bullet-2.87/src");
    let mut files = Vec::new();
    for dir in [
        "LinearMath",
        "BulletCollision/BroadphaseCollision",
        "BulletCollision/CollisionDispatch",
        "BulletCollision/CollisionShapes",
        "BulletCollision/NarrowPhaseCollision",
        "BulletDynamics/ConstraintSolver",
        "BulletDynamics/Dynamics",
        "BulletDynamics/Vehicle",
    ] {
        sources(&src.join(dir), &mut files);
    }
    files.push(root.join("src/shim.cpp"));
    files.push(root.join("src/prof.cpp"));
    files.push(root.join("src/compound.cpp"));
    files.push(root.join("src/mesh.cpp"));
    files.push(root.join("src/parallel.cpp"));
    files.push(root.join("src/islands.cpp"));
    files.push(root.join("src/trees.cpp"));
    let mut build = cc::Build::new();
    build
        .cpp(true)
        .include(&src)
        .define("BT_USE_DOUBLE_PRECISION", None)
        // The most the compilers optimise without touching floating point:
        // GCC's -O3 (MSVC's /O2, which cc gives for 3 as well), with the
        // floating-point rules left strict and said so: no fast-math, no
        // -march (no FMA to fuse into), contraction off (-ffp-contract;
        // MSVC's /fp:precise does not contract either). The same doubles
        // come out, step for step, as with -O2.
        .opt_level(3)
        .debug(false)
        .flag_if_supported("-std=c++11")
        .flag_if_supported("-ffp-contract=off")
        .flag_if_supported("-fno-strict-aliasing")
        // The vendored sources are left as they are, warnings and all.
        .warnings(false)
        .flag_if_supported("-w");
    for file in &files {
        build.file(file);
    }
    build.compile("swbullet");
    println!("cargo:rerun-if-changed=src/shim.cpp");
    println!("cargo:rerun-if-changed=src/prof.cpp");
    println!("cargo:rerun-if-changed=src/compound.cpp");
    println!("cargo:rerun-if-changed=src/mesh.cpp");
    println!("cargo:rerun-if-changed=src/compound.h");
    println!("cargo:rerun-if-changed=src/parallel.cpp");
    println!("cargo:rerun-if-changed=src/islands.cpp");
    println!("cargo:rerun-if-changed=src/trees.cpp");
    println!("cargo:rerun-if-changed=src/trees.h");
    println!("cargo:rerun-if-changed=vendor");
}
