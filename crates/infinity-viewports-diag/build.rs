// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

use std::process::Command;

/// Stamps the build with the git revision it came from, so a log or a crash
/// report names the exact DLL. Best effort: outside a checkout the revision
/// is `unknown`, and `-dirty` reflects the tree when this script last ran
/// (cargo reruns it when HEAD or the index moves, not on every edit).
fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    let git = |args: &[&str]| {
        Command::new("git")
            .args(args)
            .output()
            .ok()
            .filter(|out| out.status.success())
            .map(|out| String::from_utf8_lossy(&out.stdout).trim().to_string())
    };
    let rev = git(&["rev-parse", "--short=10", "HEAD"]).filter(|rev| !rev.is_empty());
    let dirty = git(&["status", "--porcelain"]).is_some_and(|changes| !changes.is_empty());
    if let Some(dir) = git(&["rev-parse", "--absolute-git-dir"]) {
        println!("cargo:rerun-if-changed={dir}/HEAD");
        println!("cargo:rerun-if-changed={dir}/index");
    }
    let rev = match rev {
        Some(rev) if dirty => format!("{rev}-dirty"),
        Some(rev) => rev,
        None => "unknown".into(),
    };
    println!("cargo:rustc-env=INFINITY_VIEWPORTS_REV={rev}");
}
