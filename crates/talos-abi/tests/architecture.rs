//! 架构红线：talos-abi 是 L0 契约层，必须保持零运行时依赖（no_std 兼容）。
//!
//! `cbindgen` 只允许出现在 `[build-dependencies]`，不得进入运行时依赖。

/// 收集 `[dependencies]` 段声明的依赖名。
fn runtime_dependencies(manifest: &str) -> Vec<String> {
    let mut in_dependencies = false;
    let mut dependencies = Vec::new();
    for line in manifest.lines().map(str::trim) {
        if line.starts_with('[') {
            in_dependencies = line == "[dependencies]";
            continue;
        }
        if !in_dependencies || line.is_empty() || line.starts_with('#') {
            continue;
        }
        if let Some(name) = line.split(['.', ' ', '=']).next() {
            dependencies.push(name.to_owned());
        }
    }
    dependencies
}

#[test]
fn has_no_runtime_dependencies() {
    let dependencies = runtime_dependencies(include_str!("../Cargo.toml"));
    assert!(
        dependencies.is_empty(),
        "talos-abi 必须保持零运行时依赖（no_std 契约），实际发现: {dependencies:?}"
    );
}
