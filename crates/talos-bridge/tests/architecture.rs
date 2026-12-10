//! 架构红线：talos-bridge 是旁路进程，不得反向依赖 CLI、FFI 或压测二进制。
//!
//! tokio / 网络 / 编解码只允许出现在这里，但不允许它把上层应用拖进依赖图。

/// 判断 Cargo.toml 是否声明了某个依赖。
fn declares(manifest: &str, dependency: &str) -> bool {
    manifest
        .lines()
        .map(str::trim)
        .any(|line| line.split(['.', ' ', '=']).next() == Some(dependency))
}

#[test]
fn dependency_boundary() {
    let manifest = include_str!("../Cargo.toml");
    let forbidden = ["talos-cli", "talos-ffi", "talos-bench"];
    for dependency in forbidden {
        assert!(
            !declares(manifest, dependency),
            "talos-bridge 禁止依赖 `{dependency}`：旁路进程不得反向依赖上层应用"
        );
    }
}
