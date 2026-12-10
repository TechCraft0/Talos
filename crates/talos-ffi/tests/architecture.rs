//! 架构红线：talos-ffi 只允许依赖 talos-abi / talos-core / libc / thiserror。
//!
//! FFI 边界只暴露 C99 ABI，不允许把 tokio、serde、标准消息或 CLI 配置层拖进来。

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
    let forbidden = [
        "talos-msgs",
        "talos-cli",
        "talos-bridge",
        "talos-bench",
        "tokio",
        "tokio-tungstenite",
        "serde",
        "toml",
        "clap",
        "mcap",
        "anyhow",
    ];
    for dependency in forbidden {
        assert!(
            !declares(manifest, dependency),
            "talos-ffi 禁止依赖 `{dependency}`：FFI 边界只允许 abi/core/libc/thiserror"
        );
    }
}
