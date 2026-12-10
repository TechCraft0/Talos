//! 架构红线：talos-msgs 只允许依赖 talos-abi。
//!
//! 标准消息不得绑定任何传输、网络、配置或业务运行时；分辨率与字段由使用方决定。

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
        "talos-core",
        "talos-cli",
        "talos-ffi",
        "talos-bridge",
        "talos-bench",
        "iceoryx2",
        "thiserror",
        "libc",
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
            "talos-msgs 禁止依赖 `{dependency}`：消息契约层只能依赖 talos-abi"
        );
    }
}
