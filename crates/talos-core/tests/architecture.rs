//! 架构红线：talos-core 只允许依赖 talos-abi / iceoryx2 / thiserror / libc。
//!
//! 违反时不要在这里加豁免：标准消息放 `talos-msgs`，
//! tokio/网络/编解码放 `talos-bridge`，配置解析放 `talos-cli`。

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
        "talos-ffi",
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
            "talos-core 禁止依赖 `{dependency}`：底层运行时不得反向依赖消息层或应用层"
        );
    }
}
