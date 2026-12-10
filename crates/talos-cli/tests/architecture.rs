//! 架构红线：talos-cli 不得依赖 talos-msgs，也不得引入异步运行时或网络栈。
//!
//! 诊断必须基于 MsgHeader 与 iceoryx2 服务属性做类型无关自省；
//! 网络出口与 tokio 只属于 `talos-bridge`。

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
        "talos-ffi",
        "talos-bridge",
        "talos-bench",
        "tokio",
        "tokio-tungstenite",
    ];
    for dependency in forbidden {
        assert!(
            !declares(manifest, dependency),
            "talos-cli 禁止依赖 `{dependency}`：CLI 必须保持类型无关，且不引入异步运行时"
        );
    }
}
