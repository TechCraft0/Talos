//! 架构红线：talos-bench 是顶层评估二进制，不得依赖 FFI 边界。
//!
//! 压测只允许走 abi / msgs / core / cli / bridge 的公开接口，严禁反向污染底层库。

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
    let forbidden = ["talos-ffi"];
    for dependency in forbidden {
        assert!(
            !declares(manifest, dependency),
            "talos-bench 禁止依赖 `{dependency}`：评估二进制不经过 FFI 边界"
        );
    }
}
