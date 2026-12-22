//! Cross-language zero-copy gate: compile and run the C++ and Python examples.
//!
//! The test exercises both directions (C++ publisher -> Python subscriber and Python
//! publisher -> C++ subscriber) with a 1920x1080 BGR image (6,220,800 payload bytes) and
//! checks that the received payload matches the deterministic pattern. No payload copy
//! happens on the transport path: both examples read/write shared memory in place.

use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::thread::sleep;
use std::time::Duration;

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("workspace root")
        .to_path_buf()
}

fn target_dir() -> PathBuf {
    let exe = std::env::current_exe().expect("current exe");
    // Cargo >= 1.100 places test binaries under `<target>/<profile>/build/<pkg>/<hash>/out/<bin>`,
    // whereas older Cargo uses `<target>/<profile>/deps/<bin>`. Walk ancestors to find the
    // profile directory (`debug` or `release`) reliably across both layouts.
    for ancestor in exe.ancestors().skip(1) {
        if let Some(name) = ancestor.file_name().and_then(|n| n.to_str()) {
            if matches!(name, "debug" | "release") {
                return ancestor.to_path_buf();
            }
        }
    }
    workspace_root().join("target").join("debug")
}

fn library_path(target: &Path) -> PathBuf {
    let shared = target.join("libtalos_ffi.so");
    if shared.exists() {
        return shared;
    }
    let status = Command::new("cargo")
        .args(["build", "-p", "talos-ffi", "--lib"])
        .current_dir(workspace_root())
        .status()
        .expect("run cargo build");
    assert!(status.success(), "cargo build -p talos-ffi failed");
    assert!(shared.exists(), "libtalos_ffi.so was not produced");
    shared
}

fn compile_cpp(root: &Path, target: &Path) -> PathBuf {
    let compiler = std::env::var("CXX").unwrap_or_else(|_| "c++".to_owned());
    let output = std::env::temp_dir().join(format!("talos-cpp-pubsub-{}", std::process::id()));
    let status = Command::new(&compiler)
        .args(["-std=c++20", "-O2", "-Wall", "-Wextra", "-Werror", "-I"])
        .arg(root.join("crates/talos-ffi/include"))
        .arg("-I")
        .arg(root.join("crates/talos-msgs/include"))
        .arg("-I")
        .arg(root.join("crates/talos-abi/include"))
        .arg(root.join("crates/talos-ffi/examples/cpp_pubsub.cpp"))
        .arg("-L")
        .arg(target)
        .args(["-ltalos_ffi", "-lpthread", "-ldl", "-lm", "-o"])
        .arg(&output)
        .status()
        .expect("run C++ compiler");
    assert!(status.success(), "C++ example compilation failed");
    output
}

struct Env {
    target: PathBuf,
    library: PathBuf,
    python_path: PathBuf,
}

impl Env {
    fn command(&self, program: impl AsRef<std::ffi::OsStr>) -> Command {
        let mut command = Command::new(program);
        command
            .env("LD_LIBRARY_PATH", &self.target)
            .env("TALOS_FFI_LIB", &self.library)
            .env("PYTHONPATH", &self.python_path)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        command
    }
}

fn spawn(command: &mut Command) -> Child {
    command.spawn().expect("spawn example")
}

fn wait(child: Child, label: &str) {
    let output = child.wait_with_output().expect("wait for example");
    assert!(
        output.status.success(),
        "{label} failed: {}\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
}

#[test]
fn cpp_and_python_exchange_1080p_image_without_copy() {
    let root = workspace_root();
    let target = target_dir();
    let library = library_path(&target);
    let cpp = compile_cpp(&root, &target);
    let env = Env {
        target,
        library,
        python_path: root.join("crates/talos-ffi/python"),
    };
    let python_example = root.join("crates/talos-ffi/examples/python_pubsub.py");

    // C++ publisher -> Python subscriber.
    let mut publisher = env.command(&cpp);
    let publisher = spawn(publisher.arg("pub"));
    sleep(Duration::from_millis(300));
    let mut subscriber = env.command("python3");
    let subscriber = subscriber.arg(&python_example).arg("sub");
    let status = subscriber.status().expect("run python subscriber");
    wait(publisher, "cpp publisher");
    assert!(status.success(), "python subscriber failed");
    sleep(Duration::from_millis(200));

    // Python publisher -> C++ subscriber.
    let mut python_publisher = env.command("python3");
    let python_publisher = spawn(python_publisher.arg(&python_example).arg("pub"));
    sleep(Duration::from_millis(300));
    let mut cpp_subscriber = env.command(&cpp);
    let status = cpp_subscriber
        .arg("sub")
        .status()
        .expect("run cpp subscriber");
    wait(python_publisher, "python publisher");
    assert!(status.success(), "cpp subscriber failed");

    let _ = std::fs::remove_file(cpp);
}
