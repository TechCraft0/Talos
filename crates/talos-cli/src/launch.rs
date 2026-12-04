//! `talos launch`: start every node from a TOML config and multiplex their output.

use std::collections::HashSet;
use std::fs;
use std::io::{BufRead, BufReader, Read};
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use anyhow::{bail, Context, Result};
use serde::Deserialize;

#[derive(Debug, Deserialize)]
struct LaunchConfig {
    /// How long to wait for SIGTERM to be handled before escalating to SIGKILL.
    #[serde(default)]
    shutdown_grace_ms: Option<u64>,
    nodes: Vec<NodeSpec>,
}

#[derive(Debug, Deserialize)]
struct NodeSpec {
    name: String,
    command: String,
    #[serde(default)]
    args: Vec<String>,
}

struct ManagedChild {
    name: String,
    child: Child,
    output_threads: Vec<JoinHandle<()>>,
    status: Option<ExitStatus>,
}

pub fn run(config_path: &str) -> Result<()> {
    let path = Path::new(config_path);
    let text = fs::read_to_string(path)
        .with_context(|| format!("failed to read launch config `{config_path}`"))?;
    let config: LaunchConfig = toml::from_str(&text)
        .with_context(|| format!("failed to parse launch config `{config_path}`"))?;

    if config.nodes.is_empty() {
        bail!("launch config `{config_path}` does not define any [[nodes]]");
    }

    let mut names = HashSet::new();
    for node in &config.nodes {
        if node.name.trim().is_empty() {
            bail!("every [[nodes]] entry needs a non-empty name");
        }
        if !names.insert(node.name.clone()) {
            bail!("duplicate node name `{}`", node.name);
        }
        if node.command.trim().is_empty() {
            bail!("node `{}` has an empty command", node.name);
        }
    }

    let shutdown = Arc::new(AtomicBool::new(false));
    let signal_flag = Arc::clone(&shutdown);
    ctrlc::set_handler(move || signal_flag.store(true, Ordering::SeqCst))
        .context("failed to install the Ctrl+C/SIGTERM handler")?;

    println!(
        "[launch] starting {} node(s) from {}",
        config.nodes.len(),
        path.display()
    );

    let mut managed = Vec::with_capacity(config.nodes.len());
    for (index, node) in config.nodes.iter().enumerate() {
        let prefix = make_prefix(index, &node.name);
        let executable = resolve_command(&node.command);
        let mut command = Command::new(&executable);
        command
            .args(&node.args)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .process_group(0);

        // Ask the kernel to SIGTERM the child if `talos launch` dies without cleanup.
        // SAFETY: `pre_exec` runs in the child between fork and exec; the closure only calls
        // the async-signal-safe `prctl` syscall.
        unsafe {
            command.pre_exec(|| {
                if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) != 0 {
                    return Err(std::io::Error::last_os_error());
                }
                Ok(())
            });
        }

        let mut child = command.spawn().with_context(|| {
            format!(
                "failed to start node `{}` ({})",
                node.name,
                executable.display()
            )
        })?;
        let pid = child.id();

        let stdout = child
            .stdout
            .take()
            .expect("child stdout is piped by the launcher");
        let stderr = child
            .stderr
            .take()
            .expect("child stderr is piped by the launcher");
        let output_threads = vec![
            spawn_forwarder(stdout, prefix.clone()),
            spawn_forwarder(stderr, prefix),
        ];

        println!("[launch] started {} (pid {pid})", node.name);
        managed.push(ManagedChild {
            name: node.name.clone(),
            child,
            output_threads,
            status: None,
        });
    }

    let grace = Duration::from_millis(config.shutdown_grace_ms.unwrap_or(5_000));
    let mut signalled = false;

    loop {
        reap_exited(&mut managed);
        if shutdown.load(Ordering::SeqCst) {
            signalled = true;
            break;
        }
        if managed.iter().all(|node| node.status.is_some()) {
            break;
        }
        thread::sleep(Duration::from_millis(100));
    }

    if signalled {
        let running = managed.iter().filter(|n| n.status.is_none()).count();
        println!("[launch] SIGINT/SIGTERM received, sending SIGTERM to {running} node(s)");
        for node in managed.iter_mut() {
            if node.status.is_none() {
                send_signal(&node.child, libc::SIGTERM);
            }
        }

        let deadline = Instant::now() + grace;
        loop {
            reap_exited(&mut managed);
            if managed.iter().all(|node| node.status.is_some()) {
                break;
            }
            if Instant::now() >= deadline {
                for node in managed.iter_mut() {
                    if node.status.is_none() {
                        println!(
                            "[launch] {} did not stop within {grace:?}, sending SIGKILL",
                            node.name
                        );
                        send_signal(&node.child, libc::SIGKILL);
                    }
                }
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
    }

    // Reap anything left (e.g. after SIGKILL) and let the output readers hit EOF.
    for node in managed.iter_mut() {
        if node.status.is_none() {
            node.status = node.child.wait().ok();
        }
    }
    for node in &mut managed {
        for handle in node.output_threads.drain(..) {
            let _ = handle.join();
        }
    }

    println!("[launch] all {} node(s) stopped", managed.len());
    Ok(())
}

fn spawn_forwarder<R: Read + Send + 'static>(stream: R, prefix: String) -> JoinHandle<()> {
    thread::spawn(move || {
        for line in BufReader::new(stream).lines() {
            match line {
                Ok(line) => println!("{prefix} {line}"),
                Err(_) => break,
            }
        }
    })
}

fn reap_exited(managed: &mut [ManagedChild]) {
    for node in managed.iter_mut() {
        if node.status.is_some() {
            continue;
        }
        match node.child.try_wait() {
            Ok(Some(status)) => {
                println!("[launch] {} exited ({})", node.name, describe(status));
                node.status = Some(status);
            }
            Ok(None) => {}
            Err(error) => {
                println!("[launch] failed to poll {}: {error}", node.name);
                // Mark the child as reaped so the supervisor can still terminate the
                // remaining nodes instead of spinning forever.
                node.status = Some(ExitStatus::from_raw(0));
            }
        }
    }
}

fn describe(status: ExitStatus) -> String {
    match status.code() {
        Some(code) => format!("code {code}"),
        None => "terminated by signal".to_owned(),
    }
}

fn send_signal(child: &Child, signal: i32) {
    // SAFETY: `kill` is called with the pid of a child we own; a vanished child just yields
    // ESRCH, which is harmless during shutdown.
    let _ = unsafe { libc::kill(child.id() as i32, signal) };
}

fn resolve_command(command: &str) -> PathBuf {
    let path = Path::new(command);
    if path.is_absolute() || command.contains('/') {
        return path.to_path_buf();
    }

    // `cargo run -p talos-cli` places the example binaries next to the CLI executable.
    if let Ok(exe) = std::env::current_exe() {
        if let Some(directory) = exe.parent() {
            let candidate = directory.join(command);
            if candidate.is_file() {
                return candidate;
            }
        }
    }

    // Fall back to a PATH lookup performed by `Command::spawn`.
    path.to_path_buf()
}

fn make_prefix(index: usize, name: &str) -> String {
    if std::env::var_os("NO_COLOR").is_some() {
        return format!("[{name}]");
    }
    const COLORS: [u8; 6] = [36, 33, 35, 32, 34, 31];
    let color = COLORS[index % COLORS.len()];
    format!("\x1b[{color}m[{name}]\x1b[0m")
}
