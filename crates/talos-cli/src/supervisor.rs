//! Declarative process supervisor behind `talos up`.
//!
//! Every node runs in its own session and process group. The supervisor sets
//! `PR_SET_PDEATHSIG(SIGKILL)` on each direct child. Graceful shutdown signals
//! whole process groups.

use std::os::unix::process::CommandExt;
use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};

use crate::config::{self, NodePlan, RestartPolicy};
use crate::{shm, signals};

const TICK: Duration = Duration::from_millis(25);
const SHUTDOWN_GRACE: Duration = Duration::from_secs(2);
const STABLE_RESET: Duration = Duration::from_secs(10);

struct NodeProcess {
    plan: NodePlan,
    child: Option<Child>,
    next_start: Instant,
    restarts: u32,
    started_at: Instant,
    done: bool,
}

impl NodeProcess {
    fn new(plan: NodePlan) -> Self {
        let started_at = Instant::now();
        Self {
            next_start: started_at + plan.startup_delay,
            plan,
            child: None,
            restarts: 0,
            started_at,
            done: false,
        }
    }

    fn is_running(&self) -> bool {
        self.child.is_some()
    }
}

struct Supervisor {
    nodes: Vec<NodeProcess>,
}

/// Loads the plan and supervises children until SIGINT/SIGTERM.
pub fn run(profile: &Path, only: &[String]) -> Result<()> {
    let plans = config::load(profile, only)?;
    signals::install()?;

    let reclaimed = shm::cleanup_orphans();
    if reclaimed > 0 {
        eprintln!("[talos] reclaimed {reclaimed} orphan /dev/shm segment(s)");
    }
    if plans.is_empty() {
        eprintln!("[talos] no nodes selected; supervising empty topology");
    }

    let mut supervisor = Supervisor {
        nodes: plans.into_iter().map(NodeProcess::new).collect(),
    };
    supervisor.supervise()?;

    let reclaimed = shm::cleanup_orphans();
    if reclaimed > 0 {
        eprintln!("[talos] reclaimed {reclaimed} orphan /dev/shm segment(s) on exit");
    }
    Ok(())
}

impl Supervisor {
    fn supervise(&mut self) -> Result<()> {
        while !signals::interrupted() {
            let now = Instant::now();
            for node in &mut self.nodes {
                poll_node(node, now);
            }
            std::thread::sleep(TICK);
        }
        eprintln!("[talos] shutting down");
        self.shutdown();
        Ok(())
    }

    fn shutdown(&mut self) {
        for node in &mut self.nodes {
            if let Some(child) = node.child.as_ref() {
                let pid = child.id() as libc::pid_t;
                // SAFETY: negative pid targets the process group created by `setsid`.
                unsafe {
                    libc::kill(-pid, libc::SIGTERM);
                }
            }
        }

        let deadline = Instant::now() + SHUTDOWN_GRACE;
        loop {
            let mut alive = false;
            for node in &mut self.nodes {
                if let Some(child) = node.child.as_mut() {
                    let pid = child.id() as libc::pid_t;
                    let leader_running = !matches!(child.try_wait(), Ok(Some(_)));
                    // The leader can exit on SIGTERM while helpers in its group are still alive.
                    // SAFETY: signal 0 checks whether the process group still exists.
                    let group_running = unsafe { libc::kill(-pid, 0) == 0 };
                    if leader_running || group_running {
                        alive = true;
                    } else {
                        node.child = None;
                    }
                }
            }
            if !alive || Instant::now() >= deadline {
                break;
            }
            std::thread::sleep(Duration::from_millis(20));
        }

        for node in &mut self.nodes {
            if let Some(mut child) = node.child.take() {
                let pid = child.id() as libc::pid_t;
                // SAFETY: best-effort SIGKILL of the remaining process group.
                unsafe {
                    libc::kill(-pid, libc::SIGKILL);
                    if matches!(child.try_wait(), Ok(None)) {
                        libc::kill(pid, libc::SIGKILL);
                    }
                }
                let _ = child.wait();
            }
        }
    }
}

fn poll_node(node: &mut NodeProcess, now: Instant) {
    if let Some(child) = node.child.as_mut() {
        match child.try_wait() {
            Ok(Some(status)) => {
                let pid = child.id();
                let stable = now.duration_since(node.started_at) >= STABLE_RESET;
                node.child = None;
                if stable {
                    node.restarts = 0;
                }
                eprintln!(
                    "[talos] node={} pid={pid} exited ({status}); policy={:?}",
                    node.plan.name, node.plan.restart
                );
                if should_restart(node.plan.restart, &status) {
                    schedule_restart(node, now);
                } else {
                    node.done = true;
                }
            }
            Ok(None) => {}
            Err(error) => {
                eprintln!("[talos] node={} wait failed: {error}", node.plan.name);
                node.child = None;
                node.done = true;
            }
        }
    }

    if !node.is_running() && !node.done && now >= node.next_start {
        match spawn(&node.plan) {
            Ok(child) => {
                eprintln!("[talos] node={} started pid={}", node.plan.name, child.id());
                node.child = Some(child);
                node.started_at = Instant::now();
            }
            Err(error) => {
                eprintln!(
                    "[talos] node={} spawn failed: {error:#}; retrying",
                    node.plan.name
                );
                schedule_restart(node, now);
            }
        }
    }
}

fn should_restart(policy: RestartPolicy, status: &std::process::ExitStatus) -> bool {
    match policy {
        RestartPolicy::Never => false,
        RestartPolicy::OnFailure => !status.success(),
        RestartPolicy::Always => true,
    }
}

fn schedule_restart(node: &mut NodeProcess, now: Instant) {
    node.restarts = node.restarts.saturating_add(1).min(16);
    let factor = 1u64 << (node.restarts - 1).min(10);
    let delay = node
        .plan
        .backoff
        .saturating_mul(factor.min(u32::MAX as u64) as u32)
        .min(node.plan.max_backoff);
    node.next_start = now + delay;
    eprintln!(
        "[talos] node={} restart in {}ms (attempt {})",
        node.plan.name,
        delay.as_millis(),
        node.restarts
    );
}

fn spawn(plan: &NodePlan) -> Result<Child> {
    let mut command = Command::new(&plan.command[0]);
    command.args(&plan.command[1..]);
    command.envs(&plan.env);
    command.stdin(Stdio::null());
    command.stdout(Stdio::inherit());
    command.stderr(Stdio::inherit());

    // SAFETY: `pre_exec` runs between fork and exec; only async-signal-safe syscalls are used.
    unsafe {
        command.pre_exec(|| {
            if libc::setsid() == -1 {
                return Err(std::io::Error::last_os_error());
            }
            if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGKILL as libc::c_ulong) != 0 {
                return Err(std::io::Error::last_os_error());
            }
            // Close the race where the parent died before `prctl` took effect.
            if libc::getppid() == 1 {
                libc::_exit(1);
            }
            Ok(())
        });
    }

    command
        .spawn()
        .with_context(|| format!("unable to spawn node {:?}", plan.name))
}
