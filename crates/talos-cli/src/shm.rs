//! `/dev/shm` orphan reclamation for iceoryx2 shared-memory segments.
//!
//! iceoryx2 names every POSIX shared-memory object with a configurable prefix
//! (`iox2_` by default). When a process is killed with SIGKILL the kernel does
//! not unlink those objects, so a restarted supervisor would otherwise inherit
//! stale segments. We only reclaim objects that no live process has mapped,
//! which keeps concurrently running Talos/iceoryx2 sessions untouched.

use std::collections::HashSet;
use std::fs;
use std::path::Path;

/// Default iceoryx2 shared-memory prefix.
pub const SHM_PREFIX: &str = "iox2_";

/// Removes unreferenced `iox2_*` objects from `/dev/shm` and returns the count.
pub fn cleanup_orphans() -> usize {
    cleanup_orphans_in(Path::new("/dev/shm"), SHM_PREFIX)
}

/// Removes unreferenced objects with `prefix` from `directory`.
pub fn cleanup_orphans_in(directory: &Path, prefix: &str) -> usize {
    let entries = match fs::read_dir(directory) {
        Ok(entries) => entries,
        Err(_) => return 0,
    };
    let mapped = mapped_shm_names();
    let mut removed = 0;
    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        if !name.starts_with(prefix) {
            continue;
        }
        if mapped.contains(&name) {
            continue;
        }
        if fs::remove_file(entry.path()).is_ok() {
            removed += 1;
        }
    }
    removed
}

fn mapped_shm_names() -> HashSet<String> {
    let mut names = HashSet::new();
    let processes = match fs::read_dir("/proc") {
        Ok(processes) => processes,
        Err(_) => return names,
    };
    for process in processes.flatten() {
        let name = process.file_name();
        let name = name.to_string_lossy();
        if !name.chars().all(|character| character.is_ascii_digit()) {
            continue;
        }
        let maps = match fs::read_to_string(process.path().join("maps")) {
            Ok(maps) => maps,
            Err(_) => continue,
        };
        for line in maps.lines() {
            let Some(index) = line.find("/dev/shm/") else {
                continue;
            };
            let path = &line[index + "/dev/shm/".len()..];
            let path = path.split_whitespace().next().unwrap_or(path);
            if let Some(base) = Path::new(path).file_name() {
                names.insert(base.to_string_lossy().into_owned());
            }
        }
    }
    names
}
