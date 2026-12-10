//! Minimal process-wide SIGINT/SIGTERM flag.

use std::sync::atomic::{AtomicBool, Ordering};

use anyhow::{anyhow, Result};

static INTERRUPTED: AtomicBool = AtomicBool::new(false);

extern "C" fn handler(_signal: libc::c_int) {
    INTERRUPTED.store(true, Ordering::SeqCst);
}

/// Installs the handlers once. Safe to call multiple times.
pub fn install() -> Result<()> {
    // SAFETY: `sigaction` is a plain C struct whose all-zero bit pattern is valid; every field
    // is explicitly initialized before the struct is passed to `sigaction` below.
    let mut action: libc::sigaction = unsafe { core::mem::zeroed() };
    action.sa_sigaction = handler as *const () as usize;
    action.sa_flags = libc::SA_RESTART;
    // SA_RESTART keeps blocking syscalls (sleep/read) transparent.
    // SAFETY: the handler has the `extern "C" fn(c_int)` signature and `sa_mask` is initialized.
    unsafe {
        libc::sigemptyset(&mut action.sa_mask);
        for signal in [libc::SIGINT, libc::SIGTERM] {
            if libc::sigaction(signal, &action, core::ptr::null_mut()) != 0 {
                return Err(anyhow!(
                    "sigaction({signal}) failed: {}",
                    std::io::Error::last_os_error()
                ));
            }
        }
    }
    Ok(())
}

/// Returns true after SIGINT/SIGTERM has been observed.
pub fn interrupted() -> bool {
    INTERRUPTED.load(Ordering::SeqCst)
}
