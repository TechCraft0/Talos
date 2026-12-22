//! Talos L3 C99 ABI.
//!
//! This crate is a thin, version-stable boundary over [`talos_core`]. It exports opaque
//! handles plus plain `int32_t` status codes and never exposes Rust-only types. Payloads
//! are always borrowed in place from iceoryx2 shared memory: `talos_pub_loan_bytes` returns
//! a writable pointer into the loaned chunk and `talos_sub_take` returns a read-only pointer
//! into the received chunk.
//!
//! Every node created here owns a background control-plane thread (1 Hz telemetry plus the
//! `/_talos/ctl/<node>` request-response service) and resolves `TALOS_REMAP_*` /
//! `TALOS_PARAM_*` at startup, so external nodes inherit the same runtime contract as Rust
//! nodes.
//!
//! It must never depend on `talos-msgs` or `tokio`.

#![deny(missing_docs)]
#![deny(unsafe_op_in_unsafe_fn)]
#![deny(clippy::undocumented_unsafe_blocks)]
#![deny(clippy::print_stdout, clippy::print_stderr, clippy::dbg_macro)]

use core::ffi::c_char;
use std::cell::RefCell;
use std::ffi::{CStr, CString};
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use talos_abi::{ControlCommand, MsgHeader, NodeState, ParamValue, TalosQos};
use talos_core::context::Context;
use talos_core::control::{apply_command, ControlServer, TelemetryPublisher};
use talos_core::raw::{
    ByteLoan, BytePublisher, ByteSubscriber, FixedLoan, FixedPublisher, RawSample,
};
use talos_core::transport::Qos;
use talos_core::wiring::{ParamTable, RemapTable};
use talos_core::Error;

/// Operation succeeded.
pub const TALOS_OK: i32 = 0;
/// Invalid argument or malformed contract.
pub const TALOS_INVALID_ARGUMENT: i32 = 1;
/// Requested object/topic/node does not exist.
pub const TALOS_NOT_FOUND: i32 = 2;
/// Memory pool or shared-memory allocation exhausted.
pub const TALOS_NO_MEMORY: i32 = 3;
/// Operation timed out.
pub const TALOS_TIMEOUT: i32 = 4;
/// Operation is not supported by this build/backend.
pub const TALOS_UNSUPPORTED: i32 = 5;
/// Resource is temporarily busy.
pub const TALOS_BUSY: i32 = 6;
/// Internal invariant failure.
pub const TALOS_INTERNAL: i32 = 7;
/// Timeout value that blocks [`talos_sub_take_timeout`] until a sample arrives.
pub const TALOS_WAIT_FOREVER: u64 = 0xFFFF_FFFF_FFFF_FFFF;

/// Opaque Talos node handle.
pub struct Node {
    inner: Box<NodeInner>,
}

/// Opaque dynamic publisher handle.
pub struct Pub {
    inner: Box<PubInner>,
}

/// Opaque subscription handle.
pub struct Sub {
    inner: Box<SubInner>,
}

/// Opaque sample handle (loaned or received).
pub struct Sample {
    inner: Box<SampleInner>,
}

struct NodeInner {
    context: Context,
    remap: RemapTable,
    params: Arc<Mutex<ParamTable>>,
    state: Arc<AtomicU8>,
    stop: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
}

struct PubInner {
    publisher: PublisherInner,
    state: Arc<AtomicU8>,
}

enum PublisherInner {
    Dynamic(Box<BytePublisher>),
    Fixed(Box<FixedPublisher>),
}

struct SubInner {
    subscriber: ByteSubscriber,
}

enum SampleInner {
    Loan(ByteLoan<'static>),
    FixedLoan(FixedLoan<'static>),
    Received(RawSample),
}

impl SampleInner {
    fn bytes(&self) -> &[u8] {
        match self {
            SampleInner::Loan(loan) => loan.bytes(),
            SampleInner::FixedLoan(loan) => loan.bytes(),
            SampleInner::Received(raw) => raw.bytes(),
        }
    }

    fn payload_len(&self) -> usize {
        match self {
            SampleInner::Loan(loan) => loan.payload_len(),
            SampleInner::FixedLoan(loan) => loan.len(),
            SampleInner::Received(raw) => {
                if raw.is_dynamic() {
                    raw.payload().len()
                } else {
                    raw.bytes().len()
                }
            }
        }
    }

    fn payload_base(&mut self) -> *mut u8 {
        match self {
            SampleInner::Loan(loan) => loan.payload_mut().as_mut_ptr(),
            SampleInner::FixedLoan(loan) => loan.bytes_mut().as_mut_ptr(),
            SampleInner::Received(raw) => {
                if raw.is_dynamic() {
                    raw.payload().as_ptr() as *mut u8
                } else {
                    raw.bytes().as_ptr() as *mut u8
                }
            }
        }
    }

    fn meta_ptr(&mut self) -> *mut u8 {
        match self {
            SampleInner::Loan(loan) => loan.meta_mut().as_mut_ptr(),
            SampleInner::FixedLoan(_) => core::ptr::null_mut(),
            SampleInner::Received(raw) => match raw.meta() {
                Some(meta) => meta.as_ptr() as *mut u8,
                None => core::ptr::null_mut(),
            },
        }
    }
}

thread_local! {
    /// Last human-readable failure of the calling thread (`talos_last_error`).
    static LAST_ERROR: RefCell<CString> = RefCell::new(CString::new("").expect("empty CString"));
}

fn set_last_error(message: &str) {
    let sanitized = message.replace('\0', " ");
    LAST_ERROR.with(|slot| {
        *slot.borrow_mut() =
            CString::new(sanitized).unwrap_or_else(|_| CString::new("").expect("empty CString"));
    });
}

fn clear_last_error() {
    LAST_ERROR.with(|slot| {
        *slot.borrow_mut() = CString::new("").expect("empty CString");
    });
}

fn qos_from_abi(qos: TalosQos) -> Qos {
    match qos {
        TalosQos::Sensor => Qos::Sensor,
        TalosQos::State => Qos::State,
        TalosQos::Command => Qos::Command,
    }
}

fn node_state_from_u8(value: u8) -> NodeState {
    match value {
        0 => NodeState::Initializing,
        1 => NodeState::Running,
        2 => NodeState::Paused,
        _ => NodeState::Bypass,
    }
}

fn node_state_to_u8(state: NodeState) -> u8 {
    match state {
        NodeState::Initializing => 0,
        NodeState::Running => 1,
        NodeState::Paused => 2,
        NodeState::Bypass => 3,
    }
}

fn map_error(error: &Error) -> i32 {
    match error {
        Error::InvalidName(_) => TALOS_NOT_FOUND,
        Error::UnknownPort(_) => TALOS_NOT_FOUND,
        Error::Timeout => TALOS_TIMEOUT,
        Error::PayloadTooLarge(_) => TALOS_INVALID_ARGUMENT,
        Error::Misaligned(_) | Error::HeaderLayout => TALOS_INTERNAL,
        Error::TypeMismatch { .. } => TALOS_INVALID_ARGUMENT,
        Error::InvalidState(_) | Error::NotInitialized => TALOS_BUSY,
        Error::Ipc(_) => TALOS_INTERNAL,
        // `Error` is non-exhaustive: runtime errors added later must not break the C ABI.
        _ => TALOS_INTERNAL,
    }
}

/// # Safety
///
/// `pointer` must be null or a valid NUL-terminated UTF-8 string.
unsafe fn c_str<'a>(pointer: *const c_char) -> Result<&'a str, i32> {
    if pointer.is_null() {
        return Err(TALOS_INVALID_ARGUMENT);
    }
    // SAFETY: `pointer` was checked non-null above, and this function's caller contract
    // requires it to point at a NUL-terminated string, so `CStr::from_ptr` scans only up to
    // that terminator within the caller's live buffer.
    let value = unsafe { CStr::from_ptr(pointer) };
    value.to_str().map_err(|_| TALOS_INVALID_ARGUMENT)
}

fn worker_main(
    name: String,
    node_id: u32,
    params: Arc<Mutex<ParamTable>>,
    state: Arc<AtomicU8>,
    stop: Arc<AtomicBool>,
    ready: std::sync::mpsc::Sender<Result<(), String>>,
) {
    // iceoryx2 ports are single-threaded (`Rc` based), so every control/telemetry port is
    // created *inside* this thread and never crosses a thread boundary.
    let context = match Context::create(&format!("{name}-ctl")) {
        Ok(context) => context,
        Err(error) => {
            let _ = ready.send(Err(error.to_string()));
            return;
        }
    };
    let control = match ControlServer::create(context.node(), &name) {
        Ok(server) => server,
        Err(error) => {
            let _ = ready.send(Err(error.to_string()));
            return;
        }
    };
    let mut telemetry = match TelemetryPublisher::create(context.node(), node_id) {
        Ok(publisher) => publisher,
        Err(error) => {
            let _ = ready.send(Err(error.to_string()));
            return;
        }
    };
    let _ = ready.send(Ok(()));

    let mut loop_count = 0u64;
    let mut last_cycle_ns = 0u64;
    while !stop.load(Ordering::Relaxed) {
        let started = Instant::now();
        let current_state = state.clone();
        let current_params = params.clone();
        let handled = control
            .poll(|command: &ControlCommand| {
                let mut current = node_state_from_u8(current_state.load(Ordering::Relaxed));
                let response = match current_params.lock() {
                    Ok(mut table) => apply_command(command, &mut current, &mut table),
                    Err(poisoned) => {
                        let mut table = poisoned.into_inner();
                        apply_command(command, &mut current, &mut table)
                    }
                };
                current_state.store(node_state_to_u8(current), Ordering::Relaxed);
                response
            })
            .unwrap_or(0);
        let _ = telemetry.maybe_publish(
            node_state_from_u8(state.load(Ordering::Relaxed)),
            loop_count,
            last_cycle_ns,
            0,
            0,
        );
        last_cycle_ns = started.elapsed().as_nanos() as u64;
        loop_count = loop_count.wrapping_add(1);
        if handled == 0 {
            let _ = control.wait(Duration::from_millis(50));
        }
    }
}

/// Creates a Talos node, applying `TALOS_CPU_MASK`, `TALOS_PRIORITY`, `TALOS_REMAP_*` and
/// `TALOS_PARAM_*` from the environment.
///
/// Returns `NULL` on failure; call [`talos_last_error`] for the reason. The returned handle
/// must be destroyed with [`talos_node_destroy`] after all publishers and subscriptions have
/// been destroyed.
///
/// # Safety
///
/// `name` must be a valid NUL-terminated string.
#[no_mangle]
pub unsafe extern "C" fn talos_node_create(name: *const c_char) -> *mut Node {
    // SAFETY: this function's contract requires `name` to point at a NUL-terminated string.
    let name = match unsafe { c_str(name) } {
        Ok(name) => name,
        Err(_) => {
            set_last_error("talos_node_create: name is NULL or not valid UTF-8");
            return core::ptr::null_mut();
        }
    };
    match Node::create(name) {
        Ok(node) => {
            clear_last_error();
            Box::into_raw(Box::new(node))
        }
        Err(error) => {
            set_last_error(&format!("talos_node_create({name:?}) failed: {error}"));
            core::ptr::null_mut()
        }
    }
}

impl Node {
    fn create(name: &str) -> Result<Self, Error> {
        let context = Context::create(name)?;
        let params = Arc::new(Mutex::new(ParamTable::from_env()));
        let state = Arc::new(AtomicU8::new(node_state_to_u8(NodeState::Running)));
        let stop = Arc::new(AtomicBool::new(false));
        let (ready_tx, ready_rx) = std::sync::mpsc::channel();
        let worker_name = name.to_owned();
        let node_id = context.node_id();
        let worker_params = params.clone();
        let worker_state = state.clone();
        let worker_stop = stop.clone();
        let handle = thread::Builder::new()
            .name(format!("talos-ffi-ctl-{name}"))
            .spawn(move || {
                worker_main(
                    worker_name,
                    node_id,
                    worker_params,
                    worker_state,
                    worker_stop,
                    ready_tx,
                )
            })
            .map_err(|error| Error::Ipc(error.to_string()))?;
        match ready_rx.recv_timeout(Duration::from_secs(2)) {
            Ok(Ok(())) => {}
            Ok(Err(message)) => {
                stop.store(true, Ordering::Relaxed);
                let _ = handle.join();
                return Err(Error::Ipc(message));
            }
            Err(error) => {
                stop.store(true, Ordering::Relaxed);
                let _ = handle.join();
                return Err(Error::Ipc(format!("control thread did not start: {error}")));
            }
        }
        Ok(Self {
            inner: Box::new(NodeInner {
                context,
                remap: RemapTable::from_env(),
                params,
                state,
                stop,
                worker: Some(handle),
            }),
        })
    }
}

/// Destroys a node and stops its control/telemetry thread.
///
/// # Safety
///
/// `node` must be a handle returned by [`talos_node_create`] and must not be used again.
#[no_mangle]
pub unsafe extern "C" fn talos_node_destroy(node: *mut Node) {
    if node.is_null() {
        return;
    }
    // SAFETY: `node` was checked non-null and this function's contract requires it to be a
    // pointer produced by `Box::into_raw` in `talos_node_create` that is not used again, so
    // this `Box::from_raw` is the unique reclaim of that allocation.
    let mut node = unsafe { Box::from_raw(node) };
    node.inner.stop.store(true, Ordering::Relaxed);
    if let Some(worker) = node.inner.worker.take() {
        let _ = worker.join();
    }
}

/// Returns the current [`NodeState`] as an `int32_t` (0..3).
///
/// # Safety
///
/// `node` must be a valid node handle.
#[no_mangle]
pub unsafe extern "C" fn talos_node_state(node: *const Node) -> i32 {
    if node.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: `node` is non-null (checked by this export or by its only callers) and by
    // contract points to a live `Node` handle that outlives this call, so the reference is
    // valid for the duration of the borrow.
    let node = unsafe { &*node };
    node.inner.state.load(Ordering::Relaxed) as i32
}

/// Resolves a logical topic name through `TALOS_REMAP_*` into `buffer`.
///
/// Returns [`TALOS_OK`] on success, [`TALOS_INVALID_ARGUMENT`] when the buffer is too small.
///
/// # Safety
///
/// `node` must be valid, `logical` a NUL-terminated string and `buffer` writable for
/// `capacity` bytes.
#[no_mangle]
pub unsafe extern "C" fn talos_node_resolve_topic(
    node: *const Node,
    logical: *const c_char,
    buffer: *mut c_char,
    capacity: usize,
) -> i32 {
    if node.is_null() || buffer.is_null() || capacity == 0 {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: this function's contract requires `logical` to point at a NUL-terminated string.
    let logical = match unsafe { c_str(logical) } {
        Ok(value) => value,
        Err(code) => return code,
    };
    // SAFETY: `node` is non-null (checked by this export or by its only callers) and by
    // contract points to a live `Node` handle that outlives this call, so the reference is
    // valid for the duration of the borrow.
    let node = unsafe { &*node };
    let resolved = node.inner.remap.resolve(logical);
    let needed = resolved.len() + 1;
    if capacity < needed {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: the earlier `capacity < needed` check (with `needed == resolved.len() + 1`)
    // guarantees `buffer` is writable for at least `resolved.len() + 1` bytes per this
    // function's contract, so both the copy and the trailing NUL write stay in bounds; the
    // source slice is valid and cannot overlap `buffer`, which is distinct caller storage.
    unsafe {
        core::ptr::copy_nonoverlapping(resolved.as_ptr().cast::<c_char>(), buffer, resolved.len());
        *buffer.add(resolved.len()) = 0;
    }
    TALOS_OK
}

fn store_param(node: *const Node, key: *const c_char, value: ParamValue) -> i32 {
    // SAFETY: `key` is a NUL-terminated string per the calling export's contract.
    let key = match unsafe { c_str(key) } {
        Ok(value) => value,
        Err(code) => return code,
    };
    // SAFETY: `node` is non-null (checked by this export or by its only callers) and by
    // contract points to a live `Node` handle that outlives this call, so the reference is
    // valid for the duration of the borrow.
    let node = unsafe { &*node };
    let mut table = match node.inner.params.lock() {
        Ok(table) => table,
        Err(poisoned) => poisoned.into_inner(),
    };
    table.set(ParamTable::id(key), value);
    TALOS_OK
}

/// Sets an `i64` runtime parameter.
///
/// # Safety
///
/// `node` must be valid and `key` a NUL-terminated string.
#[no_mangle]
pub unsafe extern "C" fn talos_node_set_param_i64(
    node: *const Node,
    key: *const c_char,
    value: i64,
) -> i32 {
    if node.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    store_param(node, key, ParamValue::from_i64(value))
}

/// Sets an `f64` runtime parameter.
///
/// # Safety
///
/// `node` must be valid and `key` a NUL-terminated string.
#[no_mangle]
pub unsafe extern "C" fn talos_node_set_param_f64(
    node: *const Node,
    key: *const c_char,
    value: f64,
) -> i32 {
    if node.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    store_param(node, key, ParamValue::from_f64(value))
}

/// Reads an `i64` runtime parameter.
///
/// # Safety
///
/// `node` must be valid, `key` a NUL-terminated string and `out` writable.
#[no_mangle]
pub unsafe extern "C" fn talos_node_get_param_i64(
    node: *const Node,
    key: *const c_char,
    out: *mut i64,
) -> i32 {
    if node.is_null() || out.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: `key` is a NUL-terminated string per the calling export's contract.
    let key = match unsafe { c_str(key) } {
        Ok(value) => value,
        Err(code) => return code,
    };
    // SAFETY: `node` is non-null (checked by this export or by its only callers) and by
    // contract points to a live `Node` handle that outlives this call, so the reference is
    // valid for the duration of the borrow.
    let node = unsafe { &*node };
    let table = match node.inner.params.lock() {
        Ok(table) => table,
        Err(poisoned) => poisoned.into_inner(),
    };
    match table
        .get(ParamTable::id(key))
        .and_then(|value| value.as_i64())
    {
        Some(value) => {
            // SAFETY: `out` was checked non-null and is writable for one value per this
            // function's contract.
            unsafe { *out = value };
            TALOS_OK
        }
        None => TALOS_NOT_FOUND,
    }
}

/// Reads an `f64` runtime parameter.
///
/// # Safety
///
/// `node` must be valid, `key` a NUL-terminated string and `out` writable.
#[no_mangle]
pub unsafe extern "C" fn talos_node_get_param_f64(
    node: *const Node,
    key: *const c_char,
    out: *mut f64,
) -> i32 {
    if node.is_null() || out.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: `key` is a NUL-terminated string per the calling export's contract.
    let key = match unsafe { c_str(key) } {
        Ok(value) => value,
        Err(code) => return code,
    };
    // SAFETY: `node` is non-null (checked by this export or by its only callers) and by
    // contract points to a live `Node` handle that outlives this call, so the reference is
    // valid for the duration of the borrow.
    let node = unsafe { &*node };
    let table = match node.inner.params.lock() {
        Ok(table) => table,
        Err(poisoned) => poisoned.into_inner(),
    };
    match table
        .get(ParamTable::id(key))
        .and_then(|value| value.as_f64())
    {
        Some(value) => {
            // SAFETY: `out` was checked non-null and is writable for one value per this
            // function's contract.
            unsafe { *out = value };
            TALOS_OK
        }
        None => TALOS_NOT_FOUND,
    }
}

/// Creates a dynamic byte publisher. `topic` is resolved through `TALOS_REMAP_*`.
///
/// The topic is created with the requested `qos` preset and 64-byte payload alignment,
/// matching [`talos_core::transport::DynamicPublisher`].
///
/// # Safety
///
/// `node`, `topic` and `type_name` must be valid; `type_name` is a NUL-terminated string and
/// `qos` must be a valid [`TalosQos`].
#[no_mangle]
pub unsafe extern "C" fn talos_pub_create(
    node: *mut Node,
    topic: *const c_char,
    type_name: *const c_char,
    type_hash: u64,
    qos: TalosQos,
) -> *mut Pub {
    if node.is_null() {
        set_last_error("talos_pub_create: node is NULL");
        return core::ptr::null_mut();
    }
    // SAFETY: `node` is non-null (checked by this export or by its only callers) and by
    // contract points to a live `Node` handle that outlives this call, so the reference is
    // valid for the duration of the borrow.
    let node = unsafe { &*node };
    // SAFETY: this function's contract requires both `topic` and `type_name` to point at
    // NUL-terminated strings.
    let (Ok(topic), Ok(type_name)) = (unsafe { c_str(topic) }, unsafe { c_str(type_name) }) else {
        set_last_error("talos_pub_create: topic or type_name is NULL/not UTF-8");
        return core::ptr::null_mut();
    };
    let resolved = node.inner.remap.resolve(topic);
    match BytePublisher::open_or_create(
        node.inner.context.node(),
        resolved,
        type_name,
        type_hash,
        qos_from_abi(qos),
        64,
        node.inner.context.node_id(),
    ) {
        Ok(publisher) => {
            clear_last_error();
            Box::into_raw(Box::new(Pub {
                inner: Box::new(PubInner {
                    publisher: PublisherInner::Dynamic(Box::new(publisher)),
                    state: node.inner.state.clone(),
                }),
            }))
        }
        Err(error) => {
            set_last_error(&format!("talos_pub_create({resolved:?}) failed: {error}"));
            core::ptr::null_mut()
        }
    }
}

/// Creates a fixed-size publisher (track A). `payload_size` is `sizeof(T)` and must be a
/// multiple of 64; the chunk layout is identical to [`talos_core::transport::Publisher<T>`].
///
/// Returns `NULL` on failure; call [`talos_last_error`].
///
/// # Safety
///
/// `node`, `topic` and `type_name` must be valid; `type_name` is a NUL-terminated string and
/// `qos` must be a valid [`TalosQos`].
#[no_mangle]
pub unsafe extern "C" fn talos_pub_create_fixed(
    node: *mut Node,
    topic: *const c_char,
    type_name: *const c_char,
    type_hash: u64,
    payload_size: u32,
    qos: TalosQos,
) -> *mut Pub {
    if node.is_null() {
        set_last_error("talos_pub_create_fixed: node is NULL");
        return core::ptr::null_mut();
    }
    // SAFETY: `node` is non-null (checked above) and points to a live handle by contract.
    let node = unsafe { &*node };
    // SAFETY: this function's contract requires both strings to be NUL-terminated.
    let (Ok(topic), Ok(type_name)) = (unsafe { c_str(topic) }, unsafe { c_str(type_name) }) else {
        set_last_error("talos_pub_create_fixed: topic or type_name is NULL/not UTF-8");
        return core::ptr::null_mut();
    };
    let resolved = node.inner.remap.resolve(topic);
    match FixedPublisher::open_or_create(
        node.inner.context.node(),
        resolved,
        type_name,
        type_hash,
        qos_from_abi(qos),
        payload_size as usize,
        node.inner.context.node_id(),
    ) {
        Ok(publisher) => {
            clear_last_error();
            Box::into_raw(Box::new(Pub {
                inner: Box::new(PubInner {
                    publisher: PublisherInner::Fixed(Box::new(publisher)),
                    state: node.inner.state.clone(),
                }),
            }))
        }
        Err(error) => {
            set_last_error(&format!(
                "talos_pub_create_fixed({resolved:?}, {payload_size} bytes) failed: {error}"
            ));
            core::ptr::null_mut()
        }
    }
}

/// Destroys a publisher. All outstanding loans must be released first.
///
/// # Safety
///
/// `publisher` must be a handle returned by [`talos_pub_create`] and must not be used again.
#[no_mangle]
pub unsafe extern "C" fn talos_pub_destroy(publisher: *mut Pub) {
    if !publisher.is_null() {
        // SAFETY: `publisher` was checked non-null and this function's contract requires it to be
        // a pointer produced by `Box::into_raw` in `talos_pub_create` that is not used again, so
        // this `Box::from_raw` is the unique reclaim of that allocation.
        unsafe { drop(Box::from_raw(publisher)) };
    }
}

/// Loans `payload_len` writable payload bytes and returns the loan plus a pointer to the
/// payload (offset 128 inside the chunk). The 64-byte metadata block is zeroed and the
/// 64-byte [`MsgHeader`] is already stamped; `timestamp_ns` is written by
/// [`talos_pub_commit`] after the payload copy.
///
/// # Safety
///
/// `publisher` must be a dynamic publisher; `out_sample` and `out_bytes` must be writable
/// pointers.
#[no_mangle]
pub unsafe extern "C" fn talos_pub_loan_bytes(
    publisher: *mut Pub,
    payload_len: u32,
    out_sample: *mut *mut Sample,
    out_bytes: *mut *mut u8,
) -> i32 {
    if publisher.is_null() || out_sample.is_null() || out_bytes.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: `publisher` was checked non-null and by contract points to a live `Pub` handle
    // that outlives this call, so the reference is valid for the duration of the borrow.
    let publisher = unsafe { &*publisher };
    let PublisherInner::Dynamic(dynamic) = &publisher.inner.publisher else {
        set_last_error("talos_pub_loan_bytes: publisher is fixed-size");
        return TALOS_INVALID_ARGUMENT;
    };
    let loan = match dynamic.loan(payload_len as usize) {
        Ok(loan) => loan,
        Err(error) => {
            set_last_error(&format!(
                "talos_pub_loan_bytes({payload_len}) failed: {error}"
            ));
            return map_error(&error);
        }
    };
    // SAFETY: `ByteLoan` carries only a phantom borrow; the C caller keeps the publisher
    // alive for the whole loan lifetime by contract.
    let loan: ByteLoan<'static> = unsafe { core::mem::transmute(loan) };
    let mut sample = Box::new(Sample {
        inner: Box::new(SampleInner::Loan(loan)),
    });
    let bytes = sample.inner.payload_base();
    // SAFETY: `out_sample` and `out_bytes` were checked non-null and are writable for one
    // pointer each per this function's contract; `sample` was just allocated and `bytes`
    // points into its payload, so both stores are in bounds.
    unsafe {
        *out_sample = Box::into_raw(sample);
        *out_bytes = bytes;
    }
    TALOS_OK
}

/// Loans one whole fixed-size message and returns the loan plus a pointer to its first byte
/// (offset 0). The caller writes every byte; [`talos_pub_commit`] re-stamps the header and
/// the commit timestamp.
///
/// # Safety
///
/// `publisher` must be a fixed-size publisher; `out_sample` and `out_bytes` must be writable
/// pointers.
#[no_mangle]
pub unsafe extern "C" fn talos_pub_loan_fixed(
    publisher: *mut Pub,
    out_sample: *mut *mut Sample,
    out_bytes: *mut *mut u8,
) -> i32 {
    if publisher.is_null() || out_sample.is_null() || out_bytes.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: `publisher` was checked non-null and by contract points to a live `Pub` handle
    // that outlives this call, so the reference is valid for the duration of the borrow.
    let publisher = unsafe { &*publisher };
    let PublisherInner::Fixed(fixed) = &publisher.inner.publisher else {
        set_last_error("talos_pub_loan_fixed: publisher is dynamic");
        return TALOS_INVALID_ARGUMENT;
    };
    let loan = match fixed.loan() {
        Ok(loan) => loan,
        Err(error) => {
            set_last_error(&format!("talos_pub_loan_fixed failed: {error}"));
            return map_error(&error);
        }
    };
    // SAFETY: `FixedLoan` carries only a phantom borrow; the C caller keeps the publisher
    // alive for the whole loan lifetime by contract.
    let loan: FixedLoan<'static> = unsafe { core::mem::transmute(loan) };
    let mut sample = Box::new(Sample {
        inner: Box::new(SampleInner::FixedLoan(loan)),
    });
    let bytes = sample.inner.payload_base();
    // SAFETY: every out-pointer was checked non-null and is writable per this function's
    // contract; `sample` was just allocated and `bytes` points into its chunk.
    unsafe {
        *out_sample = Box::into_raw(sample);
        *out_bytes = bytes;
    }
    TALOS_OK
}

/// Returns the 64-byte metadata block (offset 64) of a sample, or `NULL` when the sample has
/// none (fixed-size messages).
///
/// The pointer is writable for a loan and read-only for a received sample, so
/// `talos_sample_meta(sub_sample)` gives subscribers the same view publishers wrote.
///
/// # Safety
///
/// `sample` must be a live handle.
#[no_mangle]
pub unsafe extern "C" fn talos_sample_meta(sample: *mut Sample) -> *mut u8 {
    if sample.is_null() {
        return core::ptr::null_mut();
    }
    // SAFETY: `sample` was checked non-null and by contract is a live handle; it is borrowed
    // mutably only for the duration of this call.
    let sample = unsafe { &mut *sample };
    sample.inner.meta_ptr()
}

/// Returns the read-only 64-byte [`MsgHeader`] of a sample.
///
/// # Safety
///
/// `sample` must be a live handle.
#[no_mangle]
pub unsafe extern "C" fn talos_sample_header(sample: *const Sample) -> *const MsgHeader {
    if sample.is_null() {
        return core::ptr::null();
    }
    // SAFETY: `sample` was checked non-null and by contract is a live handle; the returned
    // header pointer borrows storage owned by the sample, which outlives the call.
    let sample = unsafe { &*sample };
    sample.inner.bytes().as_ptr().cast::<MsgHeader>()
}

/// Returns the payload pointer of a sample or `NULL` when the handle is invalid.
///
/// Dynamic samples return the payload at offset 128 (after the header and metadata block);
/// fixed-size samples return the first byte of the whole message (offset 0), so `T*` casts
/// line up with the bytes written by a fixed publisher.
///
/// # Safety
///
/// `sample` must be a live handle.
#[no_mangle]
pub unsafe extern "C" fn talos_sample_payload(sample: *mut Sample) -> *mut u8 {
    if sample.is_null() {
        return core::ptr::null_mut();
    }
    // SAFETY: `sample` was checked non-null and by contract is a live handle; the payload
    // pointer it returns is valid for the sample's lifetime.
    unsafe { (&mut *sample).inner.payload_base() }
}

/// Returns the payload length in bytes of a sample.
///
/// # Safety
///
/// `sample` must be a live handle.
#[no_mangle]
pub unsafe extern "C" fn talos_sample_payload_len(sample: *const Sample) -> u32 {
    if sample.is_null() {
        return 0;
    }
    // SAFETY: `sample` was checked non-null and by contract is a live handle, so reading its
    // payload length through the shared reference is valid.
    (unsafe { (&*sample).inner.payload_len() }) as u32
}

/// Publishes a loaned sample, stamping `MsgHeader::timestamp_ns` after the payload was
/// written. When the node is `Paused` the loan is discarded without sending, which makes the
/// control plane observable from external nodes.
///
/// # Safety
///
/// `publisher` must be the publisher that created `sample`; the sample is consumed.
#[no_mangle]
pub unsafe extern "C" fn talos_pub_commit(publisher: *mut Pub, sample: *mut Sample) -> i32 {
    commit_impl(publisher, sample, None)
}

/// Publishes a loaned sample with an explicit hardware capture timestamp.
///
/// # Safety
///
/// `publisher` must be the publisher that created `sample`; the sample is consumed.
#[no_mangle]
pub unsafe extern "C" fn talos_pub_commit_at(
    publisher: *mut Pub,
    sample: *mut Sample,
    timestamp_ns: u64,
) -> i32 {
    commit_impl(publisher, sample, Some(timestamp_ns))
}

fn commit_impl(publisher: *mut Pub, sample: *mut Sample, timestamp_ns: Option<u64>) -> i32 {
    if publisher.is_null() || sample.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: `publisher` was checked non-null and by contract points to a live `Pub` handle
    // that outlives this call, so the reference is valid for the duration of the borrow.
    let publisher = unsafe { &*publisher };
    // SAFETY: `sample` was checked non-null and by contract was produced by `Box::into_raw`
    // (in `talos_pub_loan_bytes`, `talos_pub_loan_fixed` or `talos_sub_take`); this function
    // consumes the handle, so this `Box::from_raw` is the unique reclaim.
    let sample = unsafe { Box::from_raw(sample) };
    if publisher.inner.state.load(Ordering::Relaxed) == node_state_to_u8(NodeState::Paused) {
        return TALOS_OK;
    }
    let Sample { inner } = *sample;
    match (&publisher.inner.publisher, *inner) {
        (PublisherInner::Dynamic(dynamic), SampleInner::Loan(loan)) => {
            let result = match timestamp_ns {
                Some(timestamp_ns) => dynamic.commit_at(loan, timestamp_ns),
                None => dynamic.commit(loan),
            };
            match result {
                Ok(()) => TALOS_OK,
                Err(error) => {
                    set_last_error(&format!("talos_pub_commit failed: {error}"));
                    map_error(&error)
                }
            }
        }
        (PublisherInner::Fixed(fixed), SampleInner::FixedLoan(loan)) => {
            let result = match timestamp_ns {
                Some(timestamp_ns) => fixed.commit_at(loan, timestamp_ns),
                None => fixed.commit(loan),
            };
            match result {
                Ok(()) => TALOS_OK,
                Err(error) => {
                    set_last_error(&format!("talos_pub_commit failed: {error}"));
                    map_error(&error)
                }
            }
        }
        _ => {
            set_last_error("talos_pub_commit: publisher and sample kinds do not match");
            TALOS_INVALID_ARGUMENT
        }
    }
}

/// Releases a sample handle. Loaned samples are returned to the pool without publishing.
///
/// # Safety
///
/// `sample` must be a live handle that is not used again.
#[no_mangle]
pub unsafe extern "C" fn talos_sample_release(sample: *mut Sample) -> i32 {
    if sample.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: `sample` was checked non-null and by contract is a handle produced by
    // `Box::into_raw` that is not used again, so this `Box::from_raw` is the unique reclaim
    // of that allocation.
    unsafe { drop(Box::from_raw(sample)) };
    TALOS_OK
}

/// Opens an existing topic for raw reads with the requested `qos`. Returns `NULL` when the
/// topic is not available; call [`talos_last_error`].
///
/// # Safety
///
/// `node` must be valid, `topic` a NUL-terminated string and `qos` a valid [`TalosQos`].
#[no_mangle]
pub unsafe extern "C" fn talos_sub_create(
    node: *mut Node,
    topic: *const c_char,
    qos: TalosQos,
) -> *mut Sub {
    open_sub(node, topic, None, qos)
}

/// Opens an existing fixed-size topic for raw reads, verifying `payload_size` matches the
/// publisher. Returns `NULL` on failure; call [`talos_last_error`].
///
/// # Safety
///
/// `node` must be valid, `topic` a NUL-terminated string and `qos` a valid [`TalosQos`].
#[no_mangle]
pub unsafe extern "C" fn talos_sub_create_fixed(
    node: *mut Node,
    topic: *const c_char,
    payload_size: u32,
    qos: TalosQos,
) -> *mut Sub {
    open_sub(node, topic, Some(payload_size as usize), qos)
}

fn open_sub(
    node: *mut Node,
    topic: *const c_char,
    expected_payload_size: Option<usize>,
    qos: TalosQos,
) -> *mut Sub {
    if node.is_null() {
        set_last_error("talos_sub_create: node is NULL");
        return core::ptr::null_mut();
    }
    // SAFETY: `node` is non-null (checked above) and by contract points to a live `Node`
    // handle that outlives this call.
    let node = unsafe { &*node };
    // SAFETY: this function's contract requires `topic` to point at a NUL-terminated string.
    let Ok(topic) = (unsafe { c_str(topic) }) else {
        set_last_error("talos_sub_create: topic is NULL or not valid UTF-8");
        return core::ptr::null_mut();
    };
    let resolved = node.inner.remap.resolve(topic);
    let subscriber =
        match ByteSubscriber::open(node.inner.context.node(), resolved, qos_from_abi(qos)) {
            Ok(subscriber) => subscriber,
            Err(error) => {
                set_last_error(&format!("talos_sub_create({resolved:?}) failed: {error}"));
                return core::ptr::null_mut();
            }
        };
    let details = subscriber.details();
    if let Some(expected) = expected_payload_size {
        if details.is_dynamic() || details.payload_size() != expected {
            set_last_error(&format!(
                "talos_sub_create_fixed({resolved:?}): expected a {expected}-byte fixed topic, \
                 found {} bytes (dynamic={})",
                details.payload_size(),
                details.is_dynamic()
            ));
            return core::ptr::null_mut();
        }
    }
    clear_last_error();
    Box::into_raw(Box::new(Sub {
        inner: Box::new(SubInner { subscriber }),
    }))
}

/// Destroys a subscription.
///
/// # Safety
///
/// `subscription` must be a handle returned by [`talos_sub_create`].
#[no_mangle]
pub unsafe extern "C" fn talos_sub_destroy(subscription: *mut Sub) {
    if !subscription.is_null() {
        // SAFETY: `subscription` was checked non-null and by contract is a pointer produced by
        // `Box::into_raw` in `talos_sub_create` that is not used again, so this `Box::from_raw`
        // is the unique reclaim of that allocation.
        unsafe { drop(Box::from_raw(subscription)) };
    }
}

/// Waits up to `timeout_ms` for one sample and returns it together with borrowed read-only
/// pointers into shared memory (no payload copy).
///
/// Returns [`TALOS_TIMEOUT`] when no sample arrived, leaving all out-parameters untouched.
///
/// # Safety
///
/// `subscription` must be valid; every out-pointer must be writable.
#[no_mangle]
pub unsafe extern "C" fn talos_sub_take(
    subscription: *mut Sub,
    timeout_ms: u32,
    out_sample: *mut *mut Sample,
    out_header: *mut *const MsgHeader,
    out_payload: *mut *const u8,
    out_payload_len: *mut u32,
) -> i32 {
    if subscription.is_null()
        || out_sample.is_null()
        || out_header.is_null()
        || out_payload.is_null()
        || out_payload_len.is_null()
    {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: `subscription` was checked non-null and by contract points to a live `Sub`
    // handle that outlives this call.
    let subscription = unsafe { &*subscription };
    let raw = match subscription
        .inner
        .subscriber
        .take_timeout(timeout_ms as u64)
    {
        Ok(Some(raw)) => raw,
        Ok(None) => return TALOS_TIMEOUT,
        Err(error) => {
            set_last_error(&format!("talos_sub_take failed: {error}"));
            return map_error(&error);
        }
    };
    let mut sample = Box::new(Sample {
        inner: Box::new(SampleInner::Received(raw)),
    });
    let header = sample.inner.bytes().as_ptr().cast::<MsgHeader>();
    let payload = sample.inner.payload_base() as *const u8;
    let payload_len = sample.inner.payload_len() as u32;
    // SAFETY: every out-pointer was checked non-null and is writable per this function's
    // contract; `header` and `payload` borrow the chunk owned by `sample`, which is moved
    // here and outlives the returned pointers until the sample is released.
    unsafe {
        *out_sample = Box::into_raw(sample);
        *out_header = header;
        *out_payload = payload;
        *out_payload_len = payload_len;
    }
    TALOS_OK
}

/// Event-driven receive: `0` polls once, [`TALOS_WAIT_FOREVER`] blocks, any other value
/// waits up to that many milliseconds without the 1 ms polling floor of [`talos_sub_take`].
///
/// On success `out_sample` owns the received chunk; read it with [`talos_sample_header`],
/// [`talos_sample_meta`] and [`talos_sample_payload`], then release it with
/// [`talos_sample_release`].
///
/// # Safety
///
/// `subscription` must be valid and `out_sample` writable.
#[no_mangle]
pub unsafe extern "C" fn talos_sub_take_timeout(
    subscription: *mut Sub,
    timeout_ms: u64,
    out_sample: *mut *mut Sample,
) -> i32 {
    if subscription.is_null() || out_sample.is_null() {
        return TALOS_INVALID_ARGUMENT;
    }
    // SAFETY: `subscription` was checked non-null and by contract points to a live `Sub`
    // handle that outlives this call.
    let subscription = unsafe { &*subscription };
    let raw = match subscription.inner.subscriber.take_timeout(timeout_ms) {
        Ok(Some(raw)) => raw,
        Ok(None) => return TALOS_TIMEOUT,
        Err(error) => {
            set_last_error(&format!("talos_sub_take_timeout failed: {error}"));
            return map_error(&error);
        }
    };
    let sample = Box::new(Sample {
        inner: Box::new(SampleInner::Received(raw)),
    });
    // SAFETY: `out_sample` was checked non-null and is writable for one pointer.
    unsafe {
        *out_sample = Box::into_raw(sample);
    }
    TALOS_OK
}

/// Returns a static human-readable description of an error code.
#[no_mangle]
pub extern "C" fn talos_strerror(code: i32) -> *const c_char {
    let message: &'static CStr = match code {
        TALOS_OK => c"ok",
        TALOS_INVALID_ARGUMENT => c"invalid argument",
        TALOS_NOT_FOUND => c"not found",
        TALOS_NO_MEMORY => c"no memory",
        TALOS_TIMEOUT => c"timeout",
        TALOS_UNSUPPORTED => c"unsupported",
        TALOS_BUSY => c"busy",
        TALOS_INTERNAL => c"internal error",
        _ => c"unknown error",
    };
    message.as_ptr()
}

/// Returns the human-readable reason of the last failing call on this thread.
///
/// The pointer stays valid until the next failing call on the same thread and is never
/// `NULL`; an empty string means "no error recorded".
#[no_mangle]
pub extern "C" fn talos_last_error() -> *const c_char {
    LAST_ERROR.with(|slot| slot.borrow().as_ptr())
}

/// Computes the FNV-1a 64-bit hash of a type name, matching `TALOS_MSG_*_TYPE_HASH`.
///
/// Returns `0` when `name` is `NULL` or not valid UTF-8.
///
/// # Safety
///
/// `name` must be `NULL` or a NUL-terminated string.
#[no_mangle]
pub unsafe extern "C" fn talos_fnv1a64(name: *const c_char) -> u64 {
    // SAFETY: this function's contract requires `name` to be NULL or NUL-terminated.
    match unsafe { c_str(name) } {
        Ok(name) => talos_abi::type_hash(name),
        Err(_) => 0,
    }
}

/// Returns the ABI contract version so C callers can verify the library.
#[no_mangle]
pub extern "C" fn talos_abi_version() -> u16 {
    talos_abi::ABI_VERSION
}

/// Returns the 64-byte [`MsgHeader`] size.
#[no_mangle]
pub extern "C" fn talos_msg_header_size() -> usize {
    core::mem::size_of::<MsgHeader>()
}
