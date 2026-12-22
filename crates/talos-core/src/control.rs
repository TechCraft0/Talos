//! Implicit control plane: `/<node>/ctl` request-response plus 1 Hz telemetry.

use core::fmt;
use std::time::{Duration, Instant};

use iceoryx2::port::listener::Listener;
use iceoryx2::port::notifier::Notifier;
use iceoryx2::prelude::*;
use iceoryx2::service::ipc;

use talos_abi::{
    type_hash, ControlCommand, ControlOp, ErrorCode, FixedMsg, MsgHeader, NodeState, ParamValue,
    TypeHash,
};

use crate::error::{Error, Result};
use crate::transport::{self, service_attributes, service_name, Publisher, Wire};
use crate::wiring::ParamTable;

/// Telemetry heartbeat published at 1 Hz on `/_talos/telemetry`.
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct Telemetry {
    /// Talos message header.
    pub header: MsgHeader,
    /// Stable hash of the node name.
    pub node_id: u64,
    /// Operating-system process id.
    pub pid: u32,
    /// Current lifecycle state.
    pub state: NodeState,
    /// Reserved alignment padding.
    pub reserved0: [u8; 3],
    /// Executor loop count.
    pub loop_count: u64,
    /// Duration of the last loop iteration in nanoseconds.
    pub last_cycle_ns: u64,
    /// P50 loop duration in nanoseconds.
    pub p50_cycle_ns: u64,
    /// P99 loop duration in nanoseconds.
    pub p99_cycle_ns: u64,
    /// Reserved for future telemetry fields.
    pub reserved: [u8; 16],
}

impl Telemetry {
    /// Creates a zeroed telemetry sample.
    pub fn new() -> Self {
        Self {
            header: MsgHeader::default(),
            node_id: 0,
            pid: 0,
            state: NodeState::Initializing,
            reserved0: [0; 3],
            loop_count: 0,
            last_cycle_ns: 0,
            p50_cycle_ns: 0,
            p99_cycle_ns: 0,
            reserved: [0; 16],
        }
    }
}

impl Default for Telemetry {
    fn default() -> Self {
        Self::new()
    }
}

impl TypeHash for Telemetry {
    const TYPE_NAME: &'static str = "talos.core.Telemetry";
    const TYPE_HASH: u64 = type_hash("talos.core.Telemetry");
}

impl FixedMsg for Telemetry {
    fn header(&self) -> &MsgHeader {
        &self.header
    }

    fn header_mut(&mut self) -> &mut MsgHeader {
        &mut self.header
    }
}

/// Response returned by `/<node>/ctl`.
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct ControlResponse {
    /// Talos control magic.
    pub magic: u32,
    /// ABI version.
    pub version: u16,
    /// Resulting lifecycle state.
    pub state: NodeState,
    /// Reserved alignment byte.
    pub reserved0: u8,
    /// [`ErrorCode`] as an `i32`.
    pub error: i32,
    /// Reserved.
    pub reserved1: [u8; 4],
    /// Echo of `ControlCommand::request_id`.
    pub request_id: u64,
    /// Echo of the updated parameter value, if any.
    pub value: ParamValue,
    /// Reserved for future fields.
    pub reserved: [u8; 32],
}

impl TypeHash for ControlResponse {
    const TYPE_NAME: &'static str = "talos.core.ControlResponse";
    const TYPE_HASH: u64 = type_hash("talos.core.ControlResponse");
}

impl ControlResponse {
    /// Builds a successful response.
    pub fn success(request_id: u64, state: NodeState) -> Self {
        Self {
            magic: talos_abi::CONTROL_MAGIC,
            version: talos_abi::ABI_VERSION,
            state,
            reserved0: 0,
            error: ErrorCode::Ok as i32,
            reserved1: [0; 4],
            request_id,
            value: ParamValue::default(),
            reserved: [0; 32],
        }
    }

    /// Builds a failed response.
    pub fn failure(request_id: u64, state: NodeState, error: ErrorCode) -> Self {
        let mut response = Self::success(request_id, state);
        response.error = error as i32;
        response
    }
}

const _: () = {
    use core::mem::{align_of, offset_of, size_of};
    assert!(size_of::<Telemetry>() == 128);
    assert!(align_of::<Telemetry>() == 64);
    assert!(offset_of!(Telemetry, header) == 0);
    assert!(offset_of!(Telemetry, node_id) == 64);
    assert!(offset_of!(Telemetry, pid) == 72);
    assert!(offset_of!(Telemetry, state) == 76);
    assert!(offset_of!(Telemetry, loop_count) == 80);
    assert!(size_of::<ControlResponse>() == 128);
    assert!(align_of::<ControlResponse>() == 64);
    assert!(offset_of!(ControlResponse, request_id) == 16);
    assert!(offset_of!(ControlResponse, value) == 24);
};

fn control_topic(node_name: &str) -> String {
    format!("/_talos/ctl/{node_name}")
}

fn control_attributes() -> Result<AttributeVerifier> {
    service_attributes("talos.abi.ControlCommand", 0xC011_7401_0000_0001)
}

/// Node-side control server.
pub struct ControlServer {
    server: iceoryx2::port::server::Server<
        ipc::Service,
        Wire<ControlCommand>,
        (),
        Wire<ControlResponse>,
        (),
    >,
    listener: &'static Listener<ipc::Service>,
}

impl ControlServer {
    /// Creates the request-response service and its wake-up event service.
    pub fn create(node: &iceoryx2::node::Node<ipc::Service>, node_name: &str) -> Result<Self> {
        let topic = control_topic(node_name);
        let name = service_name(&topic)?;
        let attributes = control_attributes()?;
        let service = node
            .service_builder(&name)
            .request_response::<Wire<ControlCommand>, Wire<ControlResponse>>()
            .request_payload_alignment(Alignment::ALIGN_64)
            .response_payload_alignment(Alignment::ALIGN_64)
            .open_or_create_with_attributes(&attributes)
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let server = service
            .server_builder()
            .create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let event = node
            .service_builder(&transport::event_name(&topic)?)
            .event()
            .open_or_create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let listener = Box::leak(Box::new(
            event
                .listener_builder()
                .create()
                .map_err(|error| Error::Ipc(error.to_string()))?,
        ));
        Ok(Self { server, listener })
    }

    /// The leaked wake-up listener.
    pub fn listener(&self) -> &'static Listener<ipc::Service> {
        self.listener
    }

    /// Drains pending wake-up notifications.
    pub fn drain_notifications(&self) {
        let _ = self.listener.try_wait(|_| {});
    }

    /// Waits for a control-plane wake-up notification up to `timeout`.
    ///
    /// Returns `Ok(true)` if interrupted by a signal (`SIGINT`/`SIGTERM`), `Ok(false)`
    /// on notification or timeout.
    pub fn wait(&self, timeout: Duration) -> Result<bool> {
        match self.listener.timed_wait(|_| {}, timeout) {
            Ok(_) => Ok(false),
            Err(iceoryx2::port::listener::ListenerWaitError::InterruptSignal) => Ok(true),
            Err(error) => Err(Error::Ipc(error.to_string())),
        }
    }

    /// Handles every queued request using `handler`, sending one response per request.
    pub fn poll<F>(&self, mut handler: F) -> Result<usize>
    where
        F: FnMut(&ControlCommand) -> ControlResponse,
    {
        let mut handled = 0;
        while let Some(request) = self
            .server
            .receive()
            .map_err(|error| Error::Ipc(error.to_string()))?
        {
            let command = request.payload().0;
            let response = handler(&command);
            let sample = request
                .loan_uninit()
                .map_err(|error| Error::Ipc(error.to_string()))?;
            sample
                .write_payload(Wire(response))
                .send()
                .map_err(|error| Error::Ipc(error.to_string()))?;
            handled += 1;
        }
        Ok(handled)
    }
}

type PendingControlResponse = iceoryx2::pending_response::PendingResponse<
    ipc::Service,
    Wire<ControlCommand>,
    (),
    Wire<ControlResponse>,
    (),
>;

/// Client used by `talos ctl` (Phase 3) and integration tests.
pub struct ControlClient {
    client: iceoryx2::port::client::Client<
        ipc::Service,
        Wire<ControlCommand>,
        (),
        Wire<ControlResponse>,
        (),
    >,
    notifier: Notifier<ipc::Service>,
    pending: Option<PendingControlResponse>,
}

impl ControlClient {
    /// Connects to `/<node>/ctl`.
    pub fn create(node: &iceoryx2::node::Node<ipc::Service>, node_name: &str) -> Result<Self> {
        let topic = control_topic(node_name);
        let name = service_name(&topic)?;
        let attributes = control_attributes()?;
        let service = node
            .service_builder(&name)
            .request_response::<Wire<ControlCommand>, Wire<ControlResponse>>()
            .request_payload_alignment(Alignment::ALIGN_64)
            .response_payload_alignment(Alignment::ALIGN_64)
            .open_or_create_with_attributes(&attributes)
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let client = service
            .client_builder()
            .create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let event = node
            .service_builder(&transport::event_name(&topic)?)
            .event()
            .open_or_create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let notifier = event
            .notifier_builder()
            .create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        Ok(Self {
            client,
            notifier,
            pending: None,
        })
    }

    /// Sends one command without waiting for the response.
    pub fn send_async(&mut self, command: ControlCommand) -> Result<()> {
        let request = self
            .client
            .loan_uninit()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let pending = request
            .write_payload(Wire(command))
            .send()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        self.pending = Some(pending);
        self.notifier
            .notify()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        Ok(())
    }

    /// Polls for the response to [`Self::send_async`].
    pub fn try_receive(&mut self) -> Result<Option<ControlResponse>> {
        let Some(pending) = self.pending.as_mut() else {
            return Ok(None);
        };
        if let Some(response) = pending
            .receive()
            .map_err(|error| Error::Ipc(error.to_string()))?
        {
            self.pending = None;
            return Ok(Some(response.0));
        }
        Ok(None)
    }

    /// Sends one command and waits for the response.
    pub fn send(&mut self, command: ControlCommand) -> Result<ControlResponse> {
        self.send_async(command)?;
        let deadline = Instant::now() + Duration::from_millis(500);
        loop {
            if let Some(response) = self.try_receive()? {
                return Ok(response);
            }
            if Instant::now() >= deadline {
                return Err(Error::Timeout);
            }
            core::hint::spin_loop();
        }
    }
}

/// Applies one control command to the parameter table and lifecycle state.
pub fn apply_command(
    command: &ControlCommand,
    state: &mut NodeState,
    params: &mut ParamTable,
) -> ControlResponse {
    match command.op {
        ControlOp::Noop => ControlResponse::success(command.request_id, *state),
        ControlOp::Pause => {
            *state = NodeState::Paused;
            ControlResponse::success(command.request_id, *state)
        }
        ControlOp::Resume => {
            *state = NodeState::Running;
            ControlResponse::success(command.request_id, *state)
        }
        ControlOp::Bypass => {
            *state = NodeState::Bypass;
            ControlResponse::success(command.request_id, *state)
        }
        ControlOp::SetParam => {
            params.set(command.param_id, command.value);
            let mut response = ControlResponse::success(command.request_id, *state);
            response.value = command.value;
            response
        }
        ControlOp::ClearParam => {
            params.set(command.param_id, ParamValue::default());
            let mut response = ControlResponse::success(command.request_id, *state);
            response.value = ParamValue::default();
            response
        }
    }
}

impl fmt::Display for ControlResponse {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "ControlResponse {{ request_id: {}, state: {:?}, error: {} }}",
            self.request_id, self.state, self.error
        )
    }
}

/// Periodic telemetry publisher.
pub struct TelemetryPublisher {
    publisher: Publisher<Telemetry>,
    next_ns: u64,
    node_id: u64,
}

impl TelemetryPublisher {
    const PERIOD_NS: u64 = 1_000_000_000;

    /// Creates the 1 Hz telemetry port.
    pub fn create(node: &iceoryx2::node::Node<ipc::Service>, node_id: u32) -> Result<Self> {
        let publisher = Publisher::create(node, "/_talos/telemetry", crate::Qos::State, node_id)?;
        Ok(Self {
            publisher,
            next_ns: 0,
            node_id: node_id as u64,
        })
    }

    /// Publishes at most once per second.
    pub fn maybe_publish(
        &mut self,
        state: NodeState,
        loop_count: u64,
        last_cycle_ns: u64,
        p50_cycle_ns: u64,
        p99_cycle_ns: u64,
    ) -> Result<bool> {
        let now = transport::monotonic_ns();
        if now < self.next_ns {
            return Ok(false);
        }
        self.next_ns = now + Self::PERIOD_NS;
        let mut telemetry = Telemetry::new();
        telemetry.node_id = self.node_id;
        telemetry.pid = std::process::id();
        telemetry.state = state;
        telemetry.loop_count = loop_count;
        telemetry.last_cycle_ns = last_cycle_ns;
        telemetry.p50_cycle_ns = p50_cycle_ns;
        telemetry.p99_cycle_ns = p99_cycle_ns;
        self.publisher.send(&telemetry)?;
        Ok(true)
    }
}
