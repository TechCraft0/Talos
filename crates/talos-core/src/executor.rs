//! Single-threaded executor: `WaitSet` loop, four-state lifecycle and typed port registry.
//!
//! **HOT PATH** — the tick loop runs every frame. Keep it allocation-free
//! (`tests/zero_alloc.rs`); diagnostics belong to `talos-cli`.

use core::any::Any;
use core::fmt;
use core::mem::size_of;
use core::slice;

use iceoryx2::prelude::*;
use iceoryx2::service::ipc;
use iceoryx2::waitset::WaitSetRunResult;
use talos_abi::{DynamicMsg, FixedMsg, NodeState, ParamValue};

use crate::context::Context;
use crate::control::{self, ControlResponse, ControlServer, TelemetryPublisher};
use crate::error::{Error, Result};
use crate::transport::{DynamicPublisher, DynamicSubscriber, Publisher, Qos, Subscriber};
use crate::wiring::{ParamTable, RemapTable};

/// Opaque publisher handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PublisherId(pub usize);

/// Opaque subscription handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SubscriptionId(pub usize);

/// Publisher access exposed to subscription callbacks and `on_tick`.
pub struct Ports<'a> {
    publishers: &'a mut [Box<dyn DynPublisher>],
    params: &'a mut ParamTable,
}

impl Ports<'_> {
    /// Sends a fixed-size message through a previously advertised port.
    pub fn send_fixed<T>(&mut self, id: PublisherId, message: &T) -> Result<()>
    where
        T: FixedMsg + Copy + fmt::Debug + 'static,
    {
        let output = self
            .publishers
            .get(id.0)
            .ok_or(Error::UnknownPort(id.0))?
            .type_hash();
        let publisher = self
            .publishers
            .get_mut(id.0)
            .ok_or(Error::UnknownPort(id.0))?
            .as_any_mut()
            .downcast_mut::<Publisher<T>>()
            .ok_or(Error::TypeMismatch {
                input: T::TYPE_HASH,
                output,
            })?;
        publisher.send(message)
    }

    /// Sends a dynamic message through a previously advertised port.
    pub fn send_dynamic<M>(&mut self, id: PublisherId, metadata: &M, payload: &[u8]) -> Result<()>
    where
        M: DynamicMsg + fmt::Debug + 'static,
    {
        let output = self
            .publishers
            .get(id.0)
            .ok_or(Error::UnknownPort(id.0))?
            .type_hash();
        let publisher = self
            .publishers
            .get_mut(id.0)
            .ok_or(Error::UnknownPort(id.0))?
            .as_any_mut()
            .downcast_mut::<DynamicPublisher<M>>()
            .ok_or(Error::TypeMismatch {
                input: M::TYPE_HASH,
                output,
            })?;
        publisher.send(metadata, payload)
    }

    /// Reads a runtime parameter.
    pub fn param(&self, id: u32) -> Option<ParamValue> {
        self.params.get(id)
    }

    /// Updates a runtime parameter.
    pub fn set_param(&mut self, id: u32, value: ParamValue) -> Option<ParamValue> {
        self.params.set(id, value)
    }
}

pub(crate) trait DynPublisher {
    fn type_hash(&self) -> u64;
    fn send_raw(&mut self, raw: &[u8]) -> Result<()>;
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

impl<T: FixedMsg + Copy + fmt::Debug + 'static> DynPublisher for Publisher<T> {
    fn type_hash(&self) -> u64 {
        Publisher::type_hash(self)
    }

    fn send_raw(&mut self, raw: &[u8]) -> Result<()> {
        self.forward(raw)
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

impl<M: DynamicMsg + fmt::Debug + 'static> DynPublisher for DynamicPublisher<M> {
    fn type_hash(&self) -> u64 {
        DynamicPublisher::type_hash(self)
    }

    fn send_raw(&mut self, raw: &[u8]) -> Result<()> {
        self.forward(raw)
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

trait SubscriptionDriver<N> {
    fn type_hash(&self) -> u64;
    fn listener(&self) -> &'static iceoryx2::port::listener::Listener<ipc::Service>;
    fn set_bypass(&mut self, target: Option<usize>);
    fn poll(&mut self, node: &mut N, ports: &mut Ports<'_>, state: NodeState) -> Result<usize>;
}

struct FixedSubscription<N, T: FixedMsg + Copy + fmt::Debug + 'static, F> {
    subscriber: Subscriber<T>,
    callback: F,
    bypass: Option<usize>,
    qos: Qos,
    _node: core::marker::PhantomData<fn(&mut N)>,
}

impl<N, T, F> SubscriptionDriver<N> for FixedSubscription<N, T, F>
where
    T: FixedMsg + Copy + fmt::Debug + 'static,
    F: FnMut(&mut N, &T, &mut Ports<'_>) -> Result<()>,
{
    fn type_hash(&self) -> u64 {
        T::TYPE_HASH
    }

    fn listener(&self) -> &'static iceoryx2::port::listener::Listener<ipc::Service> {
        self.subscriber.listener()
    }

    fn set_bypass(&mut self, target: Option<usize>) {
        self.bypass = target;
    }

    fn poll(&mut self, node: &mut N, ports: &mut Ports<'_>, state: NodeState) -> Result<usize> {
        let mut handled = 0;
        if state == NodeState::Paused && self.qos != Qos::Sensor {
            return Ok(0);
        }
        self.subscriber.drain_notifications();
        while let Some(sample) = self.subscriber.receive()? {
            match state {
                NodeState::Running => {
                    (self.callback)(node, &sample.0, ports)?;
                }
                NodeState::Bypass => {
                    if let Some(target) = self.bypass {
                        // SAFETY: `sample.0` is a live `T` borrowed in place from shared memory
                        // for the duration of this callback; the cast only reinterprets its bytes
                        // and the length is exactly `size_of::<T>()`, so no OOB access is possible.
                        let raw = unsafe {
                            slice::from_raw_parts(
                                (&sample.0) as *const T as *const u8,
                                size_of::<T>(),
                            )
                        };
                        ports
                            .publishers
                            .get_mut(target)
                            .ok_or(Error::UnknownPort(target))?
                            .send_raw(raw)?;
                    }
                }
                NodeState::Paused | NodeState::Initializing => {}
            }
            handled += 1;
        }
        Ok(handled)
    }
}

struct DynamicSubscription<N, M: DynamicMsg + fmt::Debug + 'static, F> {
    subscriber: DynamicSubscriber<M>,
    callback: F,
    bypass: Option<usize>,
    qos: Qos,
    _node: core::marker::PhantomData<fn(&mut N)>,
}

impl<N, M, F> SubscriptionDriver<N> for DynamicSubscription<N, M, F>
where
    M: DynamicMsg + fmt::Debug + 'static,
    F: FnMut(&mut N, &M, &[u8], &mut Ports<'_>) -> Result<()>,
{
    fn type_hash(&self) -> u64 {
        M::TYPE_HASH
    }

    fn listener(&self) -> &'static iceoryx2::port::listener::Listener<ipc::Service> {
        self.subscriber.listener()
    }

    fn set_bypass(&mut self, target: Option<usize>) {
        self.bypass = target;
    }

    fn poll(&mut self, node: &mut N, ports: &mut Ports<'_>, state: NodeState) -> Result<usize> {
        let mut handled = 0;
        if state == NodeState::Paused && self.qos != Qos::Sensor {
            return Ok(0);
        }
        self.subscriber.drain_notifications();
        while let Some(sample) = self.subscriber.receive()? {
            let raw: &[u8] = &sample;
            match state {
                NodeState::Running => {
                    if raw.len() < talos_abi::DYNAMIC_PAYLOAD_OFFSET {
                        return Err(Error::PayloadTooLarge(raw.len()));
                    }
                    let mut metadata_bytes = [0u8; talos_abi::META_HEADER_SIZE];
                    metadata_bytes.copy_from_slice(
                        &raw[talos_abi::MSG_HEADER_SIZE..talos_abi::DYNAMIC_PAYLOAD_OFFSET],
                    );
                    let metadata = M::from_meta_bytes(&metadata_bytes);
                    (self.callback)(
                        node,
                        &metadata,
                        &raw[talos_abi::DYNAMIC_PAYLOAD_OFFSET..],
                        ports,
                    )?;
                }
                NodeState::Bypass => {
                    if let Some(target) = self.bypass {
                        ports
                            .publishers
                            .get_mut(target)
                            .ok_or(Error::UnknownPort(target))?
                            .send_raw(raw)?;
                    }
                }
                NodeState::Paused | NodeState::Initializing => {}
            }
            handled += 1;
        }
        Ok(handled)
    }
}

/// User node interface. All hooks execute on the executor thread.
pub trait Node: Sized {
    /// Cold-path initialization: register ports and callbacks.
    fn on_init(&mut self, _context: &mut NodeContext<Self>) -> Result<()> {
        Ok(())
    }

    /// Hot-path periodic callback.
    fn on_tick(&mut self, _context: &mut NodeContext<Self>) -> Result<()> {
        Ok(())
    }

    /// Called after a runtime parameter was updated.
    fn on_param_update(&mut self, _id: u32, _value: ParamValue) {}

    /// Called after a lifecycle state transition.
    fn on_state_change(&mut self, _from: NodeState, _to: NodeState) {}
}

/// Node-owned context: transports, wiring and control plane.
pub struct NodeContext<N> {
    context: Context,
    remap: RemapTable,
    params: ParamTable,
    publishers: Vec<Box<dyn DynPublisher>>,
    subscriptions: Vec<Option<Box<dyn SubscriptionDriver<N>>>>,
    control: ControlServer,
    telemetry: TelemetryPublisher,
}

impl<N: 'static> NodeContext<N> {
    /// Node name.
    pub fn name(&self) -> &str {
        self.context.name()
    }

    /// Stable 32-bit node id.
    pub fn node_id(&self) -> u32 {
        self.context.node_id()
    }

    /// Raw iceoryx2 node for advanced integrations.
    pub fn raw_node(&self) -> &iceoryx2::node::Node<ipc::Service> {
        self.context.node()
    }

    /// Runtime parameters.
    pub fn params(&self) -> &ParamTable {
        &self.params
    }

    /// Advertises a fixed-size output port.
    pub fn advertise_fixed<T>(&mut self, logical: &str, qos: Qos) -> Result<PublisherId>
    where
        T: FixedMsg + Copy + fmt::Debug + 'static,
    {
        let topic = self.remap.resolve(logical).to_owned();
        let publisher =
            Publisher::<T>::create(self.context.node(), &topic, qos, self.context.node_id())?;
        self.publishers.push(Box::new(publisher));
        Ok(PublisherId(self.publishers.len() - 1))
    }

    /// Advertises a dynamic output port.
    pub fn advertise_dynamic<M>(&mut self, logical: &str, qos: Qos) -> Result<PublisherId>
    where
        M: DynamicMsg + fmt::Debug + 'static,
    {
        let topic = self.remap.resolve(logical).to_owned();
        let publisher = DynamicPublisher::<M>::create(
            self.context.node(),
            &topic,
            qos,
            self.context.node_id(),
        )?;
        self.publishers.push(Box::new(publisher));
        Ok(PublisherId(self.publishers.len() - 1))
    }

    /// Sends a fixed-size message through an advertised publisher.
    pub fn publish_fixed<T>(&mut self, id: PublisherId, message: &T) -> Result<()>
    where
        T: FixedMsg + Copy + fmt::Debug + 'static,
    {
        let mut ports = Ports {
            publishers: &mut self.publishers,
            params: &mut self.params,
        };
        ports.send_fixed(id, message)
    }

    /// Sends a dynamic message through an advertised publisher.
    pub fn publish_dynamic<M>(
        &mut self,
        id: PublisherId,
        metadata: &M,
        payload: &[u8],
    ) -> Result<()>
    where
        M: DynamicMsg + fmt::Debug + 'static,
    {
        let mut ports = Ports {
            publishers: &mut self.publishers,
            params: &mut self.params,
        };
        ports.send_dynamic(id, metadata, payload)
    }

    /// Subscribes to a fixed-size topic.
    pub fn subscribe_fixed<T, F>(
        &mut self,
        logical: &str,
        qos: Qos,
        callback: F,
    ) -> Result<SubscriptionId>
    where
        T: FixedMsg + Copy + fmt::Debug + 'static,
        F: FnMut(&mut N, &T, &mut Ports<'_>) -> Result<()> + 'static,
    {
        let topic = self.remap.resolve(logical).to_owned();
        let subscriber = Subscriber::<T>::create(self.context.node(), &topic, qos)?;
        self.subscriptions
            .push(Some(Box::new(FixedSubscription::<N, T, F> {
                subscriber,
                callback,
                bypass: None,
                qos,
                _node: core::marker::PhantomData,
            })));
        Ok(SubscriptionId(self.subscriptions.len() - 1))
    }

    /// Subscribes to a dynamic topic.
    pub fn subscribe_dynamic<M, F>(
        &mut self,
        logical: &str,
        qos: Qos,
        callback: F,
    ) -> Result<SubscriptionId>
    where
        M: DynamicMsg + fmt::Debug + 'static,
        F: FnMut(&mut N, &M, &[u8], &mut Ports<'_>) -> Result<()> + 'static,
    {
        let topic = self.remap.resolve(logical).to_owned();
        let subscriber = DynamicSubscriber::<M>::create(self.context.node(), &topic, qos)?;
        self.subscriptions
            .push(Some(Box::new(DynamicSubscription::<N, M, F> {
                subscriber,
                callback,
                bypass: None,
                qos,
                _node: core::marker::PhantomData,
            })));
        Ok(SubscriptionId(self.subscriptions.len() - 1))
    }

    /// Enables framework-level bypass from a subscription to a publisher.
    pub fn set_bypass(
        &mut self,
        subscription: SubscriptionId,
        publisher: PublisherId,
    ) -> Result<()> {
        let input = self
            .subscriptions
            .get(subscription.0)
            .and_then(|slot| slot.as_ref())
            .ok_or(Error::UnknownPort(subscription.0))?
            .type_hash();
        let output = self
            .publishers
            .get(publisher.0)
            .ok_or(Error::UnknownPort(publisher.0))?
            .type_hash();
        if input != output {
            return Err(Error::TypeMismatch { input, output });
        }
        self.subscriptions[subscription.0]
            .as_mut()
            .ok_or(Error::UnknownPort(subscription.0))?
            .set_bypass(Some(publisher.0));
        Ok(())
    }

    /// Disables bypass for a subscription.
    pub fn clear_bypass(&mut self, subscription: SubscriptionId) -> Result<()> {
        self.subscriptions
            .get_mut(subscription.0)
            .and_then(|slot| slot.as_mut())
            .ok_or(Error::UnknownPort(subscription.0))?
            .set_bypass(None);
        Ok(())
    }
}

/// Result of one non-blocking executor poll.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Execution {
    /// Number of samples/commands handled.
    pub handled: usize,
    /// Whether the node tick callback ran.
    pub ticked: bool,
}

/// Single-threaded node executor.
pub struct Executor<N: Node + 'static> {
    node: N,
    context: NodeContext<N>,
    state: NodeState,
    tick_period: std::time::Duration,
    next_tick: std::time::Instant,
    loop_count: u64,
    last_cycle_ns: u64,
    cycle_samples: [u64; 128],
    cycle_len: usize,
    cycle_position: usize,
    telemetry_enabled: bool,
}

impl<N: Node + 'static> Executor<N> {
    /// Creates the node context, runs `on_init`, and enters `Running`.
    pub fn new(node: N, name: &str) -> Result<Self> {
        let context = Context::create(name)?;
        let control = ControlServer::create(context.node(), name)?;
        let telemetry = TelemetryPublisher::create(context.node(), context.node_id())?;
        let mut executor = Self {
            node,
            context: NodeContext {
                context,
                remap: RemapTable::from_env(),
                params: ParamTable::from_env(),
                publishers: Vec::new(),
                subscriptions: Vec::new(),
                control,
                telemetry,
            },
            state: NodeState::Initializing,
            tick_period: std::time::Duration::from_millis(1),
            next_tick: std::time::Instant::now(),
            loop_count: 0,
            last_cycle_ns: 0,
            cycle_samples: [0; 128],
            cycle_len: 0,
            cycle_position: 0,
            telemetry_enabled: true,
        };
        executor.node.on_init(&mut executor.context)?;
        let from = executor.state;
        executor.state = NodeState::Running;
        executor.node.on_state_change(from, executor.state);
        executor.next_tick = std::time::Instant::now();
        Ok(executor)
    }

    /// Current lifecycle state.
    pub fn state(&self) -> NodeState {
        self.state
    }

    /// Immutable node context.
    pub fn context(&self) -> &NodeContext<N> {
        &self.context
    }

    /// Mutable node context.
    pub fn context_mut(&mut self) -> &mut NodeContext<N> {
        &mut self.context
    }

    /// User node state.
    pub fn node(&self) -> &N {
        &self.node
    }

    /// Mutable user node state.
    pub fn node_mut(&mut self) -> &mut N {
        &mut self.node
    }

    /// Sets the `on_tick` period.
    pub fn set_tick_period(&mut self, period: std::time::Duration) {
        self.tick_period = period;
        self.next_tick = std::time::Instant::now() + period;
    }

    /// Enables or disables the 1 Hz telemetry publisher (useful for benchmarks).
    pub fn set_telemetry_enabled(&mut self, enabled: bool) {
        self.telemetry_enabled = enabled;
    }

    /// Applies a control command (used by `ControlServer` and tests).
    pub fn apply_control(&mut self, command: &talos_abi::ControlCommand) -> ControlResponse {
        let from = self.state;
        let response = control::apply_command(command, &mut self.state, &mut self.context.params);
        if matches!(
            command.op,
            talos_abi::ControlOp::SetParam | talos_abi::ControlOp::ClearParam
        ) {
            self.node.on_param_update(command.param_id, command.value);
        }
        if from != self.state {
            self.node.on_state_change(from, self.state);
        }
        response
    }

    /// Non-blocking poll: control, subscriptions and `on_tick`.
    pub fn poll(&mut self) -> Result<Execution> {
        let cycle_start = std::time::Instant::now();
        let Self {
            node,
            context,
            state,
            next_tick,
            tick_period,
            loop_count,
            last_cycle_ns,
            cycle_samples,
            cycle_len,
            cycle_position,
            telemetry_enabled,
            ..
        } = self;

        let mut handled = 0usize;
        let mut new_state = *state;
        let mut parameter_update = None;
        let control = &context.control;
        let params = &mut context.params;
        handled += control.poll(|command| {
            if matches!(
                command.op,
                talos_abi::ControlOp::SetParam | talos_abi::ControlOp::ClearParam
            ) {
                parameter_update = Some((command.param_id, command.value));
            }
            control::apply_command(command, &mut new_state, params)
        })?;
        if let Some((id, value)) = parameter_update {
            node.on_param_update(id, value);
        }
        if new_state != *state {
            let from = *state;
            *state = new_state;
            node.on_state_change(from, new_state);
        }

        {
            let NodeContext {
                subscriptions,
                publishers,
                params,
                ..
            } = context;
            let state_now = *state;
            for slot in subscriptions.iter_mut() {
                let mut driver = match slot.take() {
                    Some(driver) => driver,
                    None => continue,
                };
                let result = {
                    let mut ports = Ports { publishers, params };
                    driver.poll(node, &mut ports, state_now)
                };
                *slot = Some(driver);
                handled += result?;
            }
        }

        let now = std::time::Instant::now();
        let mut ticked = false;
        if now >= *next_tick {
            if *state == NodeState::Running {
                node.on_tick(context)?;
                ticked = true;
            }
            *next_tick = now + *tick_period;
        }

        let elapsed = cycle_start.elapsed().as_nanos() as u64;
        *last_cycle_ns = elapsed;
        cycle_samples[*cycle_position] = elapsed;
        *cycle_position = (*cycle_position + 1) % cycle_samples.len();
        *cycle_len = (*cycle_len + 1).min(cycle_samples.len());
        *loop_count = (*loop_count).wrapping_add(1);

        let (p50, p99) = percentiles(cycle_samples, *cycle_len);
        if *telemetry_enabled {
            context
                .telemetry
                .maybe_publish(*state, *loop_count, *last_cycle_ns, p50, p99)?;
        }

        Ok(Execution { handled, ticked })
    }

    /// Runs the `WaitSet` event loop until `SIGINT`/`SIGTERM`.
    pub fn run(mut self) -> Result<()> {
        let waitset = WaitSetBuilder::new()
            .create::<ipc::Service>()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let mut guards = Vec::with_capacity(self.context.subscriptions.len() + 1);
        for subscription in self.context.subscriptions.iter().flatten() {
            guards.push(
                waitset
                    .attach_notification(subscription.listener())
                    .map_err(|error| Error::Ipc(error.to_string()))?,
            );
        }
        guards.push(
            waitset
                .attach_notification(self.context.control.listener())
                .map_err(|error| Error::Ipc(error.to_string()))?,
        );
        let _tick_guard = waitset
            .attach_interval(std::time::Duration::from_millis(1))
            .map_err(|error| Error::Ipc(error.to_string()))?;

        // The attachment guards must remain alive for the duration of the loop.
        let _keep_alive = &guards;

        loop {
            let execution = self.poll()?;
            if execution.handled != 0 || execution.ticked {
                continue;
            }
            match waitset.wait_and_process_once_with_timeout(
                |_| CallbackProgression::Continue,
                std::time::Duration::from_millis(10),
            ) {
                Ok(WaitSetRunResult::AllEventsHandled) => {}
                Ok(WaitSetRunResult::Interrupt)
                | Ok(WaitSetRunResult::TerminationRequest)
                | Ok(WaitSetRunResult::StopRequest) => break,
                Err(error) => return Err(Error::Ipc(error.to_string())),
            }
        }
        Ok(())
    }
}

fn percentiles(samples: &[u64; 128], len: usize) -> (u64, u64) {
    if len == 0 {
        return (0, 0);
    }
    let mut sorted = [0u64; 128];
    sorted[..len].copy_from_slice(&samples[..len]);
    sorted[..len].sort_unstable();
    let p50 = sorted[(len - 1) * 50 / 100];
    let p99 = sorted[(len - 1) * 99 / 100];
    (p50, p99)
}
