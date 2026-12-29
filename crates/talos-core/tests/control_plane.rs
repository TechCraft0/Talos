use talos_abi::{ControlCommand, ControlOp, NodeState, ParamValue};
use talos_core::context::Context;
use talos_core::control::ControlClient;
use talos_core::{Executor, Node, Result};

#[derive(Default)]
struct Empty;

impl Node for Empty {}

#[test]
fn control_request_response_round_trip() -> Result<()> {
    let mut executor = Executor::new(Empty, "ctl-node")?;
    executor.set_telemetry_enabled(false);
    let client_context = Context::create("ctl-client")?;
    let mut client = ControlClient::create(client_context.node(), "ctl-node")?;

    let mut command = ControlCommand::new(ControlOp::SetParam, 42);
    command.param_id = 9;
    command.value = ParamValue::from_i64(5);
    client.send_async(command)?;

    let mut response = None;
    for _ in 0..1_000 {
        let _ = executor.poll()?;
        if let Some(received) = client.try_receive()? {
            response = Some(received);
            break;
        }
        std::thread::yield_now();
    }

    let response = response.expect("control response");
    assert_eq!(response.request_id, 42);
    assert_eq!(response.value.as_i64(), Some(5));
    assert_eq!(
        executor.context().params().get(9).and_then(|v| v.as_i64()),
        Some(5)
    );
    Ok(())
}

#[derive(Default)]
struct HookLog {
    params: Vec<(u32, Option<i64>)>,
    states: Vec<(NodeState, NodeState)>,
}

impl Node for HookLog {
    fn on_param_update(&mut self, id: u32, value: ParamValue) {
        self.params.push((id, value.as_i64()));
    }

    fn on_state_change(&mut self, from: NodeState, to: NodeState) {
        self.states.push((from, to));
    }
}

#[test]
fn queued_commands_notify_all_hooks_in_one_poll() -> Result<()> {
    let name = "ctl-hook-node";
    let mut executor = Executor::new(HookLog::default(), name)?;
    executor.set_telemetry_enabled(false);
    executor.node_mut().states.clear();
    let context = Context::create("ctl-hook-client")?;
    let mut clients: Vec<_> = (0..4)
        .map(|_| ControlClient::create(context.node(), name))
        .collect::<Result<_>>()?;
    let mut set = ControlCommand::new(ControlOp::SetParam, 1);
    set.param_id = 9;
    set.value = ParamValue::from_i64(5);
    let mut clear = ControlCommand::new(ControlOp::ClearParam, 2);
    clear.param_id = 10;
    clear.value = ParamValue::from_i64(99);
    let pause = ControlCommand::new(ControlOp::Pause, 3);
    let bypass = ControlCommand::new(ControlOp::Bypass, 4);

    for (client, command) in clients.iter_mut().zip([set, clear, pause, bypass]) {
        client.send_async(command)?;
    }
    executor.poll()?;

    for (client, id) in clients.iter_mut().zip(1..=4) {
        assert_eq!(
            client
                .try_receive()?
                .expect("response from the same poll")
                .request_id,
            id
        );
    }
    let mut params = executor.node().params.clone();
    params.sort_unstable_by_key(|&(id, _)| id);
    assert_eq!(params, [(9, Some(5)), (10, None)]);
    let states = &executor.node().states;
    assert_eq!(states.len(), 2);
    assert_eq!(states[0].0, NodeState::Running);
    assert_eq!(states[0].1, states[1].0);
    assert_eq!(states[1].1, executor.state());
    assert!(
        states.contains(&(NodeState::Running, NodeState::Paused))
            || states.contains(&(NodeState::Running, NodeState::Bypass))
    );
    assert_ne!(states[0].1, states[1].1);
    Ok(())
}
