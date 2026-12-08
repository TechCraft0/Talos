use talos_abi::{ControlCommand, ControlOp, ParamValue};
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
