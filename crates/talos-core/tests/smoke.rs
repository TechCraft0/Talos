use talos_abi::{
    type_hash, DynamicMsg, FixedMsg, MetaKind, MsgHeader, NodeState, ParamValue, TypeHash,
};
use talos_core::executor::{NodeContext, PublisherId};
use talos_core::{Executor, Node, Qos, Result};

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
struct TestFixed {
    header: MsgHeader,
    value: u64,
    reserved: [u8; 56],
}

impl TestFixed {
    fn new(value: u64) -> Self {
        Self {
            header: MsgHeader::default(),
            value,
            reserved: [0; 56],
        }
    }
}

impl TypeHash for TestFixed {
    const TYPE_NAME: &'static str = "test.TestFixed";
    const TYPE_HASH: u64 = type_hash("test.TestFixed");
}

impl FixedMsg for TestFixed {
    fn header(&self) -> &MsgHeader {
        &self.header
    }

    fn header_mut(&mut self) -> &mut MsgHeader {
        &mut self.header
    }
}

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
struct TestMeta {
    width: u32,
    height: u32,
    stride: u32,
    flags: u32,
    reserved: [u8; 48],
}

impl TypeHash for TestMeta {
    const TYPE_NAME: &'static str = "test.TestMeta";
    const TYPE_HASH: u64 = type_hash("test.TestMeta");
}

impl DynamicMsg for TestMeta {
    const META_KIND: MetaKind = MetaKind::Image;
}

#[derive(Default)]
struct TestNode {
    fixed_publisher: Option<PublisherId>,
    dynamic_publisher: Option<PublisherId>,
    bypass_publisher: Option<PublisherId>,
    fixed_received: u32,
    dynamic_received: u32,
    sequence: u64,
}

impl Node for TestNode {
    fn on_init(&mut self, context: &mut NodeContext<Self>) -> Result<()> {
        self.fixed_publisher = Some(context.advertise_fixed::<TestFixed>("fixed", Qos::Sensor)?);
        self.dynamic_publisher =
            Some(context.advertise_dynamic::<TestMeta>("dynamic", Qos::Sensor)?);
        self.bypass_publisher =
            Some(context.advertise_fixed::<TestFixed>("fixed_bypass", Qos::Sensor)?);
        let fixed_subscription =
            context.subscribe_fixed::<TestFixed, _>("fixed", Qos::Sensor, |node, message, _| {
                assert!(message.value < node.sequence);
                node.fixed_received += 1;
                Ok(())
            })?;
        context.set_bypass(fixed_subscription, self.bypass_publisher.unwrap())?;
        context.subscribe_dynamic::<TestMeta, _>(
            "dynamic",
            Qos::Sensor,
            |node, meta, payload, _| {
                assert_eq!(meta.width, 64);
                assert_eq!(payload.len(), 16);
                node.dynamic_received += 1;
                Ok(())
            },
        )?;
        Ok(())
    }

    fn on_tick(&mut self, context: &mut NodeContext<Self>) -> Result<()> {
        if let Some(id) = self.fixed_publisher {
            context.publish_fixed(id, &TestFixed::new(self.sequence))?;
        }
        if let Some(id) = self.dynamic_publisher {
            let meta = TestMeta {
                width: 64,
                height: 32,
                stride: 256,
                flags: 0,
                reserved: [0; 48],
            };
            context.publish_dynamic(id, &meta, &[7u8; 16])?;
        }
        self.sequence += 1;
        Ok(())
    }
}

#[derive(Default)]
struct Sink {
    received: u32,
}

impl Node for Sink {
    fn on_init(&mut self, context: &mut NodeContext<Self>) -> Result<()> {
        context.subscribe_fixed::<TestFixed, _>("fixed_bypass", Qos::Sensor, |node, _, _| {
            node.received += 1;
            Ok(())
        })?;
        Ok(())
    }
}

#[test]
fn fixed_dynamic_and_control_paths_work() -> Result<()> {
    let mut executor = Executor::new(TestNode::default(), "smoke-test")?;
    executor.set_tick_period(std::time::Duration::ZERO);
    for _ in 0..65 {
        executor.poll()?;
    }
    assert_eq!(executor.node().fixed_received, 64);
    assert_eq!(executor.node().dynamic_received, 64);

    let sequence_before_pause = executor.node().sequence;
    let mut pause = talos_abi::ControlCommand::new(talos_abi::ControlOp::Pause, 1);
    pause.param_id = 0;
    executor.apply_control(&pause);
    assert_eq!(executor.state(), NodeState::Paused);
    assert!(!executor.poll()?.ticked);
    assert_eq!(executor.node().sequence, sequence_before_pause);

    let mut parameter = talos_abi::ControlCommand::new(talos_abi::ControlOp::SetParam, 2);
    parameter.param_id = 42;
    parameter.value = ParamValue::from_i64(9);
    let response = executor.apply_control(&parameter);
    assert_eq!(response.error, 0);
    assert_eq!(
        executor.context().params().get(42).and_then(|v| v.as_i64()),
        Some(9)
    );

    let resume = talos_abi::ControlCommand::new(talos_abi::ControlOp::Resume, 3);
    executor.apply_control(&resume);
    assert_eq!(executor.state(), NodeState::Running);
    assert!(executor.poll()?.ticked);
    assert_eq!(executor.node().sequence, sequence_before_pause + 1);

    let bypass = talos_abi::ControlCommand::new(talos_abi::ControlOp::Bypass, 4);
    executor.apply_control(&bypass);
    let mut sink = Executor::new(Sink::default(), "smoke-sink")?;
    for _ in 0..32 {
        assert!(!executor.poll()?.ticked);
        sink.poll()?;
    }
    assert_eq!(executor.node().sequence, sequence_before_pause + 1);
    assert_eq!(sink.node().received, 1);

    executor.apply_control(&resume);
    assert!(executor.poll()?.ticked);
    assert_eq!(executor.node().sequence, sequence_before_pause + 2);
    Ok(())
}
