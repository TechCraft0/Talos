use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use talos_abi::{
    type_hash, ControlCommand, ControlOp, DynamicMsg, FixedMsg, MetaKind, MsgHeader, NodeState,
    ParamValue, TypeHash,
};
use talos_core::executor::{NodeContext, PublisherId};
use talos_core::{Executor, Node, Qos, Result};

struct CountingAllocator;

static TRACKING: AtomicBool = AtomicBool::new(false);
static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if TRACKING.load(Ordering::Relaxed) {
            ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        }
        System.alloc(layout)
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        System.dealloc(pointer, layout)
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        if TRACKING.load(Ordering::Relaxed) {
            ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        }
        System.alloc_zeroed(layout)
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        if TRACKING.load(Ordering::Relaxed) {
            ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        }
        System.realloc(pointer, layout, new_size)
    }
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
struct TestFixed {
    header: MsgHeader,
    value: u64,
    reserved: [u8; 56],
}

impl TypeHash for TestFixed {
    const TYPE_NAME: &'static str = "zero.TestFixed";
    const TYPE_HASH: u64 = type_hash("zero.TestFixed");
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
    const TYPE_NAME: &'static str = "zero.TestMeta";
    const TYPE_HASH: u64 = type_hash("zero.TestMeta");
}

impl DynamicMsg for TestMeta {
    const META_KIND: MetaKind = MetaKind::Image;
}

#[derive(Default)]
struct CountingNode {
    fixed_publisher: Option<PublisherId>,
    dynamic_publisher: Option<PublisherId>,
    bypass_publisher: Option<PublisherId>,
    fixed_received: u64,
    dynamic_received: u64,
    sequence: u64,
}

impl Node for CountingNode {
    fn on_init(&mut self, context: &mut NodeContext<Self>) -> Result<()> {
        self.fixed_publisher =
            Some(context.advertise_fixed::<TestFixed>("zero/fixed", Qos::Sensor)?);
        self.dynamic_publisher =
            Some(context.advertise_dynamic::<TestMeta>("zero/dynamic", Qos::Sensor)?);
        self.bypass_publisher =
            Some(context.advertise_fixed::<TestFixed>("zero/bypass", Qos::Sensor)?);
        let subscription = context.subscribe_fixed::<TestFixed, _>(
            "zero/fixed",
            Qos::Sensor,
            |node, _message, _ports| {
                node.fixed_received += 1;
                Ok(())
            },
        )?;
        context.subscribe_dynamic::<TestMeta, _>(
            "zero/dynamic",
            Qos::Sensor,
            |node, _meta, _payload, _ports| {
                node.dynamic_received += 1;
                Ok(())
            },
        )?;
        context.set_bypass(subscription, self.bypass_publisher.unwrap())?;
        Ok(())
    }

    fn on_tick(&mut self, context: &mut NodeContext<Self>) -> Result<()> {
        if let Some(id) = self.fixed_publisher {
            let message = TestFixed {
                header: MsgHeader::default(),
                value: self.sequence,
                reserved: [0; 56],
            };
            context.publish_fixed(id, &message)?;
        }
        if let Some(id) = self.dynamic_publisher {
            let meta = TestMeta {
                width: 64,
                height: 32,
                stride: 256,
                flags: 0,
                reserved: [0; 48],
            };
            context.publish_dynamic(id, &meta, &[3u8; 64])?;
        }
        self.sequence += 1;
        Ok(())
    }
}

fn set_state(executor: &mut Executor<CountingNode>, operation: ControlOp, request_id: u64) {
    let mut command = ControlCommand::new(operation, request_id);
    command.param_id = 7;
    command.value = ParamValue::from_i64(request_id as i64);
    let _ = executor.apply_control(&command);
}

#[test]
fn running_path_has_no_talos_allocations_for_ten_thousand_frames() -> Result<()> {
    let mut executor = Executor::new(CountingNode::default(), "zero-alloc-test")?;
    executor.set_tick_period(std::time::Duration::ZERO);
    executor.set_telemetry_enabled(false);

    // Warm up every lazy code path (logging, shared-memory setup, queue capacity, ...).
    for _ in 0..512 {
        executor.poll()?;
    }
    assert_eq!(executor.state(), NodeState::Running);

    let ticks_before = executor.node().sequence;
    ALLOCATIONS.store(0, Ordering::SeqCst);
    TRACKING.store(true, Ordering::SeqCst);

    for frame in 0..10_000u64 {
        let _ = executor.poll()?;

        if frame % 2_000 == 0 {
            set_state(&mut executor, ControlOp::SetParam, frame + 1);
        }
        if frame % 2_500 == 1_000 {
            set_state(&mut executor, ControlOp::Pause, frame + 2);
        }
        if frame % 2_500 == 1_500 {
            set_state(&mut executor, ControlOp::Resume, frame + 3);
        }
        if frame % 2_500 == 2_000 {
            // Exercise both transitions without publishing in between, so no bypass
            // forwarding (and therefore no extra transport loan) is triggered here.
            set_state(&mut executor, ControlOp::Bypass, frame + 4);
            set_state(&mut executor, ControlOp::Resume, frame + 5);
        }
    }

    TRACKING.store(false, Ordering::SeqCst);
    let allocations = ALLOCATIONS.load(Ordering::SeqCst);
    let ticks = executor.node().sequence - ticks_before;
    // iceoryx2 0.10 allocates one `Rc` chunk handle per `loan_uninit`/`loan_slice_uninit`.
    // This test isolates Talos code: every remaining allocation must be exactly one such
    // handle per published sample (fixed + dynamic per tick).
    let transport_handles = ticks * 2;
    assert_eq!(
        allocations, transport_handles as usize,
        "unexpected Talos-side allocation: {allocations} total, {transport_handles} iceoryx2 chunk handles"
    );
    assert!(executor.node().fixed_received > 0);
    assert!(executor.node().dynamic_received > 0);
    Ok(())
}
