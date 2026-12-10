#![forbid(unsafe_code)]

use talos_abi::MsgHeader;
use talos_core::executor::{NodeContext, PublisherId};
use talos_core::{Executor, Node, Qos, Result};
use talos_msgs::Imu;

#[derive(Default)]
struct Minimal {
    publisher: Option<PublisherId>,
}

impl Node for Minimal {
    fn on_init(&mut self, context: &mut NodeContext<Self>) -> Result<()> {
        self.publisher = Some(context.advertise_fixed::<Imu>("imu", Qos::Sensor)?);
        context.subscribe_fixed::<Imu, _>("imu", Qos::Sensor, |_, imu, _| {
            println!("seq={} accel={:?}", imu.header.seq, imu.accel);
            Ok(())
        })?;
        Ok(())
    }

    fn on_tick(&mut self, context: &mut NodeContext<Self>) -> Result<()> {
        if let Some(id) = self.publisher {
            let imu = Imu::new(MsgHeader::default(), [1.0, 2.0, 3.0], [0.0; 3]);
            context.publish_fixed(id, &imu)?;
        }
        Ok(())
    }
}

fn main() -> Result<()> {
    Executor::new(Minimal::default(), "minimal")?.run()
}
