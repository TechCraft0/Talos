//! Quality-of-service profiles.

/// Delivery contract of a topic. It is fixed when the service is created.
///
/// In both profiles the publisher never blocks on a slow subscriber.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Qos {
    /// Latest-only delivery for high-rate sensor data. The subscriber queue holds a single
    /// sample and older ones are overwritten, so a slow consumer always receives the newest
    /// sample instead of a backlog.
    Sensor,
    /// Queued delivery for control commands. The subscriber queue holds up to 16 samples and
    /// nothing is overwritten, so a consumer that keeps up receives every sample in order.
    /// A consumer that falls more than 16 samples behind misses the newer samples for itself.
    Reliable,
}

impl Qos {
    /// Number of samples a subscriber can hold in its queue.
    pub const fn queue_depth(self) -> usize {
        match self {
            Self::Sensor => 1,
            Self::Reliable => 16,
        }
    }

    /// Whether a full subscriber queue overwrites its oldest sample.
    pub const fn overwrites_oldest(self) -> bool {
        match self {
            Self::Sensor => true,
            Self::Reliable => false,
        }
    }
}
