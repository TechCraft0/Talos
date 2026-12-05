//! [`Node`]: the container for publishers, subscribers and timers plus the event loop.

use core::fmt::Debug;
use core::time::Duration;

use iceoryx2::node::{Node as IoxNode, NodeBuilder};
use iceoryx2::port::listener::Listener;
use iceoryx2::port::notifier::Notifier;
use iceoryx2::port::subscriber::Subscriber;
use iceoryx2::prelude::NodeName;
use iceoryx2::prelude::*;
use iceoryx2::service::builder::event::{EventOpenError, EventOpenOrCreateError};
use iceoryx2::service::builder::publish_subscribe::{
    PublishSubscribeOpenError, PublishSubscribeOpenOrCreateError,
};
use iceoryx2::service::ipc;
use iceoryx2::service::service_name::ServiceName;
use iceoryx2::waitset::{WaitSet, WaitSetAttachmentId, WaitSetBuilder, WaitSetGuard};
use std::boxed::Box;
use std::string::String;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::OnceLock;
use std::vec::Vec;

use crate::error::{Error, Result};
use crate::publisher::Publisher;
use crate::qos::Qos;

/// Upper bound on how long `spin()` sleeps before re-checking the shutdown flag.
const SHUTDOWN_POLL: Duration = Duration::from_millis(100);
/// Each topic gets a companion event service on which publishers wake subscribers.
const NOTIFY_PREFIX: &str = "talos-notify/";
/// Default iceoryx2 allows only two publishers per service; Talos supports a small fleet
/// of writer nodes on topics such as `/cmd/vel`.
const MAX_PUBLISHERS: usize = 8;
/// Room for one subscriber per algorithm node plus diagnostics such as `talos hz`.
const MAX_SUBSCRIBERS: usize = 8;
/// Several processes calling `open_or_create` for the same topic at the same time can hit
/// iceoryx2's 1 s internal creation timeout while the service is being created/removed
/// repeatedly (`SystemInFlux`, `DoesNotExist`, `IsMarkedForDestruction`). Retry those
/// transient states with a short exponential backoff before surfacing the error.
const OPEN_OR_CREATE_ATTEMPTS: usize = 5;
const OPEN_OR_CREATE_BACKOFF: Duration = Duration::from_millis(50);
const OPEN_OR_CREATE_MAX_BACKOFF: Duration = Duration::from_millis(400);

static SHUTDOWN_REQUESTED: AtomicBool = AtomicBool::new(false);
static SIGNAL_HANDLER: OnceLock<core::result::Result<(), ctrlc::Error>> = OnceLock::new();

/// Returns true once `SIGINT` or `SIGTERM` has been received by a `spin()` of this process.
pub fn shutdown_requested() -> bool {
    SHUTDOWN_REQUESTED.load(Ordering::Relaxed)
}

/// A named participant that owns subscribers and timers and runs the event loop.
///
/// Publishers are handed out and owned by the caller. The iceoryx2 node is dropped last,
/// after every port it created.
pub struct Node {
    subscriptions: Vec<Box<dyn Subscription>>,
    timers: Vec<Box<dyn Timer>>,
    node: IoxNode<ipc::Service>,
}

impl Node {
    pub fn new(name: &str) -> Result<Self> {
        let node_name = NodeName::new(name).map_err(|e| Error::InvalidNodeName {
            name: name.to_owned(),
            source: e,
        })?;
        // `ctrlc` owns SIGINT/SIGTERM handling so that iceoryx2 never registers a
        // competing handler.
        let node = NodeBuilder::new()
            .name(&node_name)
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<ipc::Service>()
            .map_err(Error::NodeCreation)?;
        tracing::debug!(node = %node_name, "node created");
        Ok(Self {
            subscriptions: Vec::new(),
            timers: Vec::new(),
            node,
        })
    }

    /// Pins the calling thread to the cpu core with the given id.
    pub fn pin_core(self, core_id: usize) -> Result<Self> {
        let core = core_affinity::get_core_ids()
            .and_then(|ids| ids.into_iter().find(|c| c.id == core_id))
            .ok_or(Error::PinCore { core_id })?;
        if !core_affinity::set_for_current(core) {
            return Err(Error::PinCore { core_id });
        }
        tracing::debug!(core_id, "thread pinned to cpu core");
        Ok(self)
    }

    pub fn create_publisher<T>(&self, topic: &str, qos: Qos) -> Result<Publisher<T>>
    where
        T: ZeroCopySend + Debug + 'static,
    {
        let service_name = service_name_for(topic)?;
        let service = retry_transient(
            || {
                self.node
                    .service_builder(&service_name)
                    .publish_subscribe::<T>()
                    .max_publishers(MAX_PUBLISHERS)
                    .max_subscribers(MAX_SUBSCRIBERS)
                    .subscriber_max_buffer_size(qos.queue_depth())
                    .enable_safe_overflow(qos.overwrites_oldest())
                    .open_or_create()
            },
            is_transient_pub_sub,
        )
        .map_err(|e| Error::PubSubService {
            topic: topic.to_owned(),
            source: e,
        })?;
        // Never let a slow subscriber stall the publisher thread.
        let publisher = service
            .publisher_builder()
            .backpressure_strategy(BackpressureStrategy::DiscardData)
            .create()
            .map_err(|e| Error::PublisherCreate {
                topic: topic.to_owned(),
                source: e,
            })?;
        let notifier = self.create_notifier(topic)?;
        Ok(Publisher::new(publisher, notifier, topic.to_owned()))
    }

    fn create_notifier(&self, topic: &str) -> Result<Notifier<ipc::Service>> {
        let name = notification_service_name(topic)?;
        let event = retry_transient(
            || self.node.service_builder(&name).event().open_or_create(),
            is_transient_event,
        )
        .map_err(|e| Error::NotificationService {
            topic: topic.to_owned(),
            source: e,
        })?;
        event
            .notifier_builder()
            .create()
            .map_err(|e| Error::NotifierCreate {
                topic: topic.to_owned(),
                source: e,
            })
    }

    /// Subscribes to `topic`; `callback` runs inside `spin()`/`spin_once()` with a reference
    /// to the sample in shared memory.
    pub fn create_subscriber<T, F>(&mut self, topic: &str, qos: Qos, callback: F) -> Result<()>
    where
        T: ZeroCopySend + Debug + 'static,
        F: FnMut(&T) + 'static,
    {
        let service_name = service_name_for(topic)?;
        let service = retry_transient(
            || {
                self.node
                    .service_builder(&service_name)
                    .publish_subscribe::<T>()
                    .max_publishers(MAX_PUBLISHERS)
                    .max_subscribers(MAX_SUBSCRIBERS)
                    .subscriber_max_buffer_size(qos.queue_depth())
                    .enable_safe_overflow(qos.overwrites_oldest())
                    .open_or_create()
            },
            is_transient_pub_sub,
        )
        .map_err(|e| Error::PubSubService {
            topic: topic.to_owned(),
            source: e,
        })?;
        let subscriber = service
            .subscriber_builder()
            .buffer_size(qos.queue_depth())
            .create()
            .map_err(|e| Error::SubscriberCreate {
                topic: topic.to_owned(),
                source: e,
            })?;
        let event_name = notification_service_name(topic)?;
        let event_service = retry_transient(
            || {
                self.node
                    .service_builder(&event_name)
                    .event()
                    .open_or_create()
            },
            is_transient_event,
        )
        .map_err(|e| Error::NotificationService {
            topic: topic.to_owned(),
            source: e,
        })?;
        let listener =
            event_service
                .listener_builder()
                .create()
                .map_err(|e| Error::ListenerCreate {
                    topic: topic.to_owned(),
                    source: e,
                })?;
        // Used to re-arm the event when more samples are already queued, so that a slow
        // callback cannot monopolize the waitset by draining an endless stream.
        let notifier =
            event_service
                .notifier_builder()
                .create()
                .map_err(|e| Error::NotifierCreate {
                    topic: topic.to_owned(),
                    source: e,
                })?;
        self.subscriptions.push(Box::new(SubscriptionImpl {
            subscriber,
            listener,
            notifier,
            callback,
            topic: topic.to_owned(),
        }));
        Ok(())
    }

    /// Calls `callback` every `period` from inside `spin()`/`spin_once()`.
    pub fn create_timer<F>(&mut self, period: Duration, callback: F) -> Result<()>
    where
        F: FnMut() + 'static,
    {
        if period.is_zero() {
            return Err(Error::ZeroTimerPeriod);
        }
        self.timers.push(Box::new(TimerImpl { period, callback }));
        Ok(())
    }

    /// Blocks and processes events until `SIGINT` or `SIGTERM` arrives, then drops every
    /// attachment before returning.
    pub fn spin(mut self) -> Result<()> {
        match SIGNAL_HANDLER.get_or_init(|| {
            ctrlc::set_handler(|| SHUTDOWN_REQUESTED.store(true, Ordering::Relaxed))
        }) {
            Ok(()) => {}
            Err(_) => return Err(Error::SignalHandler),
        }
        tracing::debug!("spin started");
        let result = self.drive(|attached| {
            while !shutdown_requested() {
                attached.wait_once(SHUTDOWN_POLL)?;
            }
            Ok(())
        });
        tracing::debug!("spin stopped");
        result
    }

    /// Processes one batch of events, waiting at most `timeout`. Returns early once all
    /// pending events are handled; returns `Ok(())` after `timeout` when nothing arrives.
    pub fn spin_once(&mut self, timeout: Duration) -> Result<()> {
        self.drive(|attached| attached.wait_once(timeout))
    }

    /// Creates the waitset, attaches every subscription and timer, and runs `f` while all
    /// attachments are alive. Attachments are detached before the waitset is dropped.
    fn drive<R>(&mut self, f: impl FnOnce(&mut Attached<'_>) -> Result<R>) -> Result<R> {
        let waitset = WaitSetBuilder::new()
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<ipc::Service>()
            .map_err(Error::WaitSetCreate)?;
        let mut items = Vec::with_capacity(self.subscriptions.len() + self.timers.len());
        for s in &mut self.subscriptions {
            items.push(s.attach(&waitset)?);
        }
        for t in &mut self.timers {
            items.push(t.attach(&waitset)?);
        }
        let mut attached = Attached {
            waitset: &waitset,
            items,
        };
        f(&mut attached)
    }
}

/// Everything attached to the waitset for the duration of one `drive()` scope.
struct Attached<'w> {
    waitset: &'w WaitSet<ipc::Service>,
    items: Vec<Box<dyn Attachment + 'w>>,
}

impl Attached<'_> {
    fn wait_once(&mut self, timeout: Duration) -> Result<()> {
        if self.items.is_empty() {
            std::thread::sleep(timeout);
            return Ok(());
        }
        let mut failure: Option<Error> = None;
        let on_event = |event: WaitSetAttachmentId<ipc::Service>| {
            for item in &mut self.items {
                if item.id() == &event {
                    if let Err(e) = item.handle() {
                        failure = Some(e);
                        return CallbackProgression::Stop;
                    }
                    break;
                }
            }
            CallbackProgression::Continue
        };
        self.waitset
            .wait_and_process_once_with_timeout(on_event, timeout)
            .map_err(Error::WaitSetRun)?;
        match failure {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }
}

trait Attachment {
    fn id(&self) -> &WaitSetAttachmentId<ipc::Service>;
    fn handle(&mut self) -> Result<()>;
}

trait Subscription {
    fn attach<'w>(
        &'w mut self,
        waitset: &'w WaitSet<ipc::Service>,
    ) -> Result<Box<dyn Attachment + 'w>>;
}

struct SubscriptionImpl<T, F>
where
    T: ZeroCopySend + Debug + 'static,
{
    subscriber: Subscriber<ipc::Service, T, ()>,
    listener: Listener<ipc::Service>,
    notifier: Notifier<ipc::Service>,
    callback: F,
    topic: String,
}

impl<T, F> Subscription for SubscriptionImpl<T, F>
where
    T: ZeroCopySend + Debug + 'static,
    F: FnMut(&T) + 'static,
{
    fn attach<'w>(
        &'w mut self,
        waitset: &'w WaitSet<ipc::Service>,
    ) -> Result<Box<dyn Attachment + 'w>> {
        let guard =
            waitset
                .attach_notification(&self.listener)
                .map_err(|e| Error::WaitSetAttach {
                    what: "listener",
                    source: e,
                })?;
        Ok(Box::new(SubAttachment {
            id: WaitSetAttachmentId::from_guard(&guard),
            subscriber: &mut self.subscriber,
            listener: &self.listener,
            notifier: &self.notifier,
            callback: &mut self.callback,
            topic: self.topic.as_str(),
            _guard: guard,
        }))
    }
}

struct SubAttachment<'w, T, F>
where
    T: ZeroCopySend + Debug + 'static,
    F: 'static,
{
    id: WaitSetAttachmentId<ipc::Service>,
    subscriber: &'w mut Subscriber<ipc::Service, T, ()>,
    listener: &'w Listener<ipc::Service>,
    notifier: &'w Notifier<ipc::Service>,
    callback: &'w mut F,
    topic: &'w str,
    _guard: WaitSetGuard<'w, 'w, ipc::Service>,
}

impl<T, F> Attachment for SubAttachment<'_, T, F>
where
    T: ZeroCopySend + Debug + 'static,
    F: FnMut(&T) + 'static,
{
    fn id(&self) -> &WaitSetAttachmentId<ipc::Service> {
        &self.id
    }

    fn handle(&mut self) -> Result<()> {
        // Drain the notification first so that a sample arriving afterwards wakes the
        // waitset again instead of being consumed silently.
        self.listener
            .try_wait(|_| {})
            .map_err(|e| Error::ListenerWait {
                topic: self.topic.to_owned(),
                source: e,
            })?;
        let received = self.subscriber.receive().map_err(|e| Error::Receive {
            topic: self.topic.to_owned(),
            source: e,
        })?;
        let Some(sample) = received else {
            return Ok(());
        };
        (self.callback)(sample.payload());
        drop(sample);

        // Handle one sample per wake-up. If the callback was slower than the publisher,
        // more samples are already queued; re-arm the notification so the waitset comes
        // back to this subscription instead of sleeping. This keeps one slow callback from
        // starving every other attachment (and from delaying shutdown checks forever).
        match self.subscriber.has_samples() {
            Ok(true) => {
                if let Err(e) = self.notifier.notify() {
                    tracing::debug!(
                        topic = self.topic,
                        error = ?e,
                        "failed to re-arm subscription notification"
                    );
                }
            }
            Ok(false) => {}
            Err(e) => {
                tracing::debug!(
                    topic = self.topic,
                    error = ?e,
                    "failed to check for pending samples"
                );
            }
        }
        Ok(())
    }
}

trait Timer {
    fn attach<'w>(
        &'w mut self,
        waitset: &'w WaitSet<ipc::Service>,
    ) -> Result<Box<dyn Attachment + 'w>>;
}

struct TimerImpl<F> {
    period: Duration,
    callback: F,
}

impl<F: FnMut()> Timer for TimerImpl<F> {
    fn attach<'w>(
        &'w mut self,
        waitset: &'w WaitSet<ipc::Service>,
    ) -> Result<Box<dyn Attachment + 'w>> {
        let guard = waitset
            .attach_interval(self.period)
            .map_err(|e| Error::WaitSetAttach {
                what: "timer",
                source: e,
            })?;
        Ok(Box::new(TimerAttachment {
            id: WaitSetAttachmentId::from_guard(&guard),
            callback: &mut self.callback,
            _guard: guard,
        }))
    }
}

struct TimerAttachment<'w, F> {
    id: WaitSetAttachmentId<ipc::Service>,
    callback: &'w mut F,
    _guard: WaitSetGuard<'w, 'static, ipc::Service>,
}

impl<F: FnMut()> Attachment for TimerAttachment<'_, F> {
    fn id(&self) -> &WaitSetAttachmentId<ipc::Service> {
        &self.id
    }

    fn handle(&mut self) -> Result<()> {
        (self.callback)();
        Ok(())
    }
}

fn service_name_for(topic: &str) -> Result<ServiceName> {
    let name = topic.strip_prefix('/').unwrap_or(topic);
    ServiceName::new(name).map_err(|e| Error::InvalidTopicName {
        topic: topic.to_owned(),
        source: e,
    })
}

fn notification_service_name(topic: &str) -> Result<ServiceName> {
    let name = topic.strip_prefix('/').unwrap_or(topic);
    ServiceName::new(&format!("{NOTIFY_PREFIX}{name}")).map_err(|e| Error::InvalidTopicName {
        topic: topic.to_owned(),
        source: e,
    })
}

/// Retries `open_or_create` while it reports a transient creation race, with a short
/// exponential backoff. Non-transient errors (permissions, type mismatch, ...) are returned
/// immediately so misconfiguration is not hidden behind a delay.
fn retry_transient<T, E>(
    mut open: impl FnMut() -> core::result::Result<T, E>,
    is_transient: impl Fn(&E) -> bool,
) -> core::result::Result<T, E>
where
    E: core::fmt::Debug,
{
    let mut delay = OPEN_OR_CREATE_BACKOFF;
    for attempt in 1..=OPEN_OR_CREATE_ATTEMPTS {
        match open() {
            Ok(value) => return Ok(value),
            Err(error) => {
                if attempt == OPEN_OR_CREATE_ATTEMPTS || !is_transient(&error) {
                    return Err(error);
                }
                tracing::debug!(
                    attempt,
                    ?error,
                    "retrying transient service open_or_create failure"
                );
                std::thread::sleep(delay);
                delay = (delay * 2).min(OPEN_OR_CREATE_MAX_BACKOFF);
            }
        }
    }
    unreachable!("the retry loop always returns")
}

fn is_transient_pub_sub(error: &PublishSubscribeOpenOrCreateError) -> bool {
    matches!(
        error,
        PublishSubscribeOpenOrCreateError::SystemInFlux
            | PublishSubscribeOpenOrCreateError::PublishSubscribeOpenError(
                PublishSubscribeOpenError::DoesNotExist
                    | PublishSubscribeOpenError::HangsInCreation
                    | PublishSubscribeOpenError::IsMarkedForDestruction,
            )
    )
}

fn is_transient_event(error: &EventOpenOrCreateError) -> bool {
    matches!(
        error,
        EventOpenOrCreateError::SystemInFlux
            | EventOpenOrCreateError::EventOpenError(
                EventOpenError::DoesNotExist
                    | EventOpenError::HangsInCreation
                    | EventOpenError::IsMarkedForDestruction,
            )
    )
}

/// Returns the payload type name of the publish-subscribe service on `topic`, if one is
/// currently advertised.
///
/// Diagnostics use this to auto-detect whether a topic carries `Image640x480` vs
/// `Image2448x2048` or `PointCloud24k` vs `PointCloud64k` without creating a service
/// with the wrong payload type. Returns `None` when the topic does not exist or the name is
/// invalid.
pub fn payload_type_name(topic: &str) -> Option<String> {
    let name = topic.strip_prefix('/').unwrap_or(topic);
    let service_name = ServiceName::new(name).ok()?;
    let details = ipc::Service::details(
        &service_name,
        Config::global_config(),
        MessagingPattern::PublishSubscribe,
    )
    .ok()??;
    Some(
        details
            .static_details
            .publish_subscribe()
            .message_type_details()
            .payload
            .type_name()
            .to_string(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retry_transient_retries_then_succeeds() {
        let mut attempts = 0;
        let result: core::result::Result<u32, PublishSubscribeOpenOrCreateError> = retry_transient(
            || {
                attempts += 1;
                if attempts < 3 {
                    Err(PublishSubscribeOpenOrCreateError::SystemInFlux)
                } else {
                    Ok(42)
                }
            },
            is_transient_pub_sub,
        );

        assert_eq!(result.expect("third attempt succeeds"), 42);
        assert_eq!(attempts, 3);
    }

    #[test]
    fn retry_transient_does_not_retry_permanent_errors() {
        let mut attempts = 0;
        let result: core::result::Result<(), PublishSubscribeOpenOrCreateError> = retry_transient(
            || {
                attempts += 1;
                Err(
                    PublishSubscribeOpenOrCreateError::PublishSubscribeOpenError(
                        PublishSubscribeOpenError::IncompatibleTypes,
                    ),
                )
            },
            is_transient_pub_sub,
        );

        assert!(result.is_err());
        assert_eq!(attempts, 1);
    }
}
