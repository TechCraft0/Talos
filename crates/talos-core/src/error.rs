//! Error type of the core framework.

use iceoryx2::node::NodeCreationFailure;
use iceoryx2::port::listener::{ListenerCreateError, ListenerWaitError};
use iceoryx2::port::notifier::NotifierCreateError;
use iceoryx2::port::publisher::PublisherCreateError;
use iceoryx2::port::subscriber::SubscriberCreateError;
use iceoryx2::port::{LoanError, ReceiveError, SendError};
use iceoryx2::prelude::SemanticStringError;
use iceoryx2::service::builder::event::EventOpenOrCreateError;
use iceoryx2::service::builder::publish_subscribe::PublishSubscribeOpenOrCreateError;
use iceoryx2::service::service_name::ServiceNameError;
use iceoryx2::waitset::{WaitSetAttachmentError, WaitSetCreateError, WaitSetRunError};
use thiserror::Error;

pub type Result<T, E = Error> = core::result::Result<T, E>;

#[derive(Debug, Error)]
pub enum Error {
    #[error("invalid node name '{name}'")]
    InvalidNodeName {
        name: String,
        #[source]
        source: SemanticStringError,
    },
    #[error("invalid topic name '{topic}'")]
    InvalidTopicName {
        topic: String,
        #[source]
        source: ServiceNameError,
    },
    #[error("failed to create the iceoryx2 node")]
    NodeCreation(#[source] NodeCreationFailure),
    #[error("failed to open or create the pub/sub service for topic '{topic}'")]
    PubSubService {
        topic: String,
        #[source]
        source: PublishSubscribeOpenOrCreateError,
    },
    #[error("failed to open or create the notification service for topic '{topic}'")]
    NotificationService {
        topic: String,
        #[source]
        source: EventOpenOrCreateError,
    },
    #[error("failed to create the publisher for topic '{topic}'")]
    PublisherCreate {
        topic: String,
        #[source]
        source: PublisherCreateError,
    },
    #[error("failed to create the subscriber for topic '{topic}'")]
    SubscriberCreate {
        topic: String,
        #[source]
        source: SubscriberCreateError,
    },
    #[error("failed to create the notifier for topic '{topic}'")]
    NotifierCreate {
        topic: String,
        #[source]
        source: NotifierCreateError,
    },
    #[error("failed to create the listener for topic '{topic}'")]
    ListenerCreate {
        topic: String,
        #[source]
        source: ListenerCreateError,
    },
    #[error("failed to create the waitset")]
    WaitSetCreate(#[source] WaitSetCreateError),
    #[error("failed to attach the {what} to the waitset")]
    WaitSetAttach {
        what: &'static str,
        #[source]
        source: WaitSetAttachmentError,
    },
    #[error("waitset wait failed")]
    WaitSetRun(#[source] WaitSetRunError),
    #[error("failed to install the ctrl-c handler")]
    SignalHandler,
    #[error("failed to pin the current thread to cpu core {core_id}")]
    PinCore { core_id: usize },
    #[error("timer period must be non-zero")]
    ZeroTimerPeriod,
    #[error("failed to loan shared memory for topic '{topic}'")]
    Loan {
        topic: String,
        #[source]
        source: LoanError,
    },
    #[error("failed to send on topic '{topic}'")]
    Send {
        topic: String,
        #[source]
        source: SendError,
    },
    #[error("failed to receive on topic '{topic}'")]
    Receive {
        topic: String,
        #[source]
        source: ReceiveError,
    },
    #[error("failed to drain notifications on topic '{topic}'")]
    ListenerWait {
        topic: String,
        #[source]
        source: ListenerWaitError,
    },
}
