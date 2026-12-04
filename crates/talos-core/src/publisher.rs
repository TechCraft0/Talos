//! Zero-copy publishing.

use core::fmt::Debug;
use core::mem::MaybeUninit;

use iceoryx2::port::notifier::Notifier;
use iceoryx2::port::publisher::Publisher as IoxPublisher;
use iceoryx2::prelude::ZeroCopySend;
use iceoryx2::sample_mut::SampleMut;
use iceoryx2::sample_mut_uninit::SampleMutUninit;
use iceoryx2::service::ipc::Service;

use crate::error::{Error, Result};

/// Publishing endpoint of a topic.
pub struct Publisher<T>
where
    T: ZeroCopySend + Debug + 'static,
{
    publisher: IoxPublisher<Service, T, ()>,
    notifier: Notifier<Service>,
    topic: String,
}

impl<T> Publisher<T>
where
    T: ZeroCopySend + Debug + 'static,
{
    pub(crate) fn new(
        publisher: IoxPublisher<Service, T, ()>,
        notifier: Notifier<Service>,
        topic: String,
    ) -> Self {
        Self {
            publisher,
            notifier,
            topic,
        }
    }

    pub fn topic(&self) -> &str {
        &self.topic
    }

    /// Loans shared memory for one sample without initializing it. Fill it in place and
    /// call `send()`; nothing is copied unless `write_payload()` is used.
    pub fn loan_uninit(&self) -> Result<UninitSample<'_, T>> {
        let sample = self.publisher.loan_uninit().map_err(|e| Error::Loan {
            topic: self.topic.clone(),
            source: e,
        })?;
        Ok(UninitSample {
            publisher: self,
            sample,
        })
    }

    fn publish(&self, sample: SampleMut<Service, T, ()>) -> Result<usize> {
        let delivered = sample.send().map_err(|e| Error::Send {
            topic: self.topic.clone(),
            source: e,
        })?;
        // The sample is already queued. Waking subscribers is best-effort: a missed
        // notification only delays delivery until the next one.
        if let Err(e) = self.notifier.notify() {
            tracing::debug!(topic = %self.topic, error = ?e, "notification failed");
        }
        Ok(delivered)
    }
}

/// A loaned, not yet initialized sample of shared memory.
pub struct UninitSample<'a, T>
where
    T: ZeroCopySend + Debug + 'static,
{
    publisher: &'a Publisher<T>,
    sample: SampleMutUninit<Service, MaybeUninit<T>, ()>,
}

impl<'a, T> UninitSample<'a, T>
where
    T: ZeroCopySend + Debug,
{
    /// Access to the uninitialized payload for writing it in place.
    pub fn payload_mut(&mut self) -> &mut MaybeUninit<T> {
        self.sample.payload_mut()
    }

    /// Copies `value` into the loaned shared memory.
    pub fn write_payload(self, value: T) -> Sample<'a, T> {
        Sample {
            publisher: self.publisher,
            sample: self.sample.write_payload(value),
        }
    }

    /// Marks the payload as initialized.
    ///
    /// # Safety
    ///
    /// The payload must have been fully initialized through [`UninitSample::payload_mut`].
    pub unsafe fn assume_init(self) -> Sample<'a, T> {
        // SAFETY: guaranteed by the caller.
        Sample {
            publisher: self.publisher,
            sample: self.sample.assume_init(),
        }
    }
}

/// An initialized loaned sample, ready to be sent.
pub struct Sample<'a, T>
where
    T: ZeroCopySend + Debug + 'static,
{
    publisher: &'a Publisher<T>,
    sample: SampleMut<Service, T, ()>,
}

impl<'a, T> Sample<'a, T>
where
    T: ZeroCopySend + Debug,
{
    pub fn payload_mut(&mut self) -> &mut T {
        self.sample.payload_mut()
    }

    /// Publishes the sample and returns the number of subscribers it was delivered to.
    pub fn send(self) -> Result<usize> {
        self.publisher.publish(self.sample)
    }
}
