//! Calls from the HTTP server's thread to the [`Pump`](crate::Pump) and their answers back: a
//! [`Client`] on the server's thread asks, the pump's [`CallPort`] takes the calls and answers.

use std::sync::mpsc::{self, Receiver, Sender, SyncSender};
use std::time::Duration;

#[cfg(test)]
mod tests;

/// A request from the HTTP server's thread, with where its answer goes.
#[derive(Debug)]
pub(crate) struct Call<Request, Answer> {
    pub(crate) request: Request,
    pub(crate) answer: SyncSender<Answer>,
}

/// The HTTP server's end of the channel to the pump: [`ask`](Self::ask) sends a request and
/// waits for its answer.
#[derive(Debug)]
pub(crate) struct Client<Request, Answer> {
    calls: Sender<Call<Request, Answer>>,
    wait: Duration,
}

impl<Request, Answer> Client<Request, Answer> {
    /// A client and the pump's end of its channel; [`ask`](Self::ask) waits at most `wait` for
    /// an answer, which should outlast the bridge's own timeout so the pump's answer arrives
    /// first.
    pub(crate) fn new(wait: Duration) -> (Self, Receiver<Call<Request, Answer>>) {
        let (calls, receiver) = mpsc::channel();
        (Self { calls, wait }, receiver)
    }

    /// Sends `request` to the pump and waits for its answer; `None` when the pump is gone or
    /// doesn't answer within the wait.
    pub(crate) fn ask(&self, request: Request) -> Option<Answer> {
        let (answer, answered) = mpsc::sync_channel(1);
        self.calls.send(Call { request, answer }).ok()?;
        answered.recv_timeout(self.wait).ok()
    }
}

/// The pump's end of the channel: the calls waiting, and the one being worked on.
#[derive(Debug)]
pub(crate) struct CallPort<Request, Answer> {
    calls: Receiver<Call<Request, Answer>>,
    /// Where the answer to the call in flight goes.
    waiting: Option<SyncSender<Answer>>,
}

impl<Request, Answer> CallPort<Request, Answer> {
    pub(crate) fn new(calls: Receiver<Call<Request, Answer>>) -> Self {
        Self {
            calls,
            waiting: None,
        }
    }

    /// Hands each call waiting to `start`, which returns its answer, or `None` to answer it later
    /// through [`answer`](Self::answer). Answer what is settled before taking more: only the
    /// last call left waiting gets an answer.
    pub(crate) fn take(&mut self, mut start: impl FnMut(Request) -> Option<Answer>) {
        while let Ok(call) = self.calls.try_recv() {
            match start(call.request) {
                None => self.waiting = Some(call.answer),
                // The asker may have given up: nothing to do if it has.
                Some(answer) => {
                    let _ = call.answer.try_send(answer);
                }
            }
        }
    }

    /// Answers the call in flight, if any.
    pub(crate) fn answer(&mut self, answer: Answer) {
        if let Some(waiting) = self.waiting.take() {
            // The asker may have given up: nothing to do if it has.
            let _ = waiting.try_send(answer);
        }
    }
}
