use std::thread;

use assert2::check;

use super::*;

#[test]
fn a_client_gets_the_pumps_answer_or_none() {
    const WAIT: Duration = Duration::from_secs(2);

    // Answered.
    let (client, calls) = Client::new(WAIT);
    let pump = thread::spawn(move || {
        let call = calls.recv().expect("a call");
        call.answer.send(call.request + 1).expect("waits");
    });
    check!(client.ask(1) == Some(2));
    pump.join().expect("pump thread");

    // The pump is gone.
    let (client, calls) = Client::<u8, u8>::new(WAIT);
    drop(calls);
    check!(client.ask(1).is_none());

    // The pump never answers within the wait.
    let (client, _calls) = Client::<u8, u8>::new(Duration::from_millis(10));
    check!(client.ask(1).is_none());
}

#[test]
fn a_port_answers_at_once_or_later_and_each_call_once() {
    let (calls, receiver) = mpsc::channel();
    let mut port = CallPort::new(receiver);
    let call = |request: u8| {
        let (answer, answered) = mpsc::sync_channel(1);
        calls.send(Call { request, answer }).expect("port listens");
        answered
    };

    let (later, at_once) = (call(1), call(2));
    port.take(|request| (request == 2).then_some("at once"));
    check!(at_once.try_recv() == Ok("at once"));
    check!(later.try_recv().is_err());

    port.answer("later");
    check!(later.try_recv() == Ok("later"));
    port.answer("nobody waits");
    check!(later.try_recv().is_err());
}
