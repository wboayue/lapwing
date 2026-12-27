use assert2::{assert, check};
use heapless::spsc::Queue;
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};

use super::*;

fn stabilizer() -> CopterStabilizer {
    CopterStabilizer::new(CopterStabilizerConfig::default())
}

fn set(name: &str, value: f32) -> ParamRequest {
    ParamRequest::Set {
        name: ParamName::try_from(name).expect("name fits"),
        value,
    }
}

/// A server over a real stabilizer, with the commander's and publisher's queue ends.
struct Harness<'a> {
    commander: Producer<'a, ParamRequest>,
    server: ParamServer<'a>,
    publisher: Consumer<'a, ParamValue>,
    params: CopterStabilizer,
}

impl Harness<'_> {
    fn send(&mut self, request: ParamRequest) {
        self.commander
            .enqueue(request)
            .expect("request queue has room");
    }

    fn poll(&mut self) {
        self.server.poll(&mut self.params);
    }

    fn drain(&mut self) -> Vec<ParamValue> {
        core::iter::from_fn(|| self.publisher.dequeue()).collect()
    }
}

/// Runs `test` against a server applying `max_writes` per poll, whose reply queue holds
/// `REPLIES - 1` (heapless keeps one slot free).
fn with_server<const REPLIES: usize>(max_writes: usize, test: impl FnOnce(&mut Harness)) {
    let mut requests = Queue::<ParamRequest, 16>::new();
    let mut replies = Queue::<ParamValue, REPLIES>::new();
    let (commander, requests) = requests.split();
    let (replies, publisher) = replies.split();
    test(&mut Harness {
        commander,
        server: ParamServer::new(requests, replies, max_writes),
        publisher,
        params: stabilizer(),
    });
}

#[test]
fn burst_larger_than_the_write_limit_applies_over_successive_polls_in_order() {
    with_server::<16>(2, |h| {
        let sent = [0.1, 0.2, 0.3, 0.4, 0.5];
        for value in sent {
            h.send(set("STAB_RATE_RLL_P", value));
        }

        let mut echoes = Vec::new();
        for expected_writes in [2, 2, 1, 0] {
            h.poll();
            let batch = h.drain();
            check!(batch.len() == expected_writes);
            echoes.extend(batch.into_iter().map(|reply| reply.value));
        }
        check!(echoes == sent);
        check!(h.params.param("STAB_RATE_RLL_P") == Some(0.5));
    });
}

#[test]
fn listing_streams_every_param_in_index_order_as_replies_drain() {
    const ROOM: usize = 4;
    with_server::<{ ROOM + 1 }>(1, |h| {
        let count = h.params.param_count();
        h.send(ParamRequest::List);

        let mut listing = Vec::new();
        let mut polls = 0;
        loop {
            h.poll();
            let batch = h.drain();
            if batch.is_empty() {
                break;
            }
            check!(batch.len() <= ROOM);
            listing.extend(batch);
            polls += 1;
        }

        check!(polls == count.div_ceil(ROOM));
        check!(listing.len() == count);
        for (i, reply) in listing.iter().enumerate() {
            check!(usize::from(reply.index) == i);
            check!(usize::from(reply.count) == count);
            check!(Some(reply.name.as_str()) == h.params.param_name(i));
            check!(Some(reply.value) == h.params.param_at(i));
        }
    });
}

#[test]
fn writes_echo_the_value_sent_or_the_current_value() {
    let default_imax = stabilizer().param("STAB_RATE_IMAX").expect("exists");
    let default_rate_p = stabilizer().param("STAB_RATE_RLL_P").expect("exists");
    // (case, request, echoed value: None = no reply)
    let cases = [
        (
            "accepted degree param echoes the value sent",
            set("STAB_ATT_AMAX_X", 30.0),
            Some(30.0),
        ),
        (
            "rejected value echoes the current value",
            set("STAB_RATE_IMAX", -1.0),
            Some(default_imax),
        ),
        (
            "negative gain echoes the current gain",
            set("STAB_RATE_RLL_P", -1.0),
            Some(default_rate_p),
        ),
        (
            "non-finite value echoes the current value",
            set("STAB_RATE_IMAX", f32::NAN),
            Some(default_imax),
        ),
        (
            "unknown name gets no reply",
            set("NO_SUCH_PARAM", 1.0),
            None,
        ),
    ];
    for (case, request, echo) in cases {
        with_server::<4>(1, |h| {
            h.send(request);
            h.poll();
            let echoes: Vec<_> = h.drain().into_iter().map(|reply| reply.value).collect();
            check!(echoes == echo.into_iter().collect::<Vec<_>>(), "{case}");
        });
    }
}

#[test]
fn degree_echo_is_exact_where_the_read_back_is_not() {
    with_server::<4>(1, |h| {
        h.send(set("STAB_ATT_AMAX_X", 30.0));
        h.poll();

        let replies = h.drain();
        assert!(let [echo] = replies.as_slice());
        check!(echo.value == 30.0);
        check!(h.params.param("STAB_ATT_AMAX_X") != Some(30.0)); // 29.999998 after deg → rad → deg
    });
}

#[test]
fn full_reply_queue_holds_writes_back_until_it_drains() {
    with_server::<2>(4, |h| {
        // Room for one reply.
        h.send(set("STAB_RATE_RLL_P", 0.1));
        h.send(set("STAB_RATE_RLL_P", 0.2));

        h.poll();
        check!(h.params.param("STAB_RATE_RLL_P") == Some(0.1));
        h.poll(); // reply queue still full: nothing applied
        check!(h.params.param("STAB_RATE_RLL_P") == Some(0.1));

        check!(h.publisher.dequeue().map(|r| r.value) == Some(0.1));
        h.poll();
        check!(h.params.param("STAB_RATE_RLL_P") == Some(0.2));
        check!(h.publisher.dequeue().map(|r| r.value) == Some(0.2));
    });
}

#[test]
fn list_request_restarts_a_listing_in_progress() {
    with_server::<4>(1, |h| {
        // Room for three replies.
        let next_indices = |h: &mut Harness| {
            h.poll();
            h.drain().iter().map(|r| r.index).collect::<Vec<_>>()
        };

        h.send(ParamRequest::List);
        check!(next_indices(h) == [0, 1, 2]);
        check!(next_indices(h) == [3, 4, 5]);

        h.send(ParamRequest::List);
        check!(next_indices(h) == [0, 1, 2]);
    });
}

#[test]
#[should_panic(expected = "max_writes_per_poll must be > 0")]
fn zero_write_limit_is_rejected_at_construction() {
    let mut requests = Queue::<ParamRequest, 2>::new();
    let mut replies = Queue::<ParamValue, 2>::new();
    let (_, requests) = requests.split();
    let (replies, _) = replies.split();
    ParamServer::new(requests, replies, 0);
}

/// The value `name` held when the stabilizer was built: its default.
fn built(name: &str) -> f32 {
    stabilizer().param(name).expect("exists")
}

/// `(value, default)` of every reply drained.
fn values_and_defaults(replies: Vec<ParamValue>) -> Vec<(f32, Option<f32>)> {
    replies
        .into_iter()
        .map(|reply| (reply.value, reply.default))
        .collect()
}

#[test]
fn replies_carry_the_snapshot_default_whatever_the_value() {
    let gain = built("STAB_RATE_RLL_P");
    let imax = built("STAB_RATE_IMAX");
    // (case, snapshot first, request, (value, default) of the echo)
    let cases = [
        (
            "no snapshot: no default",
            false,
            set("STAB_RATE_RLL_P", 0.3),
            (0.3, None),
        ),
        (
            "an accepted set keeps the default",
            true,
            set("STAB_RATE_RLL_P", 0.3),
            (0.3, Some(gain)),
        ),
        (
            "a rejected set keeps the default",
            true,
            set("STAB_RATE_IMAX", -1.0),
            (imax, Some(imax)),
        ),
    ];
    for (case, snapshot, request, echo) in cases {
        with_server::<4>(1, |h| {
            if snapshot {
                h.server.snapshot_defaults(&h.params);
            }
            h.send(request);
            h.poll();
            check!(values_and_defaults(h.drain()) == [echo], "{case}");
        });
    }
}

#[test]
fn listing_reports_the_snapshot_default_beside_a_changed_value() {
    with_server::<4>(1, |h| {
        h.server.snapshot_defaults(&h.params);
        // A saved gain loaded over the airframe's after the snapshot.
        h.params
            .set_param("STAB_RATE_RLL_P", 0.3)
            .expect("in range");
        let index = h.params.param_index("STAB_RATE_RLL_P").expect("exists");

        h.send(ParamRequest::List);
        let mut listing = Vec::new();
        for _ in 0..h.params.param_count() {
            h.poll();
            listing.extend(h.drain());
        }

        check!(listing.len() == h.params.param_count());
        for (i, reply) in listing.iter().enumerate() {
            check!(reply.default == Some(built(h.params.param_name(i).expect("in range"))));
        }
        check!(listing[index].value == 0.3);
        check!(listing[index].default != Some(0.3));
    });
}

#[test]
fn a_second_snapshot_replaces_the_first() {
    with_server::<4>(1, |h| {
        h.server.snapshot_defaults(&h.params);
        h.params
            .set_param("STAB_RATE_RLL_P", 0.3)
            .expect("in range");
        h.server.snapshot_defaults(&h.params);

        h.send(set("STAB_RATE_RLL_P", 0.4));
        h.poll();
        check!(values_and_defaults(h.drain()) == [(0.4, Some(0.3))]);
    });
}

/// `count` params named `P0`, `P1`, ..., each holding its index.
struct ManyParams {
    names: Vec<&'static str>,
    values: Vec<f32>,
}

impl ManyParams {
    fn new(count: usize) -> Self {
        Self {
            names: (0..count)
                .map(|i| &*Box::leak(format!("P{i}").into_boxed_str()))
                .collect(),
            values: (0..count).map(|i| i as f32).collect(),
        }
    }
}

impl Params for ManyParams {
    fn param_count(&self) -> usize {
        self.names.len()
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        self.names.get(index).copied()
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        self.values.get(index).copied()
    }

    fn set_param_at(
        &mut self,
        index: usize,
        value: f32,
    ) -> Result<(), lapwing::params::ParamError> {
        *self
            .values
            .get_mut(index)
            .ok_or(lapwing::params::ParamError::Unknown)? = value;
        Ok(())
    }
}

#[test]
fn a_param_past_the_snapshot_capacity_reports_no_default() {
    let mut requests = Queue::<ParamRequest, 4>::new();
    let mut replies = Queue::<ParamValue, 4>::new();
    let (mut commander, requests) = requests.split();
    let (replies, mut publisher) = replies.split();
    let mut server = ParamServer::new(requests, replies, 4);
    let mut params = ManyParams::new(MAX_DEFAULTS + 1);
    server.snapshot_defaults(&params);

    // (index, default)
    let rows = [
        (MAX_DEFAULTS - 1, Some((MAX_DEFAULTS - 1) as f32)),
        (MAX_DEFAULTS, None),
    ];
    for (index, default) in rows {
        let name = ParamName::try_from(params.param_name(index).expect("in range")).expect("fits");
        commander
            .enqueue(ParamRequest::Set { name, value: -1.0 })
            .expect("room");
        server.poll(&mut params);
        let echo = publisher.dequeue().expect("echoed");
        check!(echo.default == default, "index {index}");
    }
}

/// A quadplane flight loop serves its guidance's, its stabilizer's, and its link failsafe's
/// params: the most of any airframe.
#[test]
fn the_largest_airframe_table_fits_the_snapshot() {
    use lapwing::commanders::FailsafeConfig;
    use lapwing::guidance::vtol::{QuadPlaneGuidance, QuadPlaneGuidanceConfig};
    use lapwing::params::ParamTable;
    use lapwing::stabilizers::vtol::{QuadPlaneStabilizer, QuadPlaneStabilizerConfig};

    let guidance = QuadPlaneGuidance::new(QuadPlaneGuidanceConfig::default());
    let stabilizer = QuadPlaneStabilizer::new(QuadPlaneStabilizerConfig::default());
    let failsafe = FailsafeConfig::PARAMS.len();
    let count = guidance.param_count() + stabilizer.param_count() + failsafe;
    check!(count <= MAX_DEFAULTS);
}
