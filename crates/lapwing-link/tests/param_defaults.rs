//! The flight controller's stack reports the defaults `FcPoller::snapshot_defaults` copied,
//! beside values changed after it: what a ground station resets to.

use std::time::Duration;

use assert2::check;
use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::mixers::TableMixer;
use lapwing::params::Params;
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing::testing::{ConstantCommander, NullVehicle};
use lapwing::{Command, FlightLoop};
use lapwing_link::fc::FcLink;
use lapwing_link::loopback::Loopback;
use lapwing_link::{Downlink, MAX_FRAME_LEN, ParamRequest, RecvMessage, SendMessage, Uplink};

const GAIN: &str = "STAB_RATE_RLL_P";
const DT: Duration = Duration::from_millis(4);

#[test]
fn a_listing_reports_the_snapshot_beside_a_value_changed_after_it() {
    let loopback = Loopback::<64>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut link = FcLink::<32, 16>::new();
    let (mut poller, publisher) = link.wire(rx, tx);
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::default()),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        publisher,
    );
    poller.snapshot_defaults(&flight_loop);
    let airframe = flight_loop.param(GAIN).expect("a stabilizer param");
    let saved = airframe * 2.0;
    flight_loop.set_param(GAIN, saved).expect("in range");
    flight_loop.prime();

    let mut buf = [0u8; MAX_FRAME_LEN];
    companion
        .send_message(&Uplink::Param(ParamRequest::List), &mut buf)
        .expect("the loopback has room");
    let mut reported = None;
    for _ in 0..flight_loop.param_count() {
        poller
            .poll(&mut flight_loop)
            .expect("the loopback can't fail");
        flight_loop.step(DT);
        while let Some(msg) = companion
            .recv_message::<Downlink>(&mut buf)
            .expect("valid frames")
        {
            if let Downlink::Param(param) = msg
                && param.name == GAIN
            {
                reported = Some((param.value, param.default));
            }
        }
    }

    check!(reported == Some((saved, Some(airframe))));
}
