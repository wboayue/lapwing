use assert2::check;

use super::*;

#[test]
fn holds_each_blocker_apart_from_the_others() {
    for blocker in ArmBlocker::ALL {
        let blockers: ArmBlockers = [blocker].into_iter().collect();
        check!(!blockers.is_empty(), "{blocker:?}");
        for other in ArmBlocker::ALL {
            check!(
                blockers.contains(other) == (other == blocker),
                "{blocker:?} {other:?}"
            );
        }
        check!(blockers.iter().collect::<Vec<_>>() == [blocker]);
    }
}

#[test]
fn lists_blockers_in_order_once_each() {
    let blockers: ArmBlockers = [
        ArmBlocker::EstimatorHorizontal,
        ArmBlocker::EstimatorTilt,
        ArmBlocker::EstimatorHorizontal,
    ]
    .into_iter()
    .collect();
    check!(
        blockers.iter().collect::<Vec<_>>()
            == [ArmBlocker::EstimatorTilt, ArmBlocker::EstimatorHorizontal]
    );
}

#[test]
fn an_empty_set_blocks_nothing() {
    let blockers = ArmBlockers::default();
    check!(blockers.is_empty());
    check!(blockers.iter().next().is_none());
    check!(ArmBlocker::ALL.iter().all(|b| !blockers.contains(*b)));
}
