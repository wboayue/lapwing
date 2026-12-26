use assert2::check;

use super::*;

#[test]
fn clearing_leaves_a_buffer_as_fresh() {
    let buffer = test_buffer();
    for row in &mut buffer.rows {
        row.fill(1.0);
    }
    buffer.flags.fill(true);
    buffer.clear();
    check!(*buffer == ProbeBuffer::new());
}

/// Debug output leaves out the 37 KB of samples and sums.
#[test]
fn debug_prints_no_samples() {
    check!(format!("{:?}", ProbeBuffer::new()) == "ProbeBuffer { .. }");
}
