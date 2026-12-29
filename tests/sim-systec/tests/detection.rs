//! Detection with the simulated library.

#[path = "../../detection.rs"]
mod detection;

#[test]
fn channels_are_found() {
    let channels = ["0", "1", "0", "1"];
    detection::finds("channels_are_found", "systec", "sim_systec", &channels);
}
