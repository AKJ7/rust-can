//! Detection with the simulated library.

#[path = "../../detection.rs"]
mod detection;

#[test]
fn channels_are_found() {
    let channels = ["0:0", "0:1", "1:0", "1:1", "2:0", "2:1"];
    detection::finds("channels_are_found", "toomoss", "sim_toomoss", &channels);
}
