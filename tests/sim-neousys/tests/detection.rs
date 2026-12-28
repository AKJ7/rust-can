//! Detection with the simulated library.

#[path = "../../detection.rs"]
mod detection;

#[test]
fn channels_are_found() {
    let channels = ["0"];
    detection::finds("channels_are_found", "neousys", "sim_neousys", &channels);
}
