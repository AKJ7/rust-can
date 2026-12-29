//! Detection with the simulated library.

#[path = "../../detection.rs"]
mod detection;

#[test]
fn channels_are_found() {
    let channels = ["HSCAN"; 4];
    detection::finds("channels_are_found", "neovi", "sim_neovi", &channels);
}
