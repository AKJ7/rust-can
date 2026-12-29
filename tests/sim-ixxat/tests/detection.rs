//! Detection with the simulated library.

#[path = "../../detection.rs"]
mod detection;

#[test]
fn channels_are_found() {
    let channels = ["0", "1", "2", "3", "0", "1", "2", "3"];
    detection::finds("channels_are_found", "ixxat", "sim_ixxat", &channels);
}
