//! Detection with the simulated library.

#[path = "../../detection.rs"]
mod detection;

#[test]
fn channels_are_found() {
    let channels = [
        "SIM0:0", "SIM0:1", "SIM0:2", "SIM0:3", "SIM1:0", "SIM1:1", "SIM1:2", "SIM1:3",
    ];
    detection::finds("channels_are_found", "tosun", "sim_tosun", &channels);
}
