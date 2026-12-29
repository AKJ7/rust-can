//! Detection with the simulated library.

#[path = "../../detection.rs"]
mod detection;

#[test]
fn channels_are_found() {
    let channels = ["CAN1", "CAN2", "CAN3", "CAN4"];
    detection::finds("channels_are_found", "nixnet", "sim_nixnet", &channels);
}
