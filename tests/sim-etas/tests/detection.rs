//! Detection with the simulated library.

#[path = "../../detection.rs"]
mod detection;

#[test]
fn channels_are_found() {
    let channels = [
        "ETAS://USB/ES582.1:12345/CAN:1",
        "ETAS://USB/ES582.1:12345/CAN:2",
        "ETAS://USB/ES582.1:12345/CAN:3",
        "ETAS://USB/ES582.1:12345/CAN:4",
        "ETAS://USB/SuperCAN:3c04469d/CAN:0",
    ];
    detection::finds("channels_are_found", "etas", "sim_etas", &channels);
}
