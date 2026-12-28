//! Reading and setting an interface's bitrate through netlink.

use std::fmt::Write as _;

use socketcan::nl::{CanCtrlModes, InterfaceDetails};
use socketcan::{CanCtrlMode, CanInterface, InterfaceCanParams};

use crate::{Error, ErrorKind, Result};

/// The bitrates to run an interface at. Sample points are in tenths of a percent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Bitrates {
    pub(super) nominal: u32,
    pub(super) sample_point: Option<u32>,
    pub(super) data: Option<u32>,
    pub(super) data_sample_point: Option<u32>,
}

/// Whether two bitrates are the same but for rounding: the kernel reports what the
/// controller's clock can do.
fn close(a: u32, b: u32) -> bool {
    u64::from(a.abs_diff(b)) * 200 <= u64::from(b)
}

impl Bitrates {
    /// Whether an interface already runs at these.
    fn match_those_of(&self, can: &InterfaceCanParams) -> bool {
        let same = |timing: Option<u32>, wanted: u32| timing.is_some_and(|t| close(t, wanted));
        same(can.bit_timing.map(|t| t.bitrate), self.nominal)
            && self
                .data
                .is_none_or(|data| same(can.data_bit_timing.map(|t| t.bitrate), data))
    }

    fn params(&self) -> InterfaceCanParams {
        let timing = |bitrate, sample_point: Option<u32>| {
            let mut timing = InterfaceCanParams::default().bit_timing.unwrap_or_default();
            timing.bitrate = bitrate;
            // Zero lets the kernel choose.
            timing.sample_point = sample_point.unwrap_or(0);
            timing
        };
        let mut params = InterfaceCanParams {
            bit_timing: Some(timing(self.nominal, self.sample_point)),
            ..InterfaceCanParams::default()
        };
        if let Some(data) = self.data {
            params.data_bit_timing = Some(timing(data, self.data_sample_point));
            params.ctrl_mode = Some(CanCtrlModes::from_mode(CanCtrlMode::Fd, true));
        }
        params
    }

    /// The commands that do the same by hand.
    fn commands(&self, name: &str) -> String {
        let tenths = |point: u32| format!("0.{point:03}");
        let mut set = format!("ip link set {name} type can bitrate {}", self.nominal);
        if let Some(point) = self.sample_point {
            let _ = write!(set, " sample-point {}", tenths(point));
        }
        if let Some(data) = self.data {
            let _ = write!(set, " dbitrate {data}");
            if let Some(point) = self.data_sample_point {
                let _ = write!(set, " dsample-point {}", tenths(point));
            }
            set += " fd on";
        }
        format!("sudo ip link set {name} down && sudo {set} && sudo ip link set {name} up")
    }
}

pub(super) fn details(interface: &CanInterface, name: &str) -> Result<InterfaceDetails> {
    interface.details().map_err(|e| {
        Error::new(
            ErrorKind::Initialization,
            format!("can't read the settings of {name}: {e}"),
        )
    })
}

/// Makes the interface run at these bitrates. One that already does is left alone, as
/// changing it takes it down for every program that uses it.
pub(super) fn set(interface: &CanInterface, name: &str, wanted: &Bitrates) -> Result<()> {
    let before = details(interface, name)?;
    if before.can.state.is_none() {
        log::warn!("socketcan: {name} is virtual and has no bitrate; the one given is ignored");
        return Ok(());
    }
    if wanted.match_those_of(&before.can) {
        return Ok(());
    }
    let change = || {
        if before.is_up {
            interface.bring_down()?;
        }
        let set = interface.set_can_params(&wanted.params());
        // Also after a failure, so as to leave it as it was.
        if set.is_ok() || before.is_up {
            let up = interface.bring_up();
            return set.and(up);
        }
        set
    };
    change().map_err(|e| {
        let now = before
            .can
            .bit_timing
            .map_or("no bitrate".to_owned(), |t| format!("{} bit/s", t.bitrate));
        Error::new(
            ErrorKind::Initialization,
            format!(
                "{name} is set to {now}, and changing that failed: {e}. It needs the \
                 CAP_NET_ADMIN capability. To set it by hand: {}",
                wanted.commands(name)
            ),
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const FD: Bitrates = Bitrates {
        nominal: 500_000,
        sample_point: Some(800),
        data: Some(2_000_000),
        data_sample_point: Some(75),
    };

    #[test]
    fn matches_with_rounding() {
        let mut can = FD.params();
        assert!(FD.match_those_of(&can));
        can.data_bit_timing = None;
        assert!(!FD.match_those_of(&can));
        let classic = Bitrates {
            data: None,
            nominal: 83_333,
            ..FD
        };
        assert!(!classic.match_those_of(&can));
        can.bit_timing.as_mut().unwrap().bitrate = 83_300;
        assert!(classic.match_those_of(&can));
    }

    #[test]
    fn suggests_commands() {
        assert_eq!(
            FD.commands("can0"),
            "sudo ip link set can0 down && sudo ip link set can0 type can bitrate 500000 \
             sample-point 0.800 dbitrate 2000000 dsample-point 0.075 fd on && \
             sudo ip link set can0 up"
        );
    }
}
