//! Error frames: what a controller reports when something goes wrong on the bus.
//!
//! Drivers report errors in very different shapes (`SocketCAN` error classes, PCAN
//! status bits, Vector chip states). Every backend translates its own reports into
//! one [`ErrorFrame`], so applications handle errors the same way on any adapter.

bitflags::bitflags! {
    /// What kind of error was reported. Several classes can be set at once.
    ///
    /// The first nine flags have the same values as `SocketCAN`'s `CAN_ERR_*` classes.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    pub struct ErrorClass: u16 {
        /// A transmission timed out.
        const TX_TIMEOUT = 1 << 0;
        /// Arbitration was lost; see [`ErrorFrame::arbitration_lost_bit`].
        const LOST_ARBITRATION = 1 << 1;
        /// The controller reported a problem, such as a state change; see
        /// [`ErrorFrame::controller_state`].
        const CONTROLLER = 1 << 2;
        /// A protocol violation; see [`ErrorFrame::protocol_violation`].
        const PROTOCOL = 1 << 3;
        /// The transceiver reported a problem (wiring, short circuit).
        const TRANSCEIVER = 1 << 4;
        /// A transmitted frame was not acknowledged by any node.
        const NO_ACK = 1 << 5;
        /// The controller went bus-off.
        const BUS_OFF = 1 << 6;
        /// A bus error.
        const BUS_ERROR = 1 << 7;
        /// The controller restarted after bus-off.
        const RESTARTED = 1 << 8;
        /// Frames were lost because a receive buffer was full.
        const RX_OVERFLOW = 1 << 10;
        /// Frames were lost because a transmit buffer was full.
        const TX_OVERFLOW = 1 << 11;
    }
}

/// The fault confinement state of a CAN controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ControllerState {
    /// Error active: normal operation.
    Active,
    /// An error counter reached the warning level (96).
    Warning,
    /// Error passive: an error counter exceeded 127.
    Passive,
    /// Bus-off: the transmit error counter exceeded 255.
    BusOff,
}

/// The kind of protocol violation behind an error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ProtocolViolation {
    /// A bit error: the monitored bit differed from the one sent.
    Bit,
    /// A recessive bit was sent but a dominant one was read.
    Bit0,
    /// A dominant bit was sent but a recessive one was read.
    Bit1,
    /// A stuff error: six equal bits in a row.
    Stuff,
    /// A form error: a fixed-form field held an illegal bit.
    Form,
    /// The CRC did not match.
    Crc,
    /// An acknowledgement error.
    Ack,
    /// An overload condition.
    Overload,
    /// The driver reported a protocol violation without saying which.
    Unspecified,
}

/// An error reported by the controller, as a structured value.
///
/// Fields the driver did not report are `None`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub struct ErrorFrame {
    /// What happened.
    pub class: ErrorClass,
    /// The controller's state, when it changed or the driver reported it.
    pub controller_state: Option<ControllerState>,
    /// The protocol violation, when [`ErrorClass::PROTOCOL`] is set.
    pub protocol_violation: Option<ProtocolViolation>,
    /// The transmit error counter.
    pub tx_error_count: Option<u8>,
    /// The receive error counter.
    pub rx_error_count: Option<u8>,
    /// The bit at which arbitration was lost, when [`ErrorClass::LOST_ARBITRATION`] is set.
    pub arbitration_lost_bit: Option<u8>,
}

impl ErrorFrame {
    /// An error frame of the given class, with nothing else known.
    pub const fn new(class: ErrorClass) -> Self {
        Self {
            class,
            controller_state: None,
            protocol_violation: None,
            tx_error_count: None,
            rx_error_count: None,
            arbitration_lost_bit: None,
        }
    }

    /// With the controller's state.
    #[must_use]
    pub const fn with_controller_state(mut self, state: ControllerState) -> Self {
        self.controller_state = Some(state);
        self
    }

    /// With the protocol violation.
    #[must_use]
    pub const fn with_protocol_violation(mut self, violation: ProtocolViolation) -> Self {
        self.protocol_violation = Some(violation);
        self
    }

    /// With the transmit and receive error counters.
    #[must_use]
    pub const fn with_error_counts(mut self, tx: u8, rx: u8) -> Self {
        self.tx_error_count = Some(tx);
        self.rx_error_count = Some(rx);
        self
    }

    /// With the bit at which arbitration was lost.
    #[must_use]
    pub const fn with_arbitration_lost_bit(mut self, bit: u8) -> Self {
        self.arbitration_lost_bit = Some(bit);
        self
    }
}
