//! [`Emergency`]: how a device tells that something is wrong.

/// Codes that CiA 301 defines. Device profiles have more.
pub mod error_code {
    /// The error is gone.
    pub const NO_ERROR: u16 = 0x0000;
    /// Something is wrong.
    pub const GENERIC: u16 = 0x1000;
    /// The current.
    pub const CURRENT: u16 = 0x2000;
    /// The voltage.
    pub const VOLTAGE: u16 = 0x3000;
    /// The temperature.
    pub const TEMPERATURE: u16 = 0x4000;
    /// The hardware.
    pub const HARDWARE: u16 = 0x5000;
    /// The software.
    pub const SOFTWARE: u16 = 0x6000;
    /// An additional module.
    pub const MODULES: u16 = 0x7000;
    /// Messages were lost.
    pub const CAN_OVERRUN: u16 = 0x8110;
    /// The CAN controller is error passive.
    pub const CAN_PASSIVE: u16 = 0x8120;
    /// A heartbeat or the master's guarding is missing.
    pub const HEARTBEAT: u16 = 0x8130;
    /// The CAN controller was off the bus.
    pub const BUS_OFF_RECOVERED: u16 = 0x8140;
    /// A PDO was too short.
    pub const PDO_LENGTH: u16 = 0x8210;
    /// A PDO was longer than its mapping.
    pub const PDO_LENGTH_EXCEEDED: u16 = 0x8220;
    /// A PDO didn't come in time.
    pub const RPDO_TIMEOUT: u16 = 0x8250;
    /// From outside the device.
    pub const EXTERNAL: u16 = 0x9000;
    /// Specific to the device.
    pub const DEVICE_SPECIFIC: u16 = 0xFF00;
}

/// The content of an emergency message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Emergency {
    /// What is wrong, as in [`error_code`]. 0 means that an error is gone.
    pub code: u16,
    /// Which kinds of errors are left, as in object 1001.
    pub register: u8,
    /// Whatever the manufacturer puts there.
    pub data: [u8; 5],
}

impl Emergency {
    pub(crate) fn from_bytes(data: &[u8]) -> Option<Self> {
        let &[a, b, register, ref data @ ..] = data else {
            return None;
        };
        Some(Self {
            code: u16::from_le_bytes([a, b]),
            register,
            data: data.try_into().ok()?,
        })
    }

    pub(crate) fn to_bytes(self) -> [u8; 8] {
        let mut bytes = [0; 8];
        bytes[..2].copy_from_slice(&self.code.to_le_bytes());
        bytes[2] = self.register;
        bytes[3..].copy_from_slice(&self.data);
        bytes
    }
}
