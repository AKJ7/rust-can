//! The numbers of the protocol that have names.

use std::fmt;

/// A number with names for some of its values.
macro_rules! codes {
    ($(#[$doc:meta])* $name:ident { $($(#[$vdoc:meta])* $value:ident = $number:literal, $text:literal;)* }) => {
        $(#[$doc])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(pub u8);

        impl $name {
            $($(#[$vdoc])* pub const $value: Self = Self($number);)*
        }

        impl fmt::Display for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                match self.0 {
                    $($number => f.write_str($text),)*
                    other => write!(f, "code 0x{other:02X}"),
                }
            }
        }
    };
}

codes! {
    /// The version of the protocol, which each message starts with.
    Version {
        /// ISO/DIS 13400-2:2010.
        V2010 = 0x01, "ISO/DIS 13400-2:2010";
        /// ISO 13400-2:2012, which most vehicles speak.
        V2012 = 0x02, "ISO 13400-2:2012";
        /// ISO 13400-2:2019.
        V2019 = 0x03, "ISO 13400-2:2019";
        /// ISO 13400-2:2019 with its first amendment.
        V2019_AMD1 = 0x04, "ISO 13400-2:2019/Amd 1";
        /// Any, for the request that looks for vehicles.
        ANY = 0xFF, "any version";
    }
}

codes! {
    /// Why a whole message was refused.
    NackCode {
        /// The version and its inverse don't fit, or the version is not known.
        INCORRECT_PATTERN = 0x00, "incorrect pattern";
        /// The type of the message is not known.
        UNKNOWN_TYPE = 0x01, "unknown payload type";
        /// It is longer than the other side can take.
        TOO_LARGE = 0x02, "message too large";
        /// There is no memory for it at the moment.
        OUT_OF_MEMORY = 0x03, "out of memory";
        /// Its length doesn't fit its type.
        INVALID_LENGTH = 0x04, "invalid payload length";
    }
}

codes! {
    /// What a tester wants to do.
    ActivationType {
        /// The usual.
        DEFAULT = 0x00, "default";
        /// Diagnostics that the law demands.
        WWH_OBD = 0x01, "WWH-OBD";
        /// The manufacturer's own security.
        CENTRAL_SECURITY = 0xE0, "central security";
    }
}

codes! {
    /// What came of a routing activation.
    ActivationCode {
        /// The tester's address is not a tester's.
        UNKNOWN_SOURCE = 0x00, "unknown source address";
        /// There are too many testers.
        ALL_SOCKETS_ACTIVE = 0x01, "all sockets are in use";
        /// This connection was activated for another address.
        SOURCE_DIFFERS = 0x02, "the connection belongs to another source address";
        /// Another connection was activated for this address.
        SOURCE_IN_USE = 0x03, "the source address is active on another connection";
        /// The tester must authenticate itself first.
        MISSING_AUTHENTICATION = 0x04, "missing authentication";
        /// Somebody at the vehicle said no.
        REJECTED = 0x05, "rejected confirmation";
        /// There is no such type of activation.
        UNSUPPORTED_TYPE = 0x06, "unsupported activation type";
        /// Only with TLS.
        TLS_REQUIRED = 0x07, "a TLS connection is required";
        /// It worked.
        ACTIVATED = 0x10, "activated";
        /// It will work once somebody at the vehicle has confirmed it.
        CONFIRMATION_REQUIRED = 0x11, "confirmation required";
    }
}

codes! {
    /// Why a diagnostic message didn't get to its control unit.
    DiagnosticNackCode {
        /// The connection wasn't activated for this source.
        INVALID_SOURCE = 0x02, "invalid source address";
        /// There is no such control unit.
        UNKNOWN_TARGET = 0x03, "unknown target address";
        /// The control unit can't take a message of this length.
        TOO_LARGE = 0x04, "diagnostic message too large";
        /// There is no memory for it at the moment.
        OUT_OF_MEMORY = 0x05, "out of memory";
        /// The control unit doesn't answer.
        UNREACHABLE = 0x06, "target unreachable";
        /// There is no such network.
        UNKNOWN_NETWORK = 0x07, "unknown network";
        /// The transport protocol on the other network failed.
        TRANSPORT_ERROR = 0x08, "transport protocol error";
    }
}

codes! {
    /// Whether the vehicle is ready for diagnostics.
    PowerMode {
        /// Some control units can't be reached.
        NOT_READY = 0x00, "not ready";
        /// All can be.
        READY = 0x01, "ready";
        /// The vehicle doesn't say.
        NOT_SUPPORTED = 0x02, "not supported";
    }
}

codes! {
    /// What kind of thing speaks DoIP.
    NodeType {
        /// It passes messages on to other control units.
        GATEWAY = 0x00, "gateway";
        /// Only a control unit of its own.
        NODE = 0x01, "node";
    }
}
