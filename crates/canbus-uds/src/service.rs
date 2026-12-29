//! The numbers of UDS and their names: services, refusals, sessions and others.

use core::fmt;

/// Defines a number with names for some of its values. All others are allowed too.
macro_rules! numbers {
    ($(#[$meta:meta])* $name:ident, $unknown:literal, {
        $($(#[$doc:meta])* $value:literal $constant:ident $text:literal,)*
    }) => {
        $(#[$meta])*
        #[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(pub u8);

        impl $name {
            $(
                #[doc = concat!("`", stringify!($value), "`: ", $text, ".")]
                $(#[$doc])*
                pub const $constant: Self = Self($value);
            )*

            /// What it is called, if this crate knows it.
            pub const fn name(self) -> Option<&'static str> {
                match self.0 {
                    $($value => Some($text),)*
                    _ => None,
                }
            }
        }

        impl fmt::Display for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                match self.name() {
                    Some(name) => f.write_str(name),
                    None => write!(f, concat!($unknown, " {:#04X}"), self.0),
                }
            }
        }

        impl fmt::Debug for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                write!(f, concat!(stringify!($name), "({:#04X}"), self.0)?;
                if let Some(name) = self.name() {
                    write!(f, ", {name}")?;
                }
                f.write_str(")")
            }
        }

        impl From<u8> for $name {
            fn from(value: u8) -> Self {
                Self(value)
            }
        }
    };
}

numbers! {
    /// A service, by the first byte of its request.
    Service, "service", {
        0x10 SESSION_CONTROL "DiagnosticSessionControl",
        0x11 ECU_RESET "ECUReset",
        0x14 CLEAR_DTCS "ClearDiagnosticInformation",
        0x19 READ_DTCS "ReadDTCInformation",
        0x22 READ_DATA "ReadDataByIdentifier",
        0x23 READ_MEMORY "ReadMemoryByAddress",
        0x24 READ_SCALING "ReadScalingDataByIdentifier",
        0x27 SECURITY_ACCESS "SecurityAccess",
        0x28 COMMUNICATION_CONTROL "CommunicationControl",
        0x29 AUTHENTICATION "Authentication",
        0x2A READ_PERIODIC "ReadDataByPeriodicIdentifier",
        0x2C DEFINE_DATA "DynamicallyDefineDataIdentifier",
        0x2E WRITE_DATA "WriteDataByIdentifier",
        0x2F IO_CONTROL "InputOutputControlByIdentifier",
        0x31 ROUTINE_CONTROL "RoutineControl",
        0x34 REQUEST_DOWNLOAD "RequestDownload",
        0x35 REQUEST_UPLOAD "RequestUpload",
        0x36 TRANSFER_DATA "TransferData",
        0x37 TRANSFER_EXIT "RequestTransferExit",
        0x38 FILE_TRANSFER "RequestFileTransfer",
        0x3D WRITE_MEMORY "WriteMemoryByAddress",
        0x3E TESTER_PRESENT "TesterPresent",
        0x84 SECURED_DATA "SecuredDataTransmission",
        0x85 CONTROL_DTC_SETTING "ControlDTCSetting",
        0x86 RESPONSE_ON_EVENT "ResponseOnEvent",
        0x87 LINK_CONTROL "LinkControl",
    }
}

impl Service {
    /// The first byte of its positive responses.
    pub const fn response(self) -> u8 {
        self.0 | 0x40
    }

    /// Whether its requests have a sub-function, whose highest bit asks for no positive
    /// response.
    pub const fn has_sub_function(self) -> bool {
        matches!(
            self.0,
            0x10 | 0x11 | 0x19 | 0x27 | 0x28 | 0x29 | 0x2C | 0x31 | 0x3E | 0x85 | 0x86 | 0x87
        )
    }
}

numbers! {
    /// Why a request was refused: a negative response code.
    Nrc, "code", {
        0x10 GENERAL_REJECT "generalReject",
        0x11 SERVICE_NOT_SUPPORTED "serviceNotSupported",
        0x12 SUB_FUNCTION_NOT_SUPPORTED "subFunctionNotSupported",
        0x13 WRONG_LENGTH "incorrectMessageLengthOrInvalidFormat",
        0x14 RESPONSE_TOO_LONG "responseTooLong",
        0x21 BUSY "busyRepeatRequest",
        0x22 CONDITIONS_NOT_CORRECT "conditionsNotCorrect",
        0x24 REQUEST_SEQUENCE_ERROR "requestSequenceError",
        0x25 NO_RESPONSE_FROM_SUBNET "noResponseFromSubnetComponent",
        0x26 FAILURE_PREVENTS_EXECUTION "failurePreventsExecutionOfRequestedAction",
        0x31 OUT_OF_RANGE "requestOutOfRange",
        0x33 SECURITY_ACCESS_DENIED "securityAccessDenied",
        0x34 AUTHENTICATION_REQUIRED "authenticationRequired",
        0x35 INVALID_KEY "invalidKey",
        0x36 TOO_MANY_ATTEMPTS "exceedNumberOfAttempts",
        0x37 DELAY_NOT_EXPIRED "requiredTimeDelayNotExpired",
        0x38 SECURE_DATA_REQUIRED "secureDataTransmissionRequired",
        0x39 SECURE_DATA_NOT_ALLOWED "secureDataTransmissionNotAllowed",
        0x3A SECURE_DATA_VERIFICATION_FAILED "secureDataVerificationFailed",
        0x50 CERTIFICATE_TIME_PERIOD "certificateVerificationFailed-InvalidTimePeriod",
        0x51 CERTIFICATE_SIGNATURE "certificateVerificationFailed-InvalidSignature",
        0x52 CERTIFICATE_CHAIN "certificateVerificationFailed-InvalidChainOfTrust",
        0x53 CERTIFICATE_TYPE "certificateVerificationFailed-InvalidType",
        0x54 CERTIFICATE_FORMAT "certificateVerificationFailed-InvalidFormat",
        0x55 CERTIFICATE_CONTENT "certificateVerificationFailed-InvalidContent",
        0x56 CERTIFICATE_SCOPE "certificateVerificationFailed-InvalidScope",
        0x57 CERTIFICATE_INVALID "certificateVerificationFailed-InvalidCertificate",
        0x58 OWNERSHIP_VERIFICATION_FAILED "ownershipVerificationFailed",
        0x59 CHALLENGE_CALCULATION_FAILED "challengeCalculationFailed",
        0x5A SETTING_ACCESS_RIGHTS_FAILED "settingAccessRightsFailed",
        0x5B SESSION_KEY_FAILED "sessionKeyCreation/DerivationFailed",
        0x5C CONFIGURATION_DATA_FAILED "configurationDataUsageFailed",
        0x5D DE_AUTHENTICATION_FAILED "deAuthenticationFailed",
        0x70 TRANSFER_NOT_ACCEPTED "uploadDownloadNotAccepted",
        0x71 TRANSFER_SUSPENDED "transferDataSuspended",
        0x72 PROGRAMMING_FAILURE "generalProgrammingFailure",
        0x73 WRONG_BLOCK_COUNTER "wrongBlockSequenceCounter",
        0x78 RESPONSE_PENDING "requestCorrectlyReceived-ResponsePending",
        0x7E SUB_FUNCTION_NOT_IN_SESSION "subFunctionNotSupportedInActiveSession",
        0x7F SERVICE_NOT_IN_SESSION "serviceNotSupportedInActiveSession",
    }
}

impl Nrc {
    /// Whether a control unit keeps silent instead, if the request was to all of them.
    pub const fn is_silent_when_functional(self) -> bool {
        matches!(self.0, 0x11 | 0x12 | 0x31 | 0x7E | 0x7F)
    }
}

numbers! {
    /// A diagnostic session.
    Session, "session", {
        0x01 DEFAULT "default session",
        0x02 PROGRAMMING "programming session",
        0x03 EXTENDED "extended session",
        0x04 SAFETY_SYSTEM "safety system session",
    }
}

numbers! {
    /// How to restart a control unit.
    Reset, "reset", {
        0x01 HARD "hard reset",
        0x02 KEY_OFF_ON "key off and on",
        0x03 SOFT "soft reset",
        0x04 ENABLE_RAPID_POWER_SHUTDOWN "enable rapid power shutdown",
        0x05 DISABLE_RAPID_POWER_SHUTDOWN "disable rapid power shutdown",
    }
}

numbers! {
    /// What to do with a routine.
    RoutineControl, "routine control", {
        0x01 START "start",
        0x02 STOP "stop",
        0x03 RESULTS "request results",
    }
}

numbers! {
    /// Which messages a control unit may receive and send.
    CommunicationControl, "communication control", {
        0x00 ENABLE "receive and send",
        0x01 DISABLE_SENDING "only receive",
        0x02 DISABLE_RECEIVING "only send",
        0x03 DISABLE "neither receive nor send",
        0x04 DISABLE_SENDING_OF_NODE "only receive, for a node behind it",
        0x05 ENABLE_NODE "receive and send, for a node behind it",
    }
}

numbers! {
    /// Which messages [`CommunicationControl`] is about: the kind in the lowest two bits, and
    /// the network in the highest four, where 0 is all of them.
    CommunicationType, "communication type", {
        0x01 NORMAL "normal messages",
        0x02 NETWORK_MANAGEMENT "network management",
        0x03 BOTH "normal messages and network management",
    }
}

numbers! {
    /// Who controls an input or output, or a value.
    IoControl, "input/output control", {
        0x00 RETURN_CONTROL "return control to the control unit",
        0x01 RESET_TO_DEFAULT "reset to default",
        0x02 FREEZE "freeze the current state",
        0x03 ADJUST "short term adjustment",
    }
}

numbers! {
    /// How often periodic data is sent. The control unit decides what each means.
    PeriodicRate, "rate", {
        0x01 SLOW "slow rate",
        0x02 MEDIUM "medium rate",
        0x03 FAST "fast rate",
        0x04 STOP "stop sending",
    }
}
