//! DBC files.

mod lexer;
mod read;
mod write;

pub(crate) use read::read;
pub use write::DbcText;
pub(crate) use write::write;

/// The node that stands for none.
const NOBODY: &str = "Vector__XXX";
/// The message whose signals belong to none.
const NO_MESSAGE: &str = "VECTOR__INDEPENDENT_SIG_MSG";
/// Set in the identifier of messages with an extended one.
const EXTENDED: u32 = 1 << 31;

/// The texts of `VFrameFormat`, by their numbers.
const FRAME_FORMATS: [&str; 16] = [
    "StandardCAN",
    "ExtendedCAN",
    "reserved",
    "J1939PG",
    "reserved",
    "reserved",
    "reserved",
    "reserved",
    "reserved",
    "reserved",
    "reserved",
    "reserved",
    "reserved",
    "reserved",
    "StandardCAN_FD",
    "ExtendedCAN_FD",
];

// Attributes that are fields here.
const CYCLE_TIME: &str = "GenMsgCycleTime";
const START_VALUE: &str = "GenSigStartValue";
const FRAME_FORMAT: &str = "VFrameFormat";
const SPN: &str = "SPN";
const LONG_NODE: &str = "SystemNodeLongSymbol";
const LONG_MESSAGE: &str = "SystemMessageLongSymbol";
const LONG_SIGNAL: &str = "SystemSignalLongSymbol";

/// Statements that are kept as they are, in the order in which a file has them.
const OTHER_STATEMENTS: [&str; 17] = [
    "EV_",
    "ENVVAR_DATA_",
    "EV_DATA_",
    "SGTYPE_",
    "SGTYPE_VAL_",
    "CAT_DEF_",
    "CAT_",
    "FILTER",
    "BA_DEF_SGTYPE_",
    "BA_SGTYPE_",
    "SIG_TYPE_REF_",
    "SIGTYPE_VALTYPE_",
    "BA_DEF_REL_",
    "BA_DEF_DEF_REL_",
    "BA_REL_",
    "SIG_GROUP_",
    "NS_DESC_",
];

/// Statements that are used.
const STATEMENTS: [&str; 16] = [
    "VERSION",
    "NS_",
    "BS_",
    "BU_",
    "VAL_TABLE_",
    "BO_",
    "SG_",
    "BO_TX_BU_",
    "CM_",
    "BA_DEF_",
    "BA_DEF_DEF_",
    "BA_",
    "VAL_",
    "SIG_VALTYPE_",
    "SG_MUL_VAL_",
    // Only used in relations, but a sign that a statement has ended.
    "BU_SG_REL_",
];

fn is_statement(word: &str) -> bool {
    STATEMENTS.contains(&word) || OTHER_STATEMENTS.contains(&word)
}
