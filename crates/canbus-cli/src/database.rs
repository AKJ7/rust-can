//! The options about databases, and the values in messages.

use std::path::PathBuf;

use canbus::{Error, ErrorKind, Frame, Message, Result};
use canbus_db::{Database, Decoded, LoadOptions};

/// How to read a database.
#[derive(Debug, Clone, Default, clap::Args)]
#[command(next_help_heading = "Database")]
pub(crate) struct LoadArgs {
    /// Only use what the database has about this bus, if there are several
    #[arg(long, value_name = "NAME")]
    bus_name: Option<String>,

    /// The encoding of the database, such as gb18030. It is found out for most
    #[arg(long, value_name = "ENCODING")]
    encoding: Option<String>,

    /// Leave out what is wrong in the database, with a warning
    #[arg(long)]
    lenient: bool,

    /// Take all messages with extended identifiers for J1939
    #[arg(long)]
    j1939: bool,
}

impl LoadArgs {
    pub(crate) fn open(&self, path: &PathBuf) -> Result<Database> {
        let mut options = LoadOptions::new()
            .with_lenient(self.lenient)
            .with_j1939(self.j1939);
        if let Some(encoding) = &self.encoding {
            options = options.with_encoding(encoding);
        }
        let failed = |e: canbus_db::DbError| {
            let text = format!("{}: {e}", path.display());
            let hint = match e {
                canbus_db::DbError::Invalid(_) => " (--lenient leaves it out)",
                _ => "",
            };
            Error::new(ErrorKind::InvalidInput, text + hint).with_source(e)
        };
        let mut db = options.open(path).map_err(failed)?;
        for problem in db.warnings() {
            // Only what was left out because of `--lenient` matters to all.
            if self.lenient {
                log::warn!("{}: {problem}", path.display());
            } else {
                log::info!("{}: {problem}", path.display());
            }
        }
        if let Some(name) = &self.bus_name {
            let mut contents = db.into_contents();
            if !contents.buses.iter().any(|bus| bus.name == *name) {
                let names = contents.buses.iter().map(|bus| bus.name.as_str());
                let names: Vec<&str> = names.collect();
                let text = match &names[..] {
                    [] => "the database has no names of buses".to_owned(),
                    names => format!("the database has the buses {}", names.join(", ")),
                };
                return Err(Error::new(ErrorKind::InvalidInput, text));
            }
            contents.retain_bus(name);
            db = Database::new_lenient(contents);
        }
        Ok(db)
    }
}

/// The values in a message, unless the database doesn't have it.
pub(crate) fn decode<'a>(db: &'a Database, frame: &Frame) -> Option<Decoded<'a>> {
    db.decode(frame).ok()
}

/// The time in seconds, and the channel if there is one.
pub(crate) fn origin(msg: &Message) -> String {
    let time = format!("({:.6})", msg.timestamp.as_secs_f64());
    match &msg.channel {
        Some(channel) => format!("{time} {channel}"),
        None => time,
    }
}
