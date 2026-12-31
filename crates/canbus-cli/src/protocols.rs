//! The option `--decode`: what messages mean in a protocol.

use std::fmt::Write as _;
use std::str::FromStr;

use canbus::decoder::Info;
use canbus::{Decoder, Decoders, Id, IdExt as _, id};
use canbus_canopen::CanOpenDecoder;
use canbus_isotp::IsoTpDecoder;
use canbus_j1939::J1939Decoder;
use canbus_uds::UdsDecoder;
use canbus_uds::gmlan::GmlanDecoder;
use canbus_uds::kw1281::Kw1281Decoder;
use canbus_uds::kwp::{KLineDecoder, KwpDecoder};
use canbus_uds::obd::ObdDecoder;
use canbus_uds::tp20::Tp20Decoder;

#[derive(Debug, Clone, Default, clap::Args)]
#[command(next_help_heading = "Protocols")]
pub(crate) struct ProtocolArgs {
    /// Show what messages mean in this protocol: isotp, uds, kwp, obd, tp20, kw1281, kline,
    /// gmlan, j1939 or canopen. Several can be given, each with the only identifiers it has:
    /// uds:7E0,7E8
    #[arg(long, value_name = "PROTOCOL[:ID,ID]")]
    decode: Vec<Protocol>,
}

impl ProtocolArgs {
    /// `None` if no protocol was given.
    pub(crate) fn decoders(&self) -> Option<Decoders> {
        let add = |decoders: Decoders, protocol: &Protocol| {
            let decoder = (protocol.decoder)();
            if protocol.ids.is_empty() {
                decoders.with(decoder)
            } else {
                decoders.with_ids(protocol.ids.iter().copied(), decoder)
            }
        };
        let decoders = self.decode.iter().fold(Decoders::new(), add);
        (!self.decode.is_empty()).then_some(decoders)
    }
}

#[derive(Debug, Clone)]
struct Protocol {
    decoder: fn() -> Box<dyn Decoder>,
    ids: Vec<Id>,
}

impl FromStr for Protocol {
    type Err = String;

    fn from_str(text: &str) -> Result<Self, String> {
        let (name, ids) = match text.split_once(':') {
            Some((name, ids)) => (
                name,
                ids.split(',').map(identifier).collect::<Result<_, _>>()?,
            ),
            None => (text, Vec::new()),
        };
        let decoder: fn() -> Box<dyn Decoder> = match name.to_ascii_lowercase().as_str() {
            "isotp" => || Box::new(IsoTpDecoder::new()),
            "uds" => || Box::new(IsoTpDecoder::new().carrying(UdsDecoder::new())),
            "kwp" => || Box::new(IsoTpDecoder::new().carrying(KwpDecoder::new())),
            "obd" => || Box::new(IsoTpDecoder::new().carrying(ObdDecoder::new())),
            "tp20" => || Box::new(Tp20Decoder::new().carrying(KwpDecoder::new())),
            "kw1281" => || Box::new(Kw1281Decoder::new()),
            "kline" => || {
                let decoder = KLineDecoder::new().carrying(KwpDecoder::new());
                Box::new(decoder.carrying(ObdDecoder::new()))
            },
            "gmlan" => || Box::new(GmlanDecoder::usual()),
            "j1939" => || Box::new(J1939Decoder::new()),
            "canopen" => || Box::new(CanOpenDecoder::new()),
            _ => {
                return Err(
                    "there are isotp, uds, kwp, obd, tp20, kw1281, kline, gmlan, j1939 and canopen"
                        .into(),
                );
            }
        };
        Ok(Self { decoder, ids })
    }
}

/// In hex, with more than three digits if it is an extended one.
fn identifier(text: &str) -> Result<Id, String> {
    let raw = u32::from_str_radix(text, 16).map_err(|_| format!("{text:?} isn't an identifier"))?;
    let id = match u16::try_from(raw) {
        Ok(raw) if text.len() <= 3 => id::standard(raw),
        _ => id::extended(raw),
    };
    id.map_err(|e| e.to_string())
}

/// The text without what could move the cursor.
pub(crate) fn text(info: &Info) -> String {
    let text = info.to_string();
    text.chars().filter(|c| !c.is_control()).collect()
}

pub(crate) fn hex(data: &[u8]) -> String {
    let mut text = String::with_capacity(2 * data.len());
    for byte in data {
        // Writing to a string can't fail.
        let _ = write!(text, "{byte:02X}");
    }
    text
}

/// An identifier as in the options.
pub(crate) fn id_text(id: Option<Id>) -> String {
    match id {
        Some(id) if id.is_extended() => format!("{:08X}", id.as_raw()),
        Some(id) => format!("{:03X}", id.as_raw()),
        None => String::new(),
    }
}
