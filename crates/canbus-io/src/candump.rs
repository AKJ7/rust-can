//! The log format of `candump -l`: `(1436509052.249713) can0 123#DEADBEEF`.

use std::fmt::Write as _;

use canbus_core::{
    Channel, DataFrame, Direction, Error, ErrorFrame, ErrorKind, FdFrame, Frame, Message,
    RemoteFrame, Timestamp, TimestampSource, XlFrame,
};

use crate::text::{Decoder, Encoder, Line, LineError, hex, make_id, number, raw_id, seconds};

const ERROR: u32 = 0x2000_0000;
const ID_MASK: u32 = 0x1FFF_FFFF;

const BRS: u32 = 0x1;
const ESI: u32 = 0x2;

const SEC: u32 = 0x01;
const RRS: u32 = 0x02;
const XLF: u32 = 0x80;

pub(crate) struct Reader;

impl Decoder for Reader {
    fn line(&mut self, line: &str) -> Line {
        let mut tokens = line.split_whitespace();
        let (Some(time), Some(channel), Some(frame)) =
            (tokens.next(), tokens.next(), tokens.next())
        else {
            return Err("it is not of the form `(time) channel frame`".into());
        };
        let time = time
            .strip_prefix('(')
            .and_then(|t| t.strip_suffix(')'))
            .and_then(seconds)
            .ok_or("its time is malformed")?;
        let direction = match tokens.next() {
            Some("T" | "t") => Direction::Tx,
            _ => Direction::Rx,
        };
        let channel = match channel.parse() {
            Ok(index) => Channel::Index(index),
            Err(_) => channel.into(),
        };
        let time = Timestamp::from_nanos(time, TimestampSource::Unknown);
        let msg = Message::new(self::frame(frame)?, time);
        let msg = msg.with_channel(channel).with_direction(direction);
        Ok(Some(msg.into()))
    }

    fn can_jump(&self) -> bool {
        true
    }
}

/// Reads a frame as `cansend` and candump's logs write it.
///
/// ```
/// use canbus_core::{Frame, IdExt};
///
/// for text in [
///     "123#DEADBEEF", // three digits for a standard identifier, eight for an extended one
///     "00000123#DE.AD.BE.EF",
///     "123#R8",       // a remote frame
///     "123##1DEAD",   // CAN FD; 1 is bit rate switching, 2 the error state indicator
/// ] {
///     assert_eq!(canbus_io::parse_frame(text)?.id().unwrap().as_raw(), 0x123);
/// }
/// // CAN XL: VCID and priority, flags (80, plus 1 for SEC and 2 for RRS), SDT, AF, data
/// let Frame::Xl(xl) = canbus_io::parse_frame("45123#81:06:12345678#DEAD")? else {
///     panic!("not CAN XL");
/// };
/// assert_eq!((xl.vcid(), xl.priority(), xl.sec()), (0x45, 0x123, true));
/// # Ok::<(), canbus_core::Error>(())
/// ```
///
/// # Errors
///
/// [`ErrorKind::InvalidInput`] if it is malformed.
pub fn parse_frame(text: &str) -> canbus_core::Result<Frame> {
    let malformed = |why: &str| {
        Error::new(
            ErrorKind::InvalidInput,
            format!("`{text}` is not a frame such as 123#DEADBEEF: {why}"),
        )
    };
    let compact = match text.split_once('#') {
        Some((id, data)) => format!("{id}#{}", data.replace('.', "")),
        None => text.to_owned(),
    };
    frame(&compact).map_err(|e| match e {
        LineError::Skip(why) => malformed(&why),
        LineError::Fatal(e) => e,
    })
}

fn frame(text: &str) -> Result<Frame, LineError> {
    let (id_text, data) = text.split_once('#').ok_or("its frame has no `#`")?;
    if let Some((header, data)) = data.split_once('#').filter(|(h, _)| h.contains(':')) {
        return xl_frame(id_text, header, data);
    }
    let raw = number(id_text, 16).ok_or("its identifier is malformed")?;
    let extended = id_text.len() > 3;
    if extended && raw & ERROR != 0 {
        let mut bytes = [0; 8];
        for (to, from) in bytes.iter_mut().zip(parse_data(data)?) {
            *to = from;
        }
        return Ok(ErrorFrame::from_linux(raw & ID_MASK, bytes).into());
    }
    let id = make_id(if extended { raw & ID_MASK } else { raw }, extended)?;

    if let Some(data) = data.strip_prefix('#') {
        let flags = data.get(..1).and_then(|f| number(f, 16));
        let flags = flags.ok_or("its CAN FD flags are malformed")?;
        return Ok(FdFrame::new(id, &parse_data(&data[1..])?)?
            .with_brs(flags & BRS != 0)
            .with_esi(flags & ESI != 0)
            .into());
    }
    // A DLC above 8, which some tools record, comes after the rest.
    let data = data.split_once('_').map_or(data, |(data, _)| data);
    if let Some(dlc) = data.strip_prefix(['R', 'r']) {
        let dlc = if dlc.is_empty() {
            Some(0)
        } else {
            number(dlc, 10).and_then(|n| u8::try_from(n).ok())
        };
        return Ok(RemoteFrame::new(id, dlc.ok_or("its DLC is malformed")?)?.into());
    }
    Ok(DataFrame::new(id, &parse_data(data)?)?.into())
}

/// `<VCID><priority>#<flags>:<SDT>:<AF>#<data>`, where the digits are always all there.
fn xl_frame(id: &str, header: &str, data: &str) -> Result<Frame, LineError> {
    let field = |text: &str, digits: usize| number(text, 16).filter(|_| text.len() == digits);
    let mut fields = header.splitn(3, ':');
    let mut next = |digits| fields.next().and_then(|text| field(text, digits));
    let (Some(id), Some(flags), Some(sdt), Some(af)) = (field(id, 5), next(2), next(2), next(8))
    else {
        return Err("its CAN XL header is malformed".into());
    };
    #[allow(clippy::cast_possible_truncation)] // the digits limit them
    let (vcid, priority, sdt) = ((id >> 12) as u8, (id & 0xFFF) as u16, sdt as u8);
    Ok(XlFrame::new(priority, &parse_data(data)?)?
        .with_vcid(vcid)
        .with_sdt(sdt)
        .with_af(af)
        .with_sec(flags & SEC != 0)
        .with_rrs(flags & RRS != 0)
        .into())
}

fn parse_data(text: &str) -> Result<Vec<u8>, LineError> {
    let bytes: Option<Vec<u8>> = text
        .as_bytes()
        .chunks(2)
        .map(|pair| {
            let pair = std::str::from_utf8(pair).ok().filter(|p| p.len() == 2)?;
            number(pair, 16).and_then(|n| u8::try_from(n).ok())
        })
        .collect();
    bytes.ok_or_else(|| "its data is malformed".into())
}

pub(crate) struct Writer;

impl Encoder for Writer {
    fn message(&mut self, out: &mut String, msg: &Message) -> Result<(), &'static str> {
        let (raw, extended) = raw_id(&msg.frame);
        let id = if extended {
            format!("{raw:08X}")
        } else {
            format!("{raw:03X}")
        };
        let frame = match &msg.frame {
            Frame::Data(f) => format!("{id}#{}", hex(f.data(), "")),
            // Without a number, it is 0.
            Frame::Remote(f) if f.dlc() == 0 => format!("{id}#R"),
            Frame::Remote(f) => format!("{id}#R{}", f.dlc()),
            Frame::Fd(f) => {
                let flags = if f.brs() { BRS } else { 0 } | if f.esi() { ESI } else { 0 };
                format!("{id}##{flags:X}{}", hex(f.data(), ""))
            }
            Frame::Error(e) => {
                let (class, data) = e.to_linux();
                format!("{:08X}#{}", ERROR | class, hex(&data, ""))
            }
            Frame::Xl(f) => {
                let flags = XLF | if f.sec() { SEC } else { 0 } | if f.rrs() { RRS } else { 0 };
                let (vcid, priority, sdt, af) = (f.vcid(), f.priority(), f.sdt(), f.af());
                let data = hex(f.data(), "");
                format!("{vcid:02X}{priority:03X}#{flags:02X}:{sdt:02X}:{af:08X}#{data}")
            }
            _ => return Err("candump logs can't hold this kind of frame"),
        };
        let channel = match &msg.channel {
            // As python-can names those without a channel.
            None => "vcan0".to_owned(),
            Some(Channel::Index(index)) => format!("can{index}"),
            Some(Channel::Name(name)) => {
                let name = name.replace(|c: char| c.is_whitespace() || c.is_control(), "_");
                if name.bytes().all(|b| b.is_ascii_digit()) {
                    format!("can{name}")
                } else {
                    name
                }
            }
        };
        let micros = crate::text::micros(msg.timestamp.as_nanos());
        // python-can expects no direction on error frames.
        let direction = match (&msg.frame, msg.direction) {
            (Frame::Error(_), _) => "",
            (_, Direction::Rx) => " R",
            (_, Direction::Tx) => " T",
        };
        let (secs, micros) = (micros / 1_000_000, micros % 1_000_000);
        let _ = writeln!(out, "({secs:010}.{micros:06}) {channel} {frame}{direction}");
        Ok(())
    }
}
