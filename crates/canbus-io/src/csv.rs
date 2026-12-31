//! python-can's comma-separated values:
//! `timestamp,arbitration_id,extended,remote,error,dlc,data`, with the data in base64.

use std::fmt::Write as _;

use base64::Engine as _;
use base64::engine::general_purpose::STANDARD;
use canbus_core::{
    DataFrame, ErrorClass, ErrorFrame, FdFrame, Frame, Message, RemoteFrame, Timestamp,
    TimestampSource,
};

use crate::text::{Decoder, Encoder, Line, make_id, number, raw_id, seconds};

const HEADER: &str = "timestamp,arbitration_id,extended,remote,error,dlc,data\n";

#[derive(Default)]
pub(crate) struct Reader {
    /// Whether the first line was read, which is the header.
    started: bool,
}

impl Decoder for Reader {
    fn line(&mut self, line: &str) -> Line {
        if !std::mem::replace(&mut self.started, true) {
            return Ok(None);
        }
        let columns: Vec<&str> = line.split(',').map(str::trim).collect();
        let [time, id, extended, remote, error, dlc, data] = columns[..] else {
            return Err("it doesn't have seven columns".into());
        };
        let time = seconds(time).ok_or("its time is malformed")?;
        let frame: Frame = if error == "1" {
            ErrorFrame::new(ErrorClass::BUS_ERROR).into()
        } else {
            let digits = id.strip_prefix("0x").unwrap_or(id);
            let raw = number(digits, 16).ok_or("its identifier is malformed")?;
            let id = make_id(raw, extended == "1")?;
            if remote == "1" {
                let dlc = dlc.parse().map_err(|_| "its DLC is malformed")?;
                RemoteFrame::new(id, dlc)?.into()
            } else {
                let data = STANDARD
                    .decode(data)
                    .map_err(|_| "its data is not in base64")?;
                if data.len() > 8 {
                    FdFrame::new(id, &data)?.into()
                } else {
                    DataFrame::new(id, &data)?.into()
                }
            }
        };
        let time = Timestamp::from_nanos(time, TimestampSource::Unknown);
        Ok(Some(Message::new(frame, time).into()))
    }

    fn can_jump(&self) -> bool {
        true
    }
}

#[derive(Default)]
pub(crate) struct Writer {
    warned: bool,
}

impl Encoder for Writer {
    fn header(&mut self, out: &mut String, _: Option<u64>) {
        out.push_str(HEADER);
    }

    fn message(&mut self, out: &mut String, msg: &Message) -> Result<(), &'static str> {
        let (raw, extended) = raw_id(&msg.frame);
        let (mut extended, mut remote, mut error, mut dlc) =
            (u8::from(extended), 0, 0, msg.frame.len());
        match &msg.frame {
            Frame::Data(_) => {}
            Frame::Remote(f) => (remote, dlc) = (1, f.dlc().into()),
            Frame::Fd(_) => {
                if !std::mem::replace(&mut self.warned, true) {
                    log::warn!("CSV files don't say that frames are CAN FD, nor their flags");
                }
            }
            // As python-can has them.
            Frame::Error(_) => (error, extended) = (1, 1),
            _ => return Err("CSV files can't hold CAN XL frames"),
        }
        let nanos = msg.timestamp.as_nanos();
        let fraction = format!("{:09}", nanos % 1_000_000_000);
        // At least one digit, as Python writes numbers.
        let fraction = match fraction.trim_end_matches('0') {
            "" => "0",
            digits => digits,
        };
        let _ = writeln!(
            out,
            "{}.{fraction},{raw:#x},{extended},{remote},{error},{dlc},{}",
            nanos / 1_000_000_000,
            STANDARD.encode(msg.frame.data())
        );
        Ok(())
    }
}
