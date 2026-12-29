//! Draws the viewer's [`Model`].

use std::time::Instant;

use canbus::{Direction, Frame, IdExt as _, Message};
use ratatui::layout::{Constraint, Layout};
use ratatui::style::{Color, Modifier, Style, Stylize as _};
use ratatui::text::{Line, Span};

use super::model::{Model, Row};
use crate::output::count;

const KEYS: &str = "q quit  space pause  t table/list  s sort  c clear  ↑↓ scroll";
const DATABASE_KEYS: &str = "  d values/bytes  ←→ move";

pub(super) fn draw(frame: &mut ratatui::Frame<'_>, model: &Model, now: Instant) {
    let [title, header, body, footer] = Layout::vertical([
        Constraint::Length(1),
        Constraint::Length(1),
        Constraint::Min(0),
        Constraint::Length(1),
    ])
    .areas(frame.area());

    let mut status = vec![
        Span::from(format!(" {} ", model.title)).bold(),
        Span::from(format!(" {}", count(model.total, "message"))),
    ];
    if model.dropped > 0 {
        status.push(format!(", {} lost", model.dropped).red());
    }
    if model.paused {
        status.push("  paused".yellow());
    }
    if !model.open {
        status.push("  the bus was closed".red());
    }
    frame.render_widget(Line::from(status), title);

    let heading = Style::new().add_modifier(Modifier::REVERSED);
    let height = usize::from(body.height);
    let (columns, lines): (String, Vec<Line<'_>>) = if model.trace {
        let columns = format!("{:>12} {:>8} {:<8} {:>3} DATA", "TIME", "ID", "TYPE", "LEN");
        let line = |msg| trace_line(model, msg);
        (columns, model.visible_messages(height).map(line).collect())
    } else {
        let columns = format!(
            "{:>8} {:>8} {:>10} {:<8} {:>3} DATA",
            "ID", "COUNT", "PERIOD/ms", "TYPE", "LEN"
        );
        let rows = model.visible_rows(height);
        (
            columns,
            rows.iter().map(|row| table_line(model, row, now)).collect(),
        )
    };
    let columns = format!("{columns:<width$}", width = usize::from(header.width));
    frame.render_widget(Line::styled(columns, heading), header);
    frame.render_widget(ratatui::text::Text::from(lines), body);
    let mut keys = Line::from(KEYS).dim();
    if model.db.is_some() {
        keys.push_span(DATABASE_KEYS);
    }
    frame.render_widget(keys, footer);
}

fn id(frame: &Frame) -> String {
    match (frame, frame.id()) {
        (Frame::Xl(f), _) if f.vcid() != 0 => format!("{:02X}:{:03X}", f.vcid(), f.priority()),
        (Frame::Xl(f), _) => format!("{:03X}", f.priority()),
        (_, Some(id)) if id.is_extended() => format!("{:08X}", id.as_raw()),
        (_, Some(id)) => format!("{:03X}", id.as_raw()),
        (_, None) => "error".into(),
    }
}

fn kind(msg: &Message) -> String {
    let direction = match msg.direction {
        Direction::Rx => "Rx",
        Direction::Tx => "Tx",
    };
    let kind = match &msg.frame {
        Frame::Remote(_) => " RTR",
        Frame::Fd(f) if f.brs() => " FD BRS",
        Frame::Fd(_) => " FD",
        Frame::Xl(_) => " XL",
        _ => "",
    };
    // Shorter than the column is wide, except for this.
    format!("{direction}{kind}").replace(" FD BRS", " FDBRS")
}

fn len(frame: &Frame) -> usize {
    match frame {
        Frame::Remote(f) => f.dlc().into(),
        _ => frame.len(),
    }
}

fn data(frame: &Frame) -> String {
    if let Frame::Error(e) = frame {
        return format!("{:?}", e.class);
    }
    let bytes: Vec<String> = frame.data().iter().map(|b| format!("{b:02X}")).collect();
    bytes.join(" ")
}

fn table_line(model: &Model, row: &Row, now: Instant) -> Line<'static> {
    let msg = &row.last;
    let period = row
        .period
        .map(|p| format!("{:.1}", p.as_secs_f64() * 1000.0))
        .unwrap_or_default();
    let mut spans = vec![Span::from(format!(
        "{:>8} {:>8} {:>10} {:<8} {:>3} ",
        id(&msg.frame),
        row.count,
        period,
        kind(msg),
        len(&msg.frame)
    ))];
    if matches!(msg.frame, Frame::Error(_)) {
        spans.push(data(&msg.frame).red());
    } else if let Some(values) = model.decoded(&msg.frame) {
        spans.push(values.into());
    } else {
        for (i, byte) in msg.frame.data().iter().enumerate() {
            let text = format!("{byte:02X}");
            spans.push(if row.is_new(i, now) {
                Span::styled(text, Style::new().fg(Color::Yellow).bold())
            } else {
                text.into()
            });
            spans.push(" ".into());
        }
    }
    Line::from(spans)
}

fn trace_line(model: &Model, msg: &Message) -> Line<'static> {
    let since = model
        .start
        .and_then(|start| msg.timestamp.duration_since(start))
        .unwrap_or_default();
    Line::from(format!(
        "{:>12.4} {:>8} {:<8} {:>3} {}",
        since.as_secs_f64(),
        id(&msg.frame),
        kind(msg),
        len(&msg.frame),
        model
            .decoded(&msg.frame)
            .unwrap_or_else(|| data(&msg.frame))
    ))
}
