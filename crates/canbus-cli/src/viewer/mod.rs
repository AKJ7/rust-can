//! `can viewer`: shows a bus in the terminal.

mod model;
mod view;

use std::io::{self, IsTerminal as _};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use canbus::{BufferedReader, Error, ErrorKind, Notifier, Result};
use ratatui::DefaultTerminal;
use ratatui::crossterm::event::{self, Event, KeyCode, KeyEvent, KeyEventKind, KeyModifiers};

use crate::bus_args::BusArgs;
use crate::database::LoadArgs;
use crate::output::Env;
use crate::protocols::ProtocolArgs;
use model::Model;

/// How long to wait for a key before the screen is drawn again.
const FRAME: Duration = Duration::from_millis(50);

/// Keys: q quits, space pauses, t switches between the table and a list of all messages, s
/// sorts by identifier or by first appearance, c clears, and the arrow keys scroll. With a
/// database or protocols, d switches between their texts and bytes.
#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// Start with the list of all messages
    #[arg(long)]
    trace: bool,

    /// Show the values that messages have by this database: a dbc, arxml, kcd, sym, dbf or ldf file
    #[arg(long, value_name = "FILE")]
    database: Option<PathBuf>,

    #[command(flatten)]
    load: LoadArgs,

    #[command(flatten)]
    protocols: ProtocolArgs,

    #[command(flatten)]
    bus: BusArgs,
}

pub(crate) fn run(args: &Args, env: &Env) -> Result<()> {
    if !io::stdout().is_terminal() {
        return Err(Error::new(
            ErrorKind::Unsupported,
            "the viewer needs a terminal; `can logger` prints messages anywhere",
        ));
    }
    let db = args.database.as_ref().map(|path| args.load.open(path));
    let db = db.transpose()?;
    let bus = args.bus.open()?;
    let info = bus.info();
    let mut model = Model::new(format!("{} {}", info.interface, info.channel));
    if let Some(db) = db {
        model.set_database(db);
    }
    if let Some(decoders) = args.protocols.decoders() {
        model.set_decoders(decoders);
    }
    if args.trace {
        model.toggle_trace();
    }
    let reader = BufferedReader::new();
    let notifier = Notifier::new([bus]).with_inline(reader.clone()).start()?;

    let failed = |e: io::Error| {
        Error::new(ErrorKind::Operation, format!("the terminal failed: {e}")).with_source(e)
    };
    // Messages about the bus would garble the screen.
    let level = log::max_level();
    log::set_max_level(log::LevelFilter::Off);
    let result = ratatui::try_init()
        .and_then(|mut terminal| {
            show(&mut terminal, &mut model, &reader, env, || {
                notifier.open_buses() > 0
            })
        })
        .map_err(failed);
    ratatui::restore();
    log::set_max_level(level);
    notifier.stop()?;
    result
}

fn show(
    terminal: &mut DefaultTerminal,
    model: &mut Model,
    reader: &BufferedReader,
    env: &Env,
    is_open: impl Fn() -> bool,
) -> io::Result<()> {
    while !env.stop.is_set() {
        // Not more than there are now, or a busy bus would keep it from drawing.
        for _ in 0..reader.len() {
            if let Some(msg) = reader.recv(Some(Duration::ZERO)) {
                model.add(msg, Instant::now());
            }
        }
        model.set_connection(is_open(), reader.dropped());
        terminal.draw(|frame| view::draw(frame, model, Instant::now()))?;
        let next = Instant::now() + FRAME;
        while event::poll(next.saturating_duration_since(Instant::now()))? {
            if let Event::Key(key) = event::read()? {
                if key.kind != KeyEventKind::Release && !press(model, key) {
                    return Ok(());
                }
            }
        }
    }
    Ok(())
}

/// Returns whether to go on.
fn press(model: &mut Model, key: KeyEvent) -> bool {
    match key.code {
        KeyCode::Char('q') | KeyCode::Esc => return false,
        KeyCode::Char('c') if key.modifiers.contains(KeyModifiers::CONTROL) => return false,
        KeyCode::Char('c') => model.clear(),
        KeyCode::Char(' ') => model.toggle_pause(),
        KeyCode::Char('s') => model.toggle_sort(),
        KeyCode::Char('t') => model.toggle_trace(),
        KeyCode::Char('d') => model.toggle_values(),
        KeyCode::Left => model.shift(-10),
        KeyCode::Right => model.shift(10),
        KeyCode::Up => model.scroll(-1),
        KeyCode::Down => model.scroll(1),
        KeyCode::PageUp => model.scroll(-20),
        KeyCode::PageDown => model.scroll(20),
        KeyCode::Home => model.scroll(isize::MIN),
        KeyCode::End => model.scroll(isize::MAX),
        _ => {}
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use canbus::{DataFrame, Message, Timestamp, TimestampSource, id};
    use ratatui::Terminal;
    use ratatui::backend::TestBackend;
    use ratatui::style::Color;

    fn msg(id: u16, ms: u64, data: &[u8]) -> Message {
        let frame = DataFrame::new(id::standard(id).unwrap(), data).unwrap();
        let time = Timestamp::from_nanos(ms * 1_000_000, TimestampSource::Unknown);
        Message::new(frame.into(), time)
    }

    fn lines(terminal: &Terminal<TestBackend>) -> Vec<String> {
        let buffer = terminal.backend().buffer();
        buffer
            .content
            .chunks(buffer.area.width.into())
            .map(|row| {
                let text: String = row.iter().map(ratatui::buffer::Cell::symbol).collect();
                text.trim_end().to_owned()
            })
            .collect()
    }

    fn draw(model: &mut Model, now: Instant) -> Terminal<TestBackend> {
        let mut terminal = Terminal::new(TestBackend::new(90, 8)).unwrap();
        terminal
            .draw(|frame| view::draw(frame, model, now))
            .unwrap();
        terminal
    }

    fn key(model: &mut Model, code: KeyCode) -> bool {
        press(model, KeyEvent::new(code, KeyModifiers::NONE))
    }

    #[test]
    fn a_row_for_each_identifier() {
        let mut model = Model::new("virtual test".into());
        let start = Instant::now();
        model.add(msg(0x200, 1000, &[1, 2]), start);
        model.add(msg(0x100, 1010, &[0xAA]), start);
        model.add(msg(0x200, 1100, &[1, 3]), start);
        let terminal = draw(&mut model, start);
        let text = lines(&terminal);
        assert!(text[0].contains("virtual test") && text[0].contains("3 messages"));
        let words =
            |line: &str| -> Vec<String> { line.split_whitespace().map(str::to_owned).collect() };
        assert_eq!(words(&text[2]), ["100", "1", "Rx", "1", "AA"]);
        assert_eq!(
            words(&text[3]),
            ["200", "2", "100.0", "Rx", "2", "01", "03"]
        );

        // Only the byte that changed stands out, and not for long.
        let highlighted = |terminal: &Terminal<TestBackend>| -> String {
            let cells = &terminal.backend().buffer().content;
            let changed = cells.iter().filter(|c| c.fg == Color::Yellow);
            changed.map(ratatui::buffer::Cell::symbol).collect()
        };
        assert_eq!(highlighted(&terminal), "03");
        let later = start + Duration::from_secs(5);
        assert_eq!(highlighted(&draw(&mut model, later)), "");

        assert!(key(&mut model, KeyCode::Char('s')));
        assert!(lines(&draw(&mut model, start))[2].contains("200"));
        key(&mut model, KeyCode::Down);
        assert!(lines(&draw(&mut model, start))[2].contains("100"));
        key(&mut model, KeyCode::Home);

        key(&mut model, KeyCode::Char('c'));
        assert_eq!(lines(&draw(&mut model, start))[2], "");
        assert!(!key(&mut model, KeyCode::Char('q')));
        assert!(!press(
            &mut model,
            KeyEvent::new(KeyCode::Char('c'), KeyModifiers::CONTROL)
        ));
    }

    #[test]
    fn values_by_a_database() {
        let text = "BO_ 256 Engine: 2 A\n SG_ Speed : 0|8@1+ (10,0) [0|0] \"rpm\" A\n \
                    SG_ Load : 8|8@1+ (1,0) [0|0] \"%\" A\n";
        let db = canbus_db::Database::parse(text, canbus_db::Format::Dbc).unwrap();
        let mut model = Model::new("virtual test".into());
        model.set_database(db);
        let now = Instant::now();
        model.add(msg(0x100, 0, &[150, 7]), now);
        model.add(msg(0x200, 1, &[0xAB]), now);
        let rows = |model: &mut Model| lines(&draw(model, now))[2..4].to_vec();
        let table = rows(&mut model);
        assert!(
            table[0].ends_with(" Engine: Speed=1500 rpm, Load=7 %"),
            "{table:?}"
        );
        assert!(table[1].ends_with(" AB"), "{table:?}");
        key(&mut model, KeyCode::Right);
        assert!(rows(&mut model)[0].ends_with(" eed=1500 rpm, Load=7 %"));
        key(&mut model, KeyCode::Left);
        key(&mut model, KeyCode::Char('d'));
        assert!(rows(&mut model)[0].ends_with(" 96 07"));
        key(&mut model, KeyCode::Char('d'));
        key(&mut model, KeyCode::Char('t'));
        assert!(rows(&mut model)[0].ends_with(" Engine: Speed=1500 rpm, Load=7 %"));
    }

    #[test]
    fn protocols() {
        let decoder = canbus_isotp::IsoTpDecoder::new().carrying(canbus_uds::UdsDecoder::new());
        let mut model = Model::new("virtual test".into());
        model.set_decoders(canbus::Decoders::new().with(decoder));
        let now = Instant::now();
        key(&mut model, KeyCode::Char('t'));
        model.add(msg(0x7E8, 0, &[0x10, 8, 0x62, 0xF1, 0x90, 1, 2, 3]), now);
        // The rest comes during a pause, and isn't missing afterwards.
        key(&mut model, KeyCode::Char(' '));
        model.add(msg(0x7E8, 1, &[0x21, 4, 5]), now);
        key(&mut model, KeyCode::Char(' '));
        model.add(msg(0x7E0, 2, &[3, 0x22, 0xF1, 0x90]), now);
        let rows = lines(&draw(&mut model, now));
        assert!(rows[2].ends_with(" ISO-TP FF (total 8 B)"), "{rows:?}");
        let end = " ISO-TP SF (3 B): 22 F1 90 | UDS ReadDataByIdenti";
        assert!(rows[3].contains(end), "{rows:?}");
        key(&mut model, KeyCode::Char('d'));
        assert!(lines(&draw(&mut model, now))[3].ends_with(" 03 22 F1 90"));
    }

    #[test]
    fn a_list_of_all_messages() {
        let mut model = Model::new("virtual test".into());
        let now = Instant::now();
        key(&mut model, KeyCode::Char('t'));
        for n in 0..50 {
            model.add(msg(n, u64::from(n), &[]), now);
        }
        // The newest at the bottom.
        let last = |model: &mut Model| lines(&draw(model, now))[6].clone();
        assert!(last(&mut model).contains(" 031 "), "{}", last(&mut model));
        key(&mut model, KeyCode::Up);
        assert!(last(&mut model).contains(" 030 "));
        // Which stays in place when more come.
        model.add(msg(0x7F, 50, &[]), now);
        assert!(last(&mut model).contains(" 030 "));
        key(&mut model, KeyCode::End);
        assert!(last(&mut model).contains(" 07F "));

        // Pausing holds the picture, and messages still count.
        key(&mut model, KeyCode::Char(' '));
        model.add(msg(0x55, 51, &[]), now);
        assert!(last(&mut model).contains(" 07F "));
        assert!(lines(&draw(&mut model, now))[0].contains("paused"));
        key(&mut model, KeyCode::Char(' '));
        model.add(msg(0x56, 52, &[]), now);
        assert!(last(&mut model).contains(" 056 "));
        assert!(lines(&draw(&mut model, now))[0].contains("53 messages"));
    }
}
