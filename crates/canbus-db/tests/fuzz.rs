//! Files with mistakes don't crash the parsers, and random layouts keep their values.

use std::fs;
use std::path::Path;

use canbus_db::{
    ByteOrder, Contents, Database, EncodeOptions, Format, Input, LoadOptions, MessageDef, Raw,
    Signal, ValueType,
};
use proptest::prelude::*;
use proptest::sample::Index;

const FILES: [&str; 7] = [
    "vehicle.dbc",
    "network.kcd",
    "symbols.sym",
    "busmaster.dbf",
    "system4.arxml",
    "system3.arxml",
    "network.ldf",
];

#[derive(Debug, Clone)]
enum Change {
    Remove(Index, usize),
    Insert(Index, String),
    /// A piece from one place to another.
    Copy(Index, usize, Index),
}

fn change() -> impl Strategy<Value = Change> {
    let text = prop_oneof![
        "[ -~]{1,3}",
        "[0-9]{1,40}",
        Just("\"".to_owned()),
        Just("-1".to_owned()),
        Just("1e999".to_owned()),
        Just("4294967295".to_owned()),
        Just("NaN".to_owned()),
        Just("é\u{1F697}".to_owned()),
        Just("\n".to_owned()),
    ];
    prop_oneof![
        (any::<Index>(), 1..60_usize).prop_map(|(at, n)| Change::Remove(at, n)),
        (any::<Index>(), text).prop_map(|(at, text)| Change::Insert(at, text)),
        (any::<Index>(), 1..200_usize, any::<Index>()).prop_map(|(a, n, b)| Change::Copy(a, n, b)),
    ]
}

fn apply(text: &str, changes: &[Change]) -> String {
    let mut chars: Vec<char> = text.chars().collect();
    for change in changes {
        if chars.is_empty() {
            break;
        }
        match change {
            Change::Remove(at, n) => {
                let at = at.index(chars.len());
                chars.drain(at..(at + n).min(chars.len()));
            }
            Change::Insert(at, text) => {
                let at = at.index(chars.len());
                chars.splice(at..at, text.chars());
            }
            Change::Copy(from, n, to) => {
                let from = from.index(chars.len());
                let piece = chars[from..(from + n).min(chars.len())].to_vec();
                let to = to.index(chars.len());
                chars.splice(to..to, piece);
            }
        }
    }
    chars.into_iter().collect()
}

/// Uses everything in a database.
fn use_all(db: &Database, data: &[u8]) {
    for message in db.messages() {
        let decoded = message.decode(data);
        let _ = decoded.to_string();
        let raw = decoded
            .signals
            .iter()
            .map(|s| (&s.signal.name, s.raw.clone()));
        let raw: Vec<(&String, Raw)> = raw.collect();
        let options = EncodeOptions::new()
            .with_ignore_inactive(true)
            .with_pad(true);
        let _ = message.encode_with(&raw, options);
        let values = decoded.signals.iter().map(|s| (&s.signal.name, s.value()));
        let values: Vec<(&String, f64)> = values.collect();
        if let Ok(data) = message.encode(&values) {
            let _ = message.frame(&data);
        }
    }
    let written = db.to_dbc().text;
    // Everything that is written can be read.
    let again = LoadOptions::new()
        .with_lenient(true)
        .parse(&written, Format::Dbc);
    assert_eq!(
        again.unwrap().messages().count(),
        db.messages().count(),
        "{written}\n{:?}",
        db.contents()
    );
}

/// As many as there is time for, from `PROPTEST_CASES`.
fn config(cases: u32) -> ProptestConfig {
    let given = std::env::var("PROPTEST_CASES").ok();
    let cases = given.and_then(|given| given.parse().ok()).unwrap_or(cases);
    ProptestConfig {
        cases,
        failure_persistence: None,
        ..ProptestConfig::default()
    }
}

proptest! {
    #![proptest_config(config(600))]

    #[test]
    fn changed_files(
        file in 0..FILES.len(),
        changes in prop::collection::vec(change(), 1..8),
        data in prop::collection::vec(any::<u8>(), 0..70),
    ) {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(FILES[file]);
        let text = apply(&fs::read_to_string(&path).unwrap(), &changes);
        let format = Format::from_path(&path).unwrap();
        let _ = LoadOptions::new().parse(&text, format);
        if let Ok(db) = LoadOptions::new().with_lenient(true).parse(&text, format) {
            use_all(&db, &data);
        }
    }

    #[test]
    fn any_text(text in "\\PC{0,200}", words in prop::collection::vec(
        prop::sample::select(vec![
            "BO_", "SG_", "BA_", "BA_DEF_", "VAL_", "CM_", "SG_MUL_VAL_", "BU_", ":", ";", "|",
            "@", "(", ")", "[", "]", "\"", "1", "0", "-", "+", ",", "A", "M", "m1", "\n", "Enum=",
            "{SEND}", "{SIGNALS}", "[A]", "ID=1h", "Sig=A", "Var=A unsigned 0,8", "Mux=B 0,8 1",
            "[START_MSG]", "[START_SIGNALS]", "FormatVersion=6.0", "[START_DESC]",
        ]), 0..60),
    ) {
        for text in [text, words.join(" "), words.join("\n")] {
            for format in [Format::Dbc, Format::Sym, Format::Dbf, Format::Kcd, Format::Arxml] {
                if let Ok(db) = LoadOptions::new().with_lenient(true).parse(&text, format) {
                    use_all(&db, &[0; 8]);
                }
            }
        }
    }

    #[test]
    fn any_layout(
        start in 0..440_u32,
        length in 1..=64_u32,
        big in any::<bool>(),
        signed in any::<bool>(),
        bits in any::<u64>(),
        background in prop::collection::vec(any::<u8>(), 64),
    ) {
        let mut signal = Signal::new("S", start, length);
        if big {
            signal.byte_order = ByteOrder::BigEndian;
        }
        // The definition: bit by bit, from the lowest
        let mut positions = Vec::new();
        let mut at = start;
        for _ in 0..length {
            positions.push(at);
            at = match (big, at % 8) {
                (true, 0) => at + 15,
                (true, _) => at - 1,
                _ => at + 1,
            };
        }
        if big {
            positions.reverse();
        }
        let raw = bits & (u64::MAX >> (64 - length));
        let value = if signed {
            signal.value_type = ValueType::Signed;
            let shift = 64 - length;
            Raw::Signed(i64::from_ne_bytes((raw << shift).to_ne_bytes()) >> shift)
        } else {
            Raw::Unsigned(raw)
        };
        let mut expected = vec![0_u8; 64];
        let mut around = background;
        for (i, at) in positions.iter().enumerate() {
            let bit = u8::from(raw >> i & 1 == 1);
            let byte = *at as usize / 8;
            expected[byte] |= bit << (at % 8);
            around[byte] = around[byte] & !(1 << (at % 8)) | bit << (at % 8);
        }
        let mut message = MessageDef::new("M", canbus_core::StandardId::ZERO, 64);
        message.signals.push(signal);
        let mut contents = Contents::new();
        contents.messages.push(message);
        let db = Database::new(contents).unwrap();
        let message = db.message("M").unwrap();
        let data = message.encode(&[("S", Input::Raw(value.clone()))]).unwrap();
        prop_assert_eq!(&data, &expected);
        prop_assert_eq!(&message.decode(&around).signals[0].raw, &value);
    }
}
