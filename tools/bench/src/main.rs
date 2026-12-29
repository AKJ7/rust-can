//! The Rust half of `tools/bench.py` and `tools/bench_db.py`, which run it and say what is measured. Prints lines
//! of a name and nanoseconds per message.

use std::error::Error;
use std::hint::black_box;
use std::path::Path;
use std::time::{Duration, Instant};

use canbus::{Bus, BusConfig, DataFrame, Frame, FrameBatch, IdExt as _, Message, id};
use canbus_db::{Database, DecodedSignal, LoadOptions};

type Result<T = ()> = std::result::Result<T, Box<dyn Error>>;

const REPEATS: usize = 9;
const BATCH: u32 = 100;
const WARM_UP: u32 = 1000;
const TIMEOUT: Option<Duration> = Some(Duration::from_secs(1));

fn main() -> Result {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    match args[..] {
        ["database", path] => database(path),
        ["open", path] => open_database(path),
        ["frame"] => build_frames(),
        ["bus", name, bus] => send_and_receive(name, bus),
        ["echo", bus] => echo(bus),
        ["load", rate, seconds, ref buses @ ..] => load(rate.parse()?, seconds.parse()?, buses),
        ["batches", directory, ref extensions @ ..] => batches(Path::new(directory), extensions),
        ["round-trip", bus] => round_trip(bus),
        ["files", directory, ref extensions @ ..] => files(Path::new(directory), extensions),
        _ => Err("run tools/bench.py instead".into()),
    }
}

#[allow(clippy::cast_precision_loss)] // only for display
fn per_message(time: Duration, messages: usize) -> f64 {
    time.as_nanos() as f64 / messages as f64
}

fn report(name: &str, mut results: Vec<f64>) {
    results.sort_by(f64::total_cmp);
    println!("{name}\t{}", results[results.len() / 2]);
}

fn frame(i: u32) -> Result<Frame> {
    let mut data = [1, 2, 3, 4, 5, 6, 7, 8];
    data[..4].copy_from_slice(&i.to_le_bytes());
    let id = id::standard(u16::try_from(i & 0x7FF)?)?;
    Ok(DataFrame::new(id, &data)?.into())
}

fn build_frames() -> Result {
    const COUNT: u32 = 10_000_000;
    let mut results = Vec::new();
    for _ in 0..REPEATS {
        let start = Instant::now();
        for i in 0..COUNT {
            black_box(frame(black_box(i))?);
        }
        results.push(per_message(start.elapsed(), COUNT as usize));
    }
    report("frame", results);
    Ok(())
}

/// The data of a frame, from one that both halves count.
fn counted(i: u32) -> [u8; 8] {
    let i = i.wrapping_mul(2_654_435_761);
    let mut data = [0; 8];
    data[..4].copy_from_slice(&i.to_le_bytes());
    data[4..].copy_from_slice(&i.to_be_bytes());
    data
}

fn open_database(path: &str) -> Result {
    let mut results = Vec::new();
    for _ in 0..REPEATS {
        let start = Instant::now();
        black_box(LoadOptions::new().with_lenient(true).open(path)?);
        results.push(per_message(start.elapsed(), 1));
    }
    report("open", results);
    Ok(())
}

fn database(path: &str) -> Result {
    const COUNT: u32 = 100_000;
    open_database(path)?;
    let db = Database::open(path)?;
    let id = id::standard(256)?;
    let frames = (0..COUNT).map(|i| Ok(DataFrame::new(id, &counted(i))?.into()));
    let frames = frames.collect::<Result<Vec<Frame>>>()?;
    let mut results = Vec::new();
    let mut sum = 0.0;
    for _ in 0..REPEATS {
        sum = 0.0;
        let start = Instant::now();
        for frame in &frames {
            let decoded = db.decode(black_box(frame))?;
            sum += decoded
                .signals
                .iter()
                .map(DecodedSignal::value)
                .sum::<f64>();
        }
        results.push(per_message(start.elapsed(), frames.len()));
    }
    report("decode", results);
    println!("check decode\t{sum:.3}");

    let mut results = Vec::new();
    for _ in 0..REPEATS {
        let start = Instant::now();
        for i in 0..COUNT {
            let values = [
                ("EngineSpeed", f64::from(i % 16_000)),
                ("Torque", 100.0),
                ("Temperature", 20.0),
                ("Gear", 1.0),
                ("Load", 50.0),
            ];
            black_box(db.encode("EngineData", black_box(&values))?);
        }
        results.push(per_message(start.elapsed(), COUNT as usize));
    }
    report("encode", results);

    let mut batch = FrameBatch::new();
    batch.extend(frames.into_iter().map(Message::now));
    let speed = db.signal("EngineData.EngineSpeed")?;
    let mut results = Vec::new();
    for _ in 0..REPEATS {
        let start = Instant::now();
        let values = black_box(speed.decode_batch(black_box(&batch)));
        results.push(per_message(start.elapsed(), batch.len()));
        sum = values.iter().sum();
    }
    report("signal", results);
    println!("check signal\t{sum:.3}");
    Ok(())
}

/// Sends some frames, then receives them on another bus, all in one thread.
fn send_and_receive(name: &str, bus: &str) -> Result {
    const ROUNDS: usize = 1000;
    let (from, to) = (canbus::open(bus.parse()?)?, canbus::open(bus.parse()?)?);
    let frames = (0..BATCH).map(frame).collect::<Result<Vec<_>>>()?;
    let (mut sent, mut received) = (Vec::new(), Vec::new());
    for _ in 0..REPEATS {
        let (mut sending, mut receiving) = (Duration::ZERO, Duration::ZERO);
        for _ in 0..ROUNDS {
            let start = Instant::now();
            for frame in &frames {
                from.send(frame, None)?;
            }
            sending += start.elapsed();
            let start = Instant::now();
            for _ in &frames {
                black_box(to.recv(TIMEOUT)?.ok_or("a frame was lost")?);
            }
            receiving += start.elapsed();
        }
        sent.push(per_message(sending, ROUNDS * frames.len()));
        received.push(per_message(receiving, ROUNDS * frames.len()));
    }
    report(&format!("{name} send"), sent);
    report(&format!("{name} receive"), received);
    Ok(())
}

/// Sends back what it receives, until it is killed.
fn echo(bus: &str) -> Result {
    let bus = canbus::open(bus.parse()?)?;
    println!("ready");
    loop {
        if let Some(msg) = bus.recv(None)? {
            bus.send(&msg.frame, None)?;
        }
    }
}

fn round_trip(bus: &str) -> Result {
    let bus = canbus::open(bus.parse()?)?;
    let mut results = Vec::new();
    for i in 0..WARM_UP + 20_000 {
        let frame = frame(i)?;
        let start = Instant::now();
        bus.send(&frame, None)?;
        let answer = bus.recv(TIMEOUT)?.ok_or("no answer")?;
        let time = start.elapsed();
        if answer.frame != frame {
            return Err("a wrong answer".into());
        }
        if i >= WARM_UP {
            results.push(per_message(time, 1));
        }
    }
    report("round trip", results);
    Ok(())
}

/// Sends `rate` frames per second in all on several buses, receives them in batches of columns,
/// and fails if one is lost. `tools/bench-load.sh` runs it on vcan interfaces.
fn load(rate: u32, seconds: u32, buses: &[&str]) -> Result {
    const TICK: Duration = Duration::from_millis(2);
    let share = rate / u32::try_from(buses.len())?;
    let (count, tick) = (share * seconds, share / 500);
    let (mut slowest, mut lost, mut largest) = (Duration::ZERO, 0, 0);
    std::thread::scope(|scope| -> Result {
        let mut receivers = Vec::new();
        for bus in buses {
            let config: BusConfig = bus.parse()?;
            let (from, mut to) = (config.open()?, config.clone());
            if config.interface == "socketcan" {
                to = to.with_extra("receive_buffer", 4_000_000);
            }
            let to = to.open()?;
            scope.spawn(move || {
                let start = Instant::now();
                for i in 0..count {
                    if i % tick == 0 {
                        let due = start + TICK * (i / tick);
                        std::thread::sleep(due.saturating_duration_since(Instant::now()));
                    }
                    from.send(&frame(i).expect("a frame"), None)
                        .expect("sending failed");
                }
                start.elapsed()
            });
            receivers.push(scope.spawn(move || -> canbus::Result<_> {
                let (mut messages, mut columns) = (Vec::new(), FrameBatch::new());
                let (mut received, mut largest) = (0, 0);
                let start = Instant::now();
                while received < count as usize {
                    let n = to.recv_batch(&mut messages, 4096, TIMEOUT)?;
                    if n == 0 {
                        break;
                    }
                    columns.clear();
                    columns.extend(messages.drain(..));
                    black_box(&columns);
                    received += n;
                    largest = largest.max(n);
                }
                let missing = count as usize - received;
                Ok((start.elapsed(), missing, to.stats()?.rx_dropped, largest))
            }));
        }
        for receiver in receivers {
            let (time, missing, dropped, batch) = receiver.join().expect("a receiver panicked")?;
            if dropped.is_some_and(|n| n != missing as u64) {
                return Err(format!("{missing} are missing, but {dropped:?} were counted").into());
            }
            slowest = slowest.max(time);
            lost += missing;
            largest = largest.max(batch);
        }
        Ok(())
    })?;
    let total = f64::from(count) * f64::from(u32::try_from(buses.len())?);
    println!("frames per second\t{:.0}", total / slowest.as_secs_f64());
    println!("largest batch\t{largest}");
    println!("lost\t{lost}");
    if lost > 0 {
        Err("frames were lost".into())
    } else {
        Ok(())
    }
}

/// Reads files into batches of columns.
fn batches(directory: &Path, extensions: &[&str]) -> Result {
    for extension in extensions {
        let mut results = Vec::new();
        for _ in 0..REPEATS {
            let start = Instant::now();
            let mut log = canbus_io::read(directory.join(format!("python.{extension}")))?;
            let (mut batch, mut count) = (FrameBatch::with_capacity(4096), 0);
            while log.read_batch(&mut batch, 4096)? > 0 {
                count += batch.len();
                black_box(&batch);
                batch.clear();
            }
            results.push(per_message(start.elapsed(), count));
        }
        report(&format!("read batches {extension}"), results);
    }
    Ok(())
}

/// Reads python-can's file of each format, and writes the same messages to one of its own.
fn files(directory: &Path, extensions: &[&str]) -> Result {
    let messages: Vec<Message> =
        canbus_io::read(directory.join("python.log"))?.collect::<canbus::Result<_>>()?;
    for extension in extensions {
        let path = directory.join(format!("python.{extension}"));
        let (mut count, mut sum) = (0_u64, 0_u64);
        for msg in canbus_io::read(&path)? {
            let frame = msg?.frame;
            count += 1;
            sum += frame.id().map_or(0, |id| u64::from(id.as_raw()));
            sum += frame.data().iter().map(|&b| u64::from(b)).sum::<u64>();
        }
        println!("check {extension}\t{count} {sum}");

        let mut results = Vec::new();
        for _ in 0..REPEATS {
            let start = Instant::now();
            for msg in canbus_io::read(&path)? {
                black_box(msg?);
            }
            results.push(per_message(start.elapsed(), messages.len()));
        }
        report(&format!("read {extension}"), results);

        let path = directory.join(format!("rust.{extension}"));
        let mut results = Vec::new();
        for _ in 0..REPEATS {
            if path.exists() {
                std::fs::remove_file(&path)?;
            }
            let start = Instant::now();
            let mut log = canbus_io::create(&path)?;
            for msg in &messages {
                log.write(msg)?;
            }
            log.finish()?;
            results.push(per_message(start.elapsed(), messages.len()));
        }
        report(&format!("write {extension}"), results);
    }
    Ok(())
}
