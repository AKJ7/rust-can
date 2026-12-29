//! [`Exchange`] with a clock of its own.

use std::time::Duration;

use canbus_uds::{Exchange, Nrc, SessionTiming, Step, Timing, UdsError};

const fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

const READ: &[u8] = &[0x22, 0xF1, 0x90];

fn sent(request: &[u8]) -> Exchange {
    let mut exchange = Exchange::new(request, Timing::default(), ms(0));
    assert!(matches!(exchange.poll(ms(0)), Step::Send));
    exchange.sent(ms(0));
    exchange
}

#[test]
fn no_answer_is_a_timeout() {
    let mut exchange = sent(READ);
    assert!(matches!(exchange.poll(ms(999)), Step::Wait(t) if t == ms(1000)));
    assert!(matches!(
        exchange.poll(ms(1000)),
        Step::Done(Err(UdsError::Timeout))
    ));
    assert!(matches!(
        exchange.poll(ms(1000)),
        Step::Done(Err(UdsError::Invalid(_)))
    ));
}

#[test]
fn pending_responses_give_more_time_but_not_for_ever() {
    let mut exchange = sent(READ);
    let mut now = ms(0);
    while matches!(exchange.poll(now), Step::Wait(_)) {
        assert!(exchange.on_message(&[0x7F, 0x22, 0x78], now));
        now += ms(5000);
    }
    assert_eq!(now, ms(600_000));
}

#[test]
fn a_busy_control_unit_is_asked_again_a_few_times() {
    let mut exchange = sent(READ);
    let mut now = ms(0);
    for _ in 0..10 {
        assert!(exchange.on_message(&[0x7F, 0x22, 0x21], now));
        assert!(matches!(exchange.poll(now), Step::Wait(_)));
        now += ms(100);
        assert!(matches!(exchange.poll(now), Step::Send));
        exchange.sent(now);
    }
    assert!(exchange.on_message(&[0x7F, 0x22, 0x21], now));
    let Step::Done(Err(e)) = exchange.poll(now) else {
        panic!("it is over");
    };
    assert_eq!(e.code(), Some(Nrc::BUSY));
}

#[test]
fn answers_to_others_are_left_alone() {
    let mut exchange = sent(READ);
    for other in [
        &[0x62, 0xF1, 0x91, 1][..],
        &[0x7F, 0x2E, 0x31],
        &[0x6A, 0x90, 1],
        &[0x62, 0xF1],
        &[0x7F, 0x22],
        &[],
    ] {
        assert!(!exchange.on_message(other, ms(1)), "{other:02X?}");
    }
    assert!(exchange.on_message(&[0x62, 0xF1, 0x90, 1], ms(1)));

    let mut exchange = sent(&[0x36, 5, 1, 2]);
    assert!(!exchange.on_message(&[0x76, 4], ms(1)));
    assert!(exchange.on_message(&[0x76, 5], ms(1)));

    // Periodic data looks like an answer to the request for it.
    let mut exchange = sent(&[0x2A, 1, 0x90]);
    assert!(!exchange.on_message(&[0x6A, 0x90, 1], ms(1)));
    assert!(exchange.on_message(&[0x6A], ms(1)));
}

#[test]
fn silence_is_fine_if_it_was_asked_for() {
    let mut exchange = sent(&[0x3E, 0x80]);
    assert!(matches!(exchange.poll(ms(100)), Step::Done(Ok(None))));

    let mut exchange = sent(&[0x10, 0x83]);
    assert!(exchange.on_message(&[0x7F, 0x10, 0x22], ms(50)));
    let Step::Done(Err(e)) = exchange.poll(ms(50)) else {
        panic!("it was refused");
    };
    assert_eq!(e.code(), Some(Nrc::CONDITIONS_NOT_CORRECT));

    // After "response pending" there has to be an answer.
    let mut exchange = sent(&[0x31, 0x81, 1, 2]);
    assert!(exchange.on_message(&[0x7F, 0x31, 0x78], ms(50)));
    assert!(matches!(
        exchange.poll(ms(5550)),
        Step::Done(Err(UdsError::Timeout))
    ));
}

#[test]
fn a_session_only_makes_times_longer() {
    let session = |p2, p2_extended| SessionTiming {
        p2: ms(p2),
        p2_extended: ms(p2_extended),
    };
    let base = Timing::default();
    assert_eq!(base.in_session(session(50, 5000)), base);
    let longer = base.in_session(session(2000, 20_000));
    assert_eq!((longer.p2, longer.p2_extended), (ms(2500), ms(20_500)));
}
