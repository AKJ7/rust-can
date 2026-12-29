//! The messages, against bytes from the standard's examples and `udsoncan`, and anything.

use std::time::Duration;

use canbus_uds::{
    AuthenticationRequest, AuthenticationResponse, Comparison, DataPart, DataRecords, Definition,
    Dtc, DtcCode, DtcQuery, DtcReport, Event, EventRequest, FileRequest, FileResponse, FileUpload,
    IoControl, LinkControl, MemoryArea, Nrc, PeriodicRate, Proof, Protection, Request, Reset,
    Response, RoutineControl, SecuredMessage, Service, Session, SessionTiming, StatusMask,
    UdsError, scaling, snapshots,
};
use proptest::prelude::*;

fn code(raw: u32) -> DtcCode {
    DtcCode::new(raw).unwrap()
}

#[test]
#[allow(clippy::too_many_lines)] // a list
fn requests_have_the_bytes_of_the_standard() {
    let area = MemoryArea::new(0x1234, 0x10).with_lengths(2, 1);
    let certificate = AuthenticationRequest::VerifyCertificate {
        configuration: 0,
        certificate: vec![0xAA, 0xBB],
        challenge: vec![],
    };
    let comparison = Comparison {
        id: 0x0104,
        logic: 1,
        value: 0x5D,
        hysteresis: 0,
        signed: false,
        bits: 8,
        offset: 0x20,
    };
    let parts = vec![DataPart {
        id: 0x1234,
        position: 1,
        size: 2,
    }];
    let cases: Vec<(Request, &[u8])> = vec![
        (Request::SessionControl(Session::EXTENDED), &[0x10, 3]),
        (Request::EcuReset(Reset::HARD), &[0x11, 1]),
        (
            Request::ClearDtcs {
                group: DtcCode::ALL,
                memory: None,
            },
            &[0x14, 0xFF, 0xFF, 0xFF],
        ),
        (
            Request::ReadDtcs(DtcQuery::ByStatus(StatusMask::CONFIRMED)),
            &[0x19, 2, 8],
        ),
        (
            Request::ReadDtcs(DtcQuery::ExtendedData {
                code: code(0x12_3456),
                record: 0xFF,
            }),
            &[0x19, 6, 0x12, 0x34, 0x56, 0xFF],
        ),
        (
            Request::ReadData(vec![0xF190, 0x0102]),
            &[0x22, 0xF1, 0x90, 1, 2],
        ),
        (Request::ReadMemory(area), &[0x23, 0x12, 0x12, 0x34, 0x10]),
        (
            Request::SecurityAccess {
                level: 2,
                data: vec![0xAB, 0xCD],
            },
            &[0x27, 2, 0xAB, 0xCD],
        ),
        (
            Request::Authentication(certificate),
            &[0x29, 1, 0, 0, 2, 0xAA, 0xBB, 0, 0],
        ),
        (
            Request::ReadPeriodic {
                rate: PeriodicRate::FAST,
                ids: vec![0xE3, 0x24],
            },
            &[0x2A, 3, 0xE3, 0x24],
        ),
        (
            Request::DefineData(Definition::Data { id: 0xF301, parts }),
            &[0x2C, 1, 0xF3, 1, 0x12, 0x34, 1, 2],
        ),
        (
            Request::IoControl {
                id: 0x9B00,
                control: IoControl::ADJUST,
                data: vec![0x3C],
            },
            &[0x2F, 0x9B, 0, 3, 0x3C],
        ),
        (
            Request::RoutineControl {
                control: RoutineControl::START,
                id: 0x0201,
                data: vec![],
            },
            &[0x31, 1, 2, 1],
        ),
        (
            Request::RequestDownload {
                format: 0x11,
                area: MemoryArea::new(0x60_2000, 0xFFFF).with_lengths(3, 3),
            },
            &[0x34, 0x11, 0x33, 0x60, 0x20, 0, 0, 0xFF, 0xFF],
        ),
        (
            Request::FileTransfer(FileRequest::Add(
                FileUpload::new("a/b", 0xC350).with_format(0x11, 0x7530),
            )),
            &[
                0x38, 1, 0, 3, b'a', b'/', b'b', 0x11, 2, 0xC3, 0x50, 0x75, 0x30,
            ],
        ),
        (Request::TesterPresent, &[0x3E, 0]),
        (
            Request::ResponseOnEvent(
                EventRequest::new(Event::OnComparison(comparison)).with_response([0x22, 1, 4]),
            ),
            &[
                0x86, 7, 2, 1, 4, 1, 0, 0, 0, 0x5D, 0, 0x20, 0x20, 0x22, 1, 4,
            ],
        ),
        (
            Request::LinkControl(LinkControl::Verify(150_000)),
            &[0x87, 2, 2, 0x49, 0xF0],
        ),
    ];
    for (request, bytes) in cases {
        assert_eq!(request.encode().unwrap(), bytes, "{request:?}");
        assert_eq!(Request::decode(bytes).unwrap(), (request, false));
    }
}

#[test]
fn responses_have_the_bytes_of_the_standard() {
    let mut read = FileResponse::new(4, 0x0FFF);
    (read.size, read.compressed_size) = (0xC350, 0x7530);
    let cases: Vec<(Response, &[u8])> = vec![
        (
            Response::negative(Service::READ_DATA, Nrc::OUT_OF_RANGE),
            &[0x7F, 0x22, 0x31],
        ),
        (
            Response::SessionControl {
                session: Session::PROGRAMMING,
                timing: Some(SessionTiming {
                    p2: Duration::from_millis(50),
                    p2_extended: Duration::from_secs(5),
                }),
            },
            &[0x50, 2, 0, 50, 1, 0xF4],
        ),
        (
            Response::ReadDtcs(DtcReport::list(
                &DtcQuery::ByStatus(StatusMask::all()),
                StatusMask::all(),
                vec![Dtc::new(code(0x0A_9B17)).with_status(StatusMask::PENDING)],
            )),
            &[0x59, 2, 0xFF, 0x0A, 0x9B, 0x17, 4],
        ),
        (Response::ReadPeriodic, &[0x6A]),
        (
            Response::RequestDownload {
                max_block_len: 0x81,
            },
            &[0x74, 0x10, 0x81],
        ),
        (
            Response::FileTransfer(read),
            &[0x78, 4, 2, 0x0F, 0xFF, 0, 0, 2, 0xC3, 0x50, 0x75, 0x30],
        ),
    ];
    for (response, bytes) in cases {
        assert_eq!(response.encode().unwrap(), bytes, "{response:?}");
        assert_eq!(Response::decode(bytes).unwrap(), response);
    }
}

#[test]
fn messages_that_need_care_survive_a_round_trip() {
    let proof = Proof {
        algorithm: [7; 16],
        proof: vec![1, 2],
        challenge: vec![3],
        additional: vec![],
    };
    let areas = vec![MemoryArea::new(1, 2), MemoryArea::new(3, 4)];
    for request in [
        Request::Authentication(AuthenticationRequest::AnswerChallengeBoth(proof)),
        Request::DefineData(Definition::Memory { id: 0xF300, areas }),
        Request::DefineData(Definition::Clear { id: None }),
        Request::ResponseOnEvent(EventRequest::new(Event::Clear).stored()),
        Request::Secured(SecuredMessage {
            protection: Protection::REQUEST | Protection::SIGNED,
            algorithm: 1,
            counter: 9,
            message: vec![0x22, 1, 2],
            signature: vec![5; 8],
        }),
    ] {
        let bytes = request.encode().unwrap();
        assert_eq!(Request::decode(&bytes).unwrap().0, request);
    }
    for task in 0..=8 {
        let mut response = AuthenticationResponse::new(task, 0x11);
        if task == 2 {
            response.certificate = vec![1; 300];
        }
        let response = Response::Authentication(response);
        let bytes = response.encode().unwrap();
        assert_eq!(Response::decode(&bytes).unwrap(), response);
    }
}

#[test]
fn the_bit_for_no_response_is_only_for_services_that_have_it() {
    let request = Request::TesterPresent;
    let bytes = request.encode_without_response().unwrap();
    assert_eq!(bytes, [0x3E, 0x80]);
    assert_eq!(Request::decode(&bytes).unwrap(), (request, true));
    let request = Request::ReadData(vec![1]);
    let result = request.encode_without_response();
    assert!(matches!(result, Err(UdsError::Invalid(_))));
}

#[test]
fn requests_with_impossible_values_are_refused() {
    for request in [
        Request::ReadData(vec![]),
        Request::EcuReset(Reset(0x81)),
        Request::ReadMemory(MemoryArea::new(0x1_0000, 1).with_lengths(2, 1)),
        Request::ReadMemory(MemoryArea::new(1, 1).with_lengths(0, 1)),
        Request::ReadMemory(MemoryArea::new(1, 1).with_lengths(17, 1)),
        Request::WriteMemory {
            area: MemoryArea::new(0, 3),
            data: vec![1],
        },
        Request::LinkControl(LinkControl::Verify(0x0100_0000)),
        Request::FileTransfer(FileRequest::Delete { path: "ä".into() }),
        Request::DefineData(Definition::Memory {
            id: 1,
            areas: vec![
                MemoryArea::new(1, 1),
                MemoryArea::new(1, 1).with_lengths(2, 2),
            ],
        }),
    ] {
        let result = request.encode();
        assert!(
            matches!(result, Err(UdsError::Invalid(_))),
            "{request:?}: {result:?}"
        );
    }
}

#[test]
fn truncated_and_too_long_messages_are_refused() {
    for bytes in [
        &[][..],
        &[0x10],
        &[0x10, 1, 2],
        &[0x22, 1],
        &[0x22, 1, 2, 3],
        &[0x23, 0x44, 0, 0],
        &[0x23, 0x04, 0, 0, 0, 0],
        &[0x3D, 0x11, 0, 2, 1],
    ] {
        assert!(Request::decode(bytes).is_err(), "{bytes:02X?}");
    }
    for bytes in [
        &[][..],
        &[0x7F, 0x22],
        &[0x22, 1, 2],
        &[0x50, 1, 0],
        &[0x62, 1],
        &[0x74, 0x20, 1],
        &[0x74, 0x00],
        &[
            0x74, 0xF0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
        ],
    ] {
        assert!(Response::decode(bytes).is_err(), "{bytes:02X?}");
    }
}

#[test]
fn records_are_split_with_their_lengths() {
    let records = DataRecords::new([(1, &[1, 2][..]), (2, &[3])]);
    let length = |id| (id == 1).then_some(2);
    let split = records.split(&[1, 2], length).unwrap();
    assert_eq!(split, [(1, vec![1, 2]), (2, vec![3])]);
    assert!(records.split(&[2, 1], length).is_err());
    assert!(matches!(
        records.split(&[1, 2], |_| None),
        Err(UdsError::Invalid(_))
    ));

    let bytes = [1, 2, 0xF1, 0x90, 7, 0x01, 0x02, 8, 9, 2, 0];
    let split = snapshots(&bytes, |id| Some(if id == 0x0102 { 2 } else { 1 })).unwrap();
    assert_eq!(split[0].values, [(0xF190, vec![7]), (0x0102, vec![8, 9])]);
    assert_eq!((split[1].record, split[1].values.len()), (2, 0));

    // The standard's example: a number of 2 bytes, a formula and a unit.
    let split = scaling(&[0x01, 0x95, 0, 0xE0, 0x4B, 0, 0x1E, 0xA1, 0x30]).unwrap();
    assert_eq!((split[0].kind, split[0].length), (0, 1));
    assert_eq!(split[1].extension, [0, 0xE0, 0x4B, 0, 0x1E]);
    assert_eq!(split[2].extension, [0x30]);
}

fn anything() -> impl Strategy<Value = Vec<u8>> {
    // Mostly with a service that exists.
    let services = prop::sample::select(vec![
        0x10, 0x11, 0x14, 0x19, 0x22, 0x23, 0x24, 0x27, 0x28, 0x29, 0x2A, 0x2C, 0x2E, 0x2F, 0x31,
        0x34, 0x35, 0x36, 0x37, 0x38, 0x3D, 0x3E, 0x84, 0x85, 0x86, 0x87_u8,
    ]);
    let small = prop::collection::vec(prop_oneof![0_u8..9, any::<u8>()], 0..40);
    prop_oneof![
        prop::collection::vec(any::<u8>(), 0..40),
        (services, any::<bool>(), small).prop_map(|(service, response, mut data)| {
            data.insert(0, if response { service | 0x40 } else { service });
            data
        }),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(20_000))]

    #[test]
    fn any_request_that_can_be_read_can_be_written(bytes in anything()) {
        if let Ok((request, suppressed)) = Request::decode(&bytes) {
            // Not always the same bytes: numbers can have zeros before them.
            if let Ok(encoded) = request.encode() {
                prop_assert_eq!(Request::decode(&encoded).unwrap().0, request.clone());
                if suppressed {
                    let encoded = request.encode_without_response().unwrap();
                    prop_assert_eq!(Request::decode(&encoded).unwrap(), (request, true));
                }
            }
        }
    }

    #[test]
    fn any_response_that_can_be_read_can_be_written(bytes in anything()) {
        if let Ok(response) = Response::decode(&bytes) {
            if let Ok(encoded) = response.encode() {
                prop_assert_eq!(Response::decode(&encoded).unwrap(), response);
            }
        }
    }

    #[test]
    fn helpers_take_any_bytes(bytes in prop::collection::vec(any::<u8>(), 0..60)) {
        let _ = scaling(&bytes);
        let _ = snapshots(&bytes, |id| Some(usize::from(id) % 5));
        let _ = canbus_uds::extended_data(&bytes, |record| Some(usize::from(record) % 5));
    }

}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(3_000))]

    #[test]
    fn a_server_takes_any_requests(
        requests in prop::collection::vec((anything(), any::<bool>(), 0_u64..3000), 1..30),
    ) {
        let mut server = canbus_uds::Server::new()
            .with_data(0xF190, canbus_uds::DataItem::new([1, 2]).writable())
            .with_memory(0, vec![0; 64])
            .with_file("a", [1, 2, 3])
            .with_security([1, 2], |_, seed| seed.to_vec())
            .with_authentication(|_, _, _| true);
        let mut now = Duration::ZERO;
        for (request, functional, wait) in requests {
            now += Duration::from_millis(wait);
            server.on_request(&request, functional, now);
            for _ in 0..10 {
                let Some(answer) = server.poll_transmit(now) else { break };
                prop_assert!(Response::decode(&answer).is_ok(), "{:02X?}", answer);
            }
        }
    }
}
