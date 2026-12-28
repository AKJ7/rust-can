//! Property tests: frames built from valid input keep it, and agree with their
//! `embedded-can` view.

use canbus_core::frame::{CLASSIC_MAX_LEN, FD_MAX_LEN, XL_MAX_LEN, fd_padded_len};
use canbus_core::{
    DataFrame, ExtendedId, FdFrame, Frame, Id, IdExt, RemoteFrame, StandardId, XlFrame,
};
use embedded_can::Frame as EFrame;
use proptest::prelude::*;

fn any_id() -> impl Strategy<Value = Id> {
    prop_oneof![
        (0..=0x7FFu16).prop_map(|r| Id::Standard(StandardId::new(r).unwrap())),
        (0..=0x1FFF_FFFFu32).prop_map(|r| Id::Extended(ExtendedId::new(r).unwrap())),
    ]
}

proptest! {
    #[test]
    fn data_frames(id in any_id(), data in prop::collection::vec(any::<u8>(), 0..=CLASSIC_MAX_LEN)) {
        let f = DataFrame::new(id, &data).unwrap();
        prop_assert_eq!(f.id(), id);
        prop_assert_eq!(f.data(), &data[..]);

        prop_assert_eq!(EFrame::id(&f), id);
        prop_assert_eq!(EFrame::dlc(&f), data.len());
        prop_assert_eq!(EFrame::data(&f), &data[..]);
        prop_assert_eq!(EFrame::is_extended(&f), id.is_extended());
        prop_assert!(!EFrame::is_remote_frame(&f));

        let via_trait = <DataFrame as embedded_can::Frame>::new(id, &data).unwrap();
        prop_assert_eq!(via_trait, f);
        let frame = Frame::from(f);
        prop_assert_eq!(frame.data(), &data[..]);
    }

    #[test]
    fn oversized_data_frames(id in any_id(), len in CLASSIC_MAX_LEN + 1..100) {
        prop_assert!(DataFrame::new(id, &vec![0; len]).is_err());
        prop_assert!(<DataFrame as embedded_can::Frame>::new(id, &vec![0; len]).is_none());
    }

    #[test]
    fn remote_frames(id in any_id(), dlc in 0..=8u8) {
        let f = RemoteFrame::new(id, dlc).unwrap();
        let via_trait = <RemoteFrame as embedded_can::Frame>::new_remote(id, dlc.into()).unwrap();
        prop_assert_eq!(via_trait, f);
        prop_assert_eq!(embedded_can::Frame::dlc(&f), usize::from(dlc));
        prop_assert!(embedded_can::Frame::is_remote_frame(&f));
        prop_assert_eq!(Frame::from(f).dlc(), Some(dlc));
    }

    #[test]
    fn fd_frames(id in any_id(), data in prop::collection::vec(any::<u8>(), 0..=FD_MAX_LEN), brs: bool, esi: bool) {
        let f = FdFrame::new(id, &data).unwrap().with_brs(brs).with_esi(esi);
        let padded = fd_padded_len(data.len()).unwrap();
        prop_assert_eq!(f.len(), padded);
        prop_assert_eq!(&f.data()[..data.len()], &data[..]);
        prop_assert!(f.data()[data.len()..].iter().all(|&b| b == 0));
        prop_assert_eq!((f.brs(), f.esi()), (brs, esi));
        prop_assert_eq!(canbus_core::frame::dlc_to_len(f.dlc()), Some(padded));
    }

    #[test]
    fn xl_frames(priority in 0..=0x7FFu16, len in 1..=XL_MAX_LEN, sdt: u8, vcid: u8, af: u32, sec: bool, rrs: bool) {
        let data: Vec<u8> = (0..len).map(|i| i.to_le_bytes()[0]).collect();
        let f = XlFrame::new(priority, &data).unwrap().with_sdt(sdt).with_vcid(vcid).with_af(af);
        let f = f.with_sec(sec).with_rrs(rrs);
        prop_assert_eq!(f.data(), &data[..]);
        prop_assert_eq!((f.priority(), f.sdt(), f.vcid(), f.af()), (priority, sdt, vcid, af));
        prop_assert_eq!((f.sec(), f.rrs()), (sec, rrs));
    }
}
