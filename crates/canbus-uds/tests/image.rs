//! Files with images.

use canbus_uds::{Image, UdsError};

const HEX: &str = "\
:020000040800F2
:10010000214601360121470136007EFE09D2190140
:100110002146017E17C20001FF5F16002148011928
:0400000508000101ED
:00000001FF
";

#[test]
fn intel_hex_is_read() {
    let image = Image::parse(HEX).unwrap();
    assert_eq!(image.segments().len(), 1);
    assert_eq!(image.segments()[0].address, 0x0800_0100);
    assert_eq!((image.size(), image.start()), (32, Some(0x0800_0101)));
    assert_eq!(image.segments()[0].data[..3], [0x21, 0x46, 0x01]);
}

#[test]
fn srecords_are_read() {
    let text = "S00F000068656C6C6F202020202000003C\n\
        S11F00007C0802A6900100049421FFF07C6C1B787C8C23783C6000003863000026\n\
        S11F001C4BFFFFE5398000007D83637880010014382100107C0803A64E800020E9\n\
        S5030002FA\nS9030000FC\n";
    let image = Image::parse(text).unwrap();
    assert_eq!((image.segments().len(), image.size()), (1, 56));
    assert_eq!(image.start(), Some(0));
    let image = Image::parse("S30812345678AABBCCB2\nS70512345678E6\n");
    let image = image.unwrap();
    assert_eq!(image.segments()[0].address, 0x1234_5678);
}

#[test]
fn damaged_files_name_the_line() {
    let line = |text: &str| match Image::parse(text) {
        Err(UdsError::Malformed(e)) => e,
        other => panic!("{other:?}"),
    };
    assert!(line(&HEX.replace("F2\n", "F3\n")).starts_with("line 1: its checksum"));
    assert!(line(&HEX.replace(":10011", ":0F011")).starts_with("line 3: its length"));
    assert!(line(&HEX.replace(":00000001FF", "")).contains("end of the file"));
    assert!(line(&format!("{HEX}{HEX}")).starts_with("line 6: there is more"));
    assert!(line(":ä").starts_with("line 1"));
    assert!(line("S1ä").starts_with("line 1"));
    assert!(line("S5030002FA").contains("number of records"));
    assert!(line("hello").contains("neither"));
    assert!(line("").contains("neither"));
}

#[test]
fn overlapping_data_is_refused() {
    let part = |address, size| (address, vec![0; size]);
    assert!(Image::new([part(0, 4), part(3, 1)]).is_err());
    assert!(Image::new([part(3, 1), part(3, 1)]).is_err());
    assert!(Image::new([part(u64::MAX, 2)]).is_err());
    let image = Image::new([part(8, 2), part(0, 4), part(4, 2)]).unwrap();
    assert_eq!(image.segments().len(), 2);
    let image = image.fill_gaps(2, 0xFF);
    assert_eq!(
        image.segments()[0].data,
        [0, 0, 0, 0, 0, 0, 0xFF, 0xFF, 0, 0]
    );
}
