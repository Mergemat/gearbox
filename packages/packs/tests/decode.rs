use gearbox_gbx::reader::FACADE;
use gearbox_packs::{embedded, material, tuning, unpack};

const TUNINGS: u32 = 0x090ec000;
const TUNING: u32 = 0x090ed000;

fn archive(words: &[u32]) -> Vec<u8> {
    let mut file = b"GBX\x06\0BUUR".to_vec();
    file.extend([TUNINGS, 0, 3, 0, TUNINGS, 10].into_iter().flat_map(u32::to_le_bytes));
    file.extend(words.iter().copied().flat_map(u32::to_le_bytes));
    file
}

#[test]
fn gravity_changes_apply_in_archive_order_to_one_tuning_at_a_time() {
    let file = archive(&[
        2,
        1,
        TUNING,
        0x090ed005,
        8.0f32.to_bits(),
        0x090ed01d,
        4.0f32.to_bits(),
        0,
        FACADE,
        2,
        TUNING,
        0x090ed005,
        6.0f32.to_bits(),
        FACADE,
        1,
        FACADE,
    ]);
    let cars = tuning::decode(&file).unwrap();
    assert_eq!(cars.active, 1);
    assert_eq!(cars.tunings[0].ground_gravity, 8.0);
    assert_eq!(cars.tunings[0].air_gravity, 4.0);
    assert_eq!(cars.tunings[1].ground_gravity, 6.0);
    assert_eq!(cars.tunings[1].air_gravity, 6.0);
    assert!(cars.fluid(0).is_ok());
    assert!(cars.fluid(2).is_err());
}

#[test]
fn truncated_or_inconsistent_tuning_archives_are_rejected() {
    let file = archive(&[1, 1, TUNING, FACADE, 0, FACADE]);
    for end in 0..file.len() {
        assert!(tuning::decode(&file[..end]).is_err(), "prefix of {end} bytes");
    }
    assert!(tuning::decode(&file).is_ok());
    assert!(tuning::decode(&archive(&[1, 1, TUNING, FACADE, 1, FACADE])).is_err());
    assert!(tuning::decode(&archive(&[1, u32::MAX, TUNING, FACADE, 0, FACADE])).is_err());
    assert!(tuning::decode(&archive(&[2, 1, TUNING, FACADE, 1, TUNING, FACADE, 0, FACADE])).is_err());
    assert!(tuning::decode(&archive(&[1, 1, TUNING, 0x0915f000, 0, FACADE, 0, FACADE])).is_err());
}

#[test]
fn embedded_headers_and_body_lengths_are_checked() {
    let mut file = archive(&[]);
    for end in 0..25 {
        assert!(embedded::plain_gbx(&file[..end]).is_err(), "prefix of {end} bytes");
    }
    assert_eq!(embedded::plain_gbx(&file).unwrap(), file);
    file[7] = b'?';
    assert!(embedded::plain_gbx(&file).is_err());
    file[7] = b'C';
    assert!(embedded::plain_gbx(&file).is_err());
}

#[test]
fn material_chunk_requires_both_ids() {
    let mut chunk = 0x09079017u32.to_le_bytes().to_vec();
    chunk.extend(1u32.to_le_bytes());
    chunk.extend([17, 42]);
    for end in 0..chunk.len() {
        assert!(material::material_ids(&chunk[..end]).is_err());
    }
    assert_eq!(material::material_ids(&chunk).unwrap(), material::MaterialIds { surface: 17, gameplay: 42 });
}

#[test]
fn legacy_class_ids_are_recognized_but_chunk_ids_are_not() {
    assert!(unpack::is_class(TUNING));
    assert!(unpack::is_class(0x0a029000));
    assert!(!unpack::is_class(TUNING + 1));
    assert!(!unpack::is_class(0xfffff000));
}
