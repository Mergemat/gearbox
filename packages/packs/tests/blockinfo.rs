use gearbox_packs::blockinfo::{BlockInfo, VariantKind, read_block_info};

fn archive(path: &str) -> Vec<u8> {
    let set = gearbox_packs::install::Game::locate(None).unwrap().open().unwrap();
    set.read_path(path).unwrap()
}

fn block(path: &str) -> BlockInfo {
    let buf = archive(path);
    let l = gearbox_packs::nodes::layout(&buf).unwrap();
    read_block_info(&buf, &l, path).unwrap()
}

fn variant(b: &BlockInfo, kind: VariantKind, index: usize) -> &gearbox_packs::blockinfo::Variant {
    b.variants.iter().find(|v| v.kind == kind && v.index == index).unwrap()
}

#[test]
#[ignore = "requires a local Trackmania installation"]
fn pillar_with_a_nested_symmetrical_block_info() {
    let b = block(
        "Stadium\\GameCtnBlockInfo\\GameCtnBlockInfoPillar\\TrackWallChicaneX2LeftPillar.EDClassic.Gbx",
    );
    assert_eq!(b.variants.len(), 4);
    assert_eq!(variant(&b, VariantKind::Ground, 0).units, [[0, 0, 0], [0, 0, 1], [1, 0, 0], [1, 0, 1]]);
    assert_eq!(variant(&b, VariantKind::Air, 1).units, [[0, 0, 0], [1, 0, 0], [1, 0, 1], [0, 0, 1]]);
    assert_eq!(variant(&b, VariantKind::Air, 0).mobils.len(), 8);
    assert_eq!(variant(&b, VariantKind::Ground, 1).mobils.len(), 1);
}

#[test]
#[ignore = "requires a local Trackmania installation"]
fn free_clip_type_and_mobil_offset() {
    let b =
        block("Stadium\\GameCtnBlockInfo\\GameCtnBlockInfoClip\\PlatformWallStraightFCTRacing.EDClip.Gbx");
    assert_eq!(b.clip_type, 2);
    let air = variant(&b, VariantKind::Air, 0);
    assert_eq!(air.units, [[0, 0, 0]]);
    let m = &air.mobils[0][0];
    assert_eq!((m.geom_translation, m.geom_rotation), (Some([0.0, 32.0, 0.0]), Some([90.0, 0.0, 0.0])));
    assert!(variant(&b, VariantKind::Ground, 0).units.is_empty());
}

#[test]
#[ignore = "requires a local Trackmania installation"]
fn clip_mirror_image() {
    let b = block(
        "GreenCoast\\GameCtnBlockInfo\\GameCtnBlockInfoClip\\Stadium\\DecoWallSlope2End2VFCRight.EDVerticalClip.Gbx",
    );
    assert_eq!(b.symmetrical_clip.as_deref(), Some("DecoWallSlope2End2VFCLeft"));
    let b =
        block("Stadium\\GameCtnBlockInfo\\GameCtnBlockInfoClip\\PlatformWallStraightFCTRacing.EDClip.Gbx");
    assert_eq!(b.symmetrical_clip.as_deref(), Some("PlatformWallStraightFCB"));
}

#[test]
#[ignore = "requires a local Trackmania installation"]
fn block_collector_id_differs_from_filename() {
    let b = block("Stadium\\GameCtnBlockInfo\\GameCtnBlockInfoClassic\\GateSpecialBoost2.EDClassic.Gbx");
    assert_eq!(b.name.as_deref(), Some("GateSpecialBoost2Oriented"));
    let b = block(
        "Stadium\\GameCtnBlockInfo\\GameCtnBlockInfoClassic\\Deprecated\\GateSpecialBoost2.EDClassic.Gbx",
    );
    assert_eq!(b.name.as_deref(), Some("GateSpecialBoost2"));
}

#[test]
#[ignore = "requires a local Trackmania installation"]
fn nested_pillar_variants_do_not_supply_water() {
    let path =
        "Stadium\\GameCtnBlockInfo\\GameCtnBlockInfoPillar\\TrackWallChicaneX2LeftPillar.EDClassic.Gbx";
    let buf = archive(path);
    for ground in [false, true] {
        for index in 0..2 {
            assert!(gearbox_packs::map_model::water_volumes(&buf, path, ground, index).unwrap().is_empty());
        }
    }
}
