use gearbox_gbx::{Container, Map, map::MapHeader};

const SIMPLE: &[u8] = include_bytes!("../../../tests/golden/maps/pf-353727.Map.Gbx");
const PLASTIC: &[u8] = include_bytes!("../../../tests/golden/maps/pf-364816.Map.Gbx");

#[test]
fn bundled_map_headers_match_full_parses_without_needing_the_body() {
    for (file, name, blocks, baked, time) in
        [(SIMPLE, "Simple 22", 13, 2355, 10218), (PLASTIC, "PLASTIC WIGGLES", 48, 2598, 16575)]
    {
        let container = Container::parse(file).unwrap();
        let prefix = &file[..container.body_at];
        let header = MapHeader::read(prefix).unwrap();
        assert_eq!(header.name.as_deref(), Some(name));
        assert_eq!(header.author_time_ms, Some(time));
        assert!(Container::parse(prefix).is_err());
        let map = Map::parse(file).unwrap();
        assert_eq!(header.name, map.name);
        assert_eq!(header.uid, map.uid);
        assert_eq!(header.author_login, map.author);
        assert_eq!(map.author_time_ms, Some(time as i32));
        assert_eq!((map.blocks.len(), map.baked_blocks.len()), (blocks, baked));
    }
}

#[test]
fn free_finish_retains_its_transform_and_waypoint() {
    let map = Map::parse(SIMPLE).unwrap();
    let mut free = map.blocks.iter().filter(|b| b.is_free());
    let finish = free.next().unwrap();
    assert!(free.next().is_none());
    assert_eq!(finish.name, "GateFinish");
    assert_eq!(finish.free.unwrap().0, [706.0, 8.0, 704.0]);
    assert_eq!(finish.waypoint.as_ref().unwrap().tag.as_deref(), Some("Goal"));
}

#[test]
fn declared_body_size_must_match_decompressed_bytes() {
    let at = Container::parse(PLASTIC).unwrap().body_at;
    let mut file = PLASTIC.to_vec();
    file[at] ^= 1;
    assert!(Container::parse(&file).is_err());
}
