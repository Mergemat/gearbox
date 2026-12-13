use crate::statics::items::{ItemSpec, Kind};
use crate::statics::mapworld::Placed;
use crate::statics::packs::PackSource;
use anyhow::{Result, ensure};

#[derive(Default)]
struct Built {
    items: Vec<ItemSpec>,
    gaps: Vec<String>,
}

impl Built {
    fn push(&mut self, mut items: Vec<ItemSpec>, waypoint: Option<u32>) {
        for item in &mut items {
            if let Kind::Waypoint(id) = &mut item.kind {
                *id = waypoint;
            }
        }
        self.items.extend(items);
    }
}

pub(crate) fn static_items<'a>(
    map: &gearbox_gbx::Map,
    assets: &'a super::MapAssets<'_>,
) -> Result<(PackSource<'a>, Vec<ItemSpec>)> {
    let mut src = PackSource::for_map(assets, map)?;
    let mut out = Built::default();
    let blocks = map.blocks.iter().chain(&map.baked_blocks);
    let mut waypoint_ids = 0u32..;
    for (i, (block, placed)) in blocks.zip(crate::statics::mapworld::blocks(map, &mut src)?).enumerate() {
        let has_waypoint =
            i < map.blocks.len() && crate::gameplay::block_waypoint(block, src.assets, &src.env).is_some();
        let waypoint = if has_waypoint { waypoint_ids.next() } else { None };
        match placed {
            Placed::Items(items) => out.push(items, waypoint),
            Placed::Hidden => {}
            Placed::UnknownModel(why) => {
                out.gaps.push(format!("block {} at {:?}: unknown model ({why})", block.name, block.coord));
            }
        }
    }
    let item_waypoints = crate::statics::item_waypoint_tags(map, src.assets, assets.packs)?;
    for ((item, result), tag) in
        map.items.iter().zip(crate::statics::anchored::items(map, &mut src)).zip(item_waypoints)
    {
        let waypoint = tag.and_then(|_| waypoint_ids.next());
        match result {
            Ok(items) => out.push(items, waypoint),
            Err(e) => out.gaps.push(format!("item {:?}: {e}", item.model)),
        }
    }
    match crate::statics::decoration::items(map, &mut src) {
        Ok(items) => out.items.extend(items),
        Err(e) => out.gaps.push(format!("decoration: {e}")),
    }
    ensure!(out.gaps.is_empty(), "map objects incomplete: {}", out.gaps.join("; "));
    Ok((src, out.items))
}
