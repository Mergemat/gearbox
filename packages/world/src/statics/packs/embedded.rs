use super::environment;
use gearbox_packs::{assets::Assets, catalog::custom_block_name};

pub fn add_map_items(
    assets: &mut Assets,
    map: &gearbox_gbx::Map,
    packs: &gearbox_packs::packs::PackSet,
) -> Vec<String> {
    let mut errors = add_embedded_items(assets, map, packs);
    if let Err(error) = add_block_triggers(assets, map, packs) {
        errors.push(format!("block triggers: {error:#}"));
    }
    errors
}

fn add_embedded_items(
    assets: &mut Assets,
    map: &gearbox_gbx::Map,
    packs: &gearbox_packs::packs::PackSet,
) -> Vec<String> {
    let items: Vec<(String, String)> =
        map.embedded.files.iter().filter_map(|f| Some((f.model_path()?, f.path.clone()))).collect();
    if items.is_empty() {
        return Vec::new();
    }
    let files = gearbox_packs::embedded::Files::new(
        map.embedded.files.iter().map(|file| (file.path.as_str(), file.data.as_slice())),
        packs,
    );
    let mut catalog =
        gearbox_packs::catalog::crawl_embedded(&files, &items, &assets.index, assets.surface_count());
    for file in &map.embedded.files {
        let Some(name) = file.item_model.as_ref().and_then(|model| model.ident[0].as_ref()) else { continue };
        let Some(path) = file.model_path() else { continue };
        if let Some(item) = catalog.index.items.get(&path).cloned() {
            catalog.index.items.entry(name.clone()).or_insert(item);
        }
        if let Some(block) = catalog.index.custom_blocks.get(&custom_block_name(&path)).cloned() {
            catalog.index.custom_blocks.entry(custom_block_name(name)).or_insert(block);
        }
    }
    custom_block_gates(&mut catalog, map);
    let errors = catalog.index.errors.clone();
    assets.add_catalog(catalog);
    errors
}

fn custom_block_gates(catalog: &mut gearbox_packs::catalog::Catalog, map: &gearbox_gbx::Map) {
    use gearbox_packs::catalog::{Ent, EntModel, Prefab};
    let mut prefabs = Vec::new();
    for (name, block) in &mut catalog.index.custom_blocks {
        let Some(block) = block else { continue };
        let Some(map_block) = map.blocks.iter().find(|block| block.name.eq_ignore_ascii_case(name)) else {
            continue;
        };
        if map_block.waypoint.is_some() || block.waypoint.is_some() {
            continue;
        }
        for variant in &mut block.variants {
            let Some(shape) = variant.waypoint_trigger_surface.take() else { continue };
            variant.waypoint_trigger = None;
            for (group, mobils) in variant.mobils.iter_mut().enumerate() {
                for (mobil, mobil_model) in mobils.iter_mut().enumerate() {
                    let Some(original) = mobil_model.prefab.take() else { continue };
                    let key = format!("{name}#gate-{}-{}-{group}-{mobil}", variant.ground, variant.index);
                    let ent = |model| Ent {
                        model,
                        rotation: [0.0, 0.0, 0.0, 1.0],
                        position: [0.0; 3],
                        params_class: None,
                        name: String::new(),
                    };
                    let prefab = Prefab {
                        ents: vec![
                            ent(EntModel::Prefab(original)),
                            ent(EntModel::BlockTrigger { waypoint: None, shape }),
                        ],
                    };
                    prefabs.push((key.clone(), prefab));
                    mobil_model.prefab = Some(key);
                }
            }
        }
    }
    catalog.index.prefabs.extend(prefabs);
}

fn add_block_triggers(
    assets: &mut Assets,
    map: &gearbox_gbx::Map,
    packs: &gearbox_packs::packs::PackSet,
) -> anyhow::Result<()> {
    let env = environment(map).map_err(anyhow::Error::msg)?;
    let mut seen = std::collections::HashSet::new();
    let mut blocks = Vec::new();
    for block in map.blocks.iter().chain(&map.baked_blocks) {
        if assets.index.custom_blocks.contains_key(&block.name.to_ascii_lowercase()) {
            continue;
        }
        let Some(info) = assets.block_in(&block.name, env).block() else { continue };
        if !seen.insert(info.path.clone()) {
            continue;
        }
        let waypoint = crate::gameplay::block_waypoint(block, assets, env)
            .map(|tag| match tag.as_str() {
                "Spawn" => Ok(0),
                "Goal" => Ok(1),
                "Checkpoint" => Ok(2),
                "StartFinish" => Ok(4),
                _ => anyhow::bail!("legacy block waypoint {tag} on {}", block.name),
            })
            .transpose()?;
        blocks.push((info, waypoint));
    }
    let catalog = gearbox_packs::block_triggers::load(packs, &blocks, assets.surface_count())?;
    assets.add_catalog(catalog);
    Ok(())
}
