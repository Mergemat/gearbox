use anyhow::{Result, bail};

use super::{Crawler, Modifier};
use crate::material::MaterialIds;
use crate::packs::path_key;

impl Crawler<'_> {
    pub(super) fn crystal_material(&mut self, path: &str) -> Result<[u8; 2]> {
        let key = path_key(path);
        if let Some((_, &(surface, gameplay))) =
            self.cat.index.materials.iter().find(|(p, _)| path_key(p) == key)
        {
            return Ok([surface, gameplay]);
        }
        let buf = self.set.read_path(path)?;
        let head = crate::unpack::parse_head(&buf)
            .ok_or_else(|| anyhow::anyhow!("truncated crystal material {path}"))??;
        let ids = match head.class_id {
            0x09079000 => crate::material::material_ids(&buf)?,
            0x090fd000 => crate::material::user_material(&buf, head.body_start)?.ids,
            class => bail!("crystal material {path} class {class:#x}"),
        };
        self.cat.index.materials.insert(path.to_owned(), (ids.surface, ids.gameplay));
        Ok([ids.surface, ids.gameplay])
    }

    pub(super) fn material(&mut self, path: &str) {
        if self.cat.index.materials.contains_key(path) {
            return;
        }
        match self.set.read_path(path).and_then(|b| crate::material::material_ids(&b)) {
            Ok(MaterialIds { surface, gameplay }) => {
                self.cat.index.materials.insert(path.to_string(), (surface, gameplay));
            }
            Err(e) => self.cat.index.errors.push(format!("{path}: {e}")),
        }
    }

    pub(super) fn modifier(&mut self, path: &str) {
        if self.cat.index.modifiers.contains_key(path) || !self.seen_modifiers.insert(path.to_owned()) {
            return;
        }
        let result = (|| {
            let m = crate::material::modifier(&self.set.read_path(path)?, path)?;
            self.store_modifier(path, m)
        })();
        if let Err(e) = result {
            self.cat.index.errors.push(format!("{path}: {e}"));
        }
    }

    pub(super) fn store_modifier(&mut self, path: &str, source: crate::material::Modifier) -> Result<()> {
        let skinned = match &source.skin {
            Some(skin) => crate::material::skin_materials(&self.set.read_path(skin)?)?,
            None => source.inline_skinned,
        };
        let modifier = Modifier { skin: source.skin, folder: source.folder, skinned };
        let replacements: Vec<_> = modifier
            .skinned
            .iter()
            .filter_map(|(_, path)| {
                crate::material::replacement(path, &modifier.folder, None, &modifier.skinned)
            })
            .collect();
        self.cat.index.modifiers.insert(path.to_string(), modifier);
        for replacement in replacements {
            if self.set.class_of(&replacement).is_some() {
                self.material(&replacement);
            }
        }
        Ok(())
    }
}
