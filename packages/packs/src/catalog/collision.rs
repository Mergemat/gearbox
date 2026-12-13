use anyhow::{Result, bail, ensure};
use gearbox_gbx::reader::Reader;

use super::{Crawler, EntModel};
use crate::packs::path_key;
use crate::prefab::{Ctx, NodeLink, StaticObject};
use crate::surface::Surface;
use crate::unpack::GbxHead;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum MeshCollision {
    Generated,
    Ignored,
}

#[derive(Clone)]
pub(super) enum StaticFile {
    Model(EntModel),
    Mesh { mesh: NodeLink<usize>, head: GbxHead, generated: Option<EntModel> },
}

fn generates_mesh_collision(so: &StaticObject) -> bool {
    so.mesh_collidable && matches!(so.shape, NodeLink::Null) && so.mesh != NodeLink::Null
}

fn with_source(mut model: EntModel, path: &str) -> EntModel {
    if let EntModel::Static { source, .. } = &mut model {
        *source = Some(path.to_string());
    }
    model
}

impl Crawler<'_> {
    fn read_collision<T>(
        &self,
        path: &str,
        class: u32,
        decode: impl FnOnce(&Ctx<'_>, &mut Reader<'_>) -> Result<T>,
    ) -> Result<(T, GbxHead)> {
        let (buf, layout) = self.read(path)?;
        ensure!(
            layout.head.class_id == class,
            "expected collision class {class:#010x}, got {:#010x}",
            layout.head.class_id
        );
        let ctx = Ctx { buf: &buf, layout: &layout, path };
        let mut reader = Reader::new(&buf);
        reader.skip(layout.head.body_start)?;
        Ok((decode(&ctx, &mut reader)?, layout.head))
    }

    pub(super) fn shape_file(&mut self, path: &str) -> Option<usize> {
        if let Some(&id) = self.shape_files.get(&path_key(path)) {
            return id;
        }
        let id = match self.read_collision(path, 0x0900c000, |ctx, r| ctx.surface(r)) {
            Ok((surface, head)) => Some(self.add_surface(surface, path.to_owned(), &head, path)),
            Err(e) => {
                self.cat.index.errors.push(format!("{path}: {e}"));
                None
            }
        };
        self.shape_files.insert(path_key(path), id);
        id
    }

    pub(super) fn static_object(
        &mut self,
        so: StaticObject,
        owner: &str,
        head: &GbxHead,
        source: String,
        collision: MeshCollision,
    ) -> EntModel {
        if generates_mesh_collision(&so) {
            return match collision {
                MeshCollision::Generated => self.mesh_static(owner, so.mesh, head, source),
                MeshCollision::Ignored => EntModel::None,
            };
        }
        let shape = match so.shape {
            NodeLink::Inline(s) => Some(self.add_surface(s, source, head, owner)),
            NodeLink::External(p) => self.shape_file(&p),
            NodeLink::Earlier(index) => {
                let result = self.inline_surface(owner, index);
                match result {
                    Ok(s) => Some(self.add_surface(s, source, head, owner)),
                    Err(e) => {
                        self.cat.index.errors.push(format!("{owner}: {e:#}"));
                        None
                    }
                }
            }
            NodeLink::Null => return EntModel::None,
        };
        EntModel::Static { shape, mesh_collidable: so.mesh_collidable, source: None }
    }

    fn mesh_static(
        &mut self,
        owner: &str,
        mesh: NodeLink<usize>,
        head: &GbxHead,
        source: String,
    ) -> EntModel {
        let shape = match self.mesh_collision(owner, mesh) {
            Ok(s) if s.surf.is_some() => Some(self.add_surface(s, source, head, owner)),
            Ok(_) => return EntModel::None,
            Err(e) => {
                self.cat.index.errors.push(format!("{owner}: mesh collision: {e:#}"));
                None
            }
        };
        EntModel::Static { shape, mesh_collidable: true, source: None }
    }

    pub(super) fn inline_surface(&self, path: &str, index: u32) -> Result<Surface> {
        let (buf, l) = self.read(path)?;
        let n = l
            .nodes
            .iter()
            .find(|n| n.index == index)
            .ok_or_else(|| anyhow::anyhow!("missing shape node {index}"))?;
        anyhow::ensure!(n.class_id == 0x0900c000, "shared shape class {:#x}", n.class_id);
        let ctx = Ctx { buf: &buf, layout: &l, path };
        let mut r = Reader::new(&buf);
        r.skip(n.start)?;
        ctx.surface(&mut r)
    }

    pub(super) fn inline_static_object(
        &mut self,
        path: &str,
        index: u32,
        source: String,
    ) -> Result<EntModel> {
        let key = (path_key(path), index);
        if let Some(model) = self.shared_statics.get(&key) {
            return Ok(model.clone());
        }
        let (buf, l) = self.read(path)?;
        let n = l
            .nodes
            .iter()
            .find(|n| n.index == index)
            .ok_or_else(|| anyhow::anyhow!("missing static object node {index}"))?;
        anyhow::ensure!(n.class_id == 0x09159000, "shared static object class {:#x}", n.class_id);
        let ctx = Ctx { buf: &buf, layout: &l, path };
        let mut r = Reader::new(&buf);
        r.skip(n.start)?;
        let object = ctx.static_object(&mut r)?;
        let model = self.static_object(object, path, &l.head, source, MeshCollision::Generated);
        self.shared_statics.insert(key, model.clone());
        Ok(model)
    }

    fn mesh_collision(&mut self, owner: &str, mesh: NodeLink<usize>) -> Result<Surface> {
        let path = match &mesh {
            NodeLink::External(p) => p.as_str(),
            _ => owner,
        };
        let (buf, l) = self.read(path)?;
        let start = match mesh {
            NodeLink::Inline(start) => start,
            NodeLink::External(_) => l.head.body_start,
            NodeLink::Earlier(index) => {
                l.nodes
                    .iter()
                    .find(|n| n.index == index)
                    .ok_or_else(|| anyhow::anyhow!("missing mesh node {index}"))?
                    .start
            }
            NodeLink::Null => bail!("collidable static object has no mesh"),
        };
        let ctx = Ctx { buf: &buf, layout: &l, path };
        crate::solid::collision(&ctx, start, |path| self.crystal_material(path))
    }

    pub(super) fn dyna(
        &mut self,
        d: crate::prefab::DynaObject,
        owner: &str,
        head: &GbxHead,
        source: String,
        file: Option<String>,
    ) -> EntModel {
        let shape = |c: &mut Self, r: NodeLink<Surface>, tag: &str| match r {
            NodeLink::Inline(s) => Some(c.add_surface(s, format!("{source}#{tag}"), head, owner)),
            NodeLink::External(p) => c.shape_file(&p),
            _ => None,
        };
        let dyna_shape = shape(self, d.dyna_shape, "dyna");
        let static_shape = shape(self, d.static_shape, "static");
        EntModel::Dyna { dyna_shape, static_shape, is_static: d.is_static, source: file }
    }

    pub(super) fn dyna_file(&mut self, path: &str) -> EntModel {
        match self.read_collision(path, 0x09144000, |ctx, r| ctx.dyna_object(r)) {
            Ok((d, head)) => self.dyna(d, path, &head, path.to_string(), Some(path.to_string())),
            Err(e) => {
                self.cat.index.errors.push(format!("{path}: {e}"));
                EntModel::Other { class_id: Some(0x09144000), path: Some(path.to_string()) }
            }
        }
    }

    pub(super) fn static_file(&mut self, path: &str, collision: MeshCollision) -> EntModel {
        let key = path_key(path);
        let file = match self.static_files.get(&key) {
            Some(file) => file.clone(),
            None => {
                let file = self.load_static_file(path);
                self.static_files.insert(key.clone(), file.clone());
                file
            }
        };
        match (file, collision) {
            (StaticFile::Model(model), _) => model,
            (StaticFile::Mesh { .. }, MeshCollision::Ignored) => EntModel::None,
            (StaticFile::Mesh { generated: Some(model), .. }, MeshCollision::Generated) => model,
            (StaticFile::Mesh { mesh, head, generated: None }, MeshCollision::Generated) => {
                let model =
                    with_source(self.mesh_static(path, mesh.clone(), &head, format!("{path}#shape")), path);
                self.static_files
                    .insert(key, StaticFile::Mesh { mesh, head, generated: Some(model.clone()) });
                model
            }
        }
    }

    fn load_static_file(&mut self, path: &str) -> StaticFile {
        match self.read_collision(path, 0x09159000, |ctx, r| ctx.static_object(r)) {
            Ok((so, head)) if generates_mesh_collision(&so) => {
                StaticFile::Mesh { mesh: so.mesh, head, generated: None }
            }
            Ok((so, head)) => StaticFile::Model(with_source(
                self.static_object(so, path, &head, format!("{path}#shape"), MeshCollision::Ignored),
                path,
            )),
            Err(e) => {
                self.cat.index.errors.push(format!("{path}: {e}"));
                StaticFile::Model(EntModel::Other {
                    class_id: Some(0x09159000),
                    path: Some(path.to_string()),
                })
            }
        }
    }

    pub(super) fn veget_file(&mut self, path: &str) -> EntModel {
        if let Some(&id) = self.shape_files.get(&path_key(path)) {
            return id.map(EntModel::Surface).unwrap_or(EntModel::None);
        }
        let result = (|| -> Result<Option<usize>> {
            let (buf, l) = self.read(path)?;
            let ctx = Ctx { buf: &buf, layout: &l, path };
            let (surface, params) = crate::veget::collision(&ctx)?;
            Ok(surface.map(|s| {
                let id = self.add_surface(s, path.to_string(), &l.head, path);
                self.cat.index.surfaces[id - self.id_base].extra_refs = 1;
                self.cat.index.surfaces[id - self.id_base].tree = Some(params);
                id
            }))
        })();
        let id = match result {
            Ok(id) => id,
            Err(e) => {
                self.cat.index.errors.push(format!("{path}: {e}"));
                None
            }
        };
        self.shape_files.insert(path_key(path), id);
        id.map(EntModel::Surface).unwrap_or(EntModel::None)
    }
}
