mod chunks;
mod defaults;
mod effects;
mod handling;

use std::collections::HashMap;

use anyhow::{Context, Result, bail, ensure};
use gearbox_engine::vehicle::{Tuning, model::SurfaceMaterial as Material};
use gearbox_engine::{Curve, Key, water::drag::FluidTuning};
use gearbox_gbx::reader::{FACADE, Reader};

use crate::nodes::Layout;
use crate::packs::PackSet;

pub const CARS: [(&str, &str); 4] = [
    ("CarSport", "Vehicles\\Cars\\CarSport\\TuningsSport.VehicleTunings.Gbx"),
    ("CarSnow", "Vehicles\\Cars\\CarSnow\\TuningsSnow.VehicleTunings.Gbx"),
    ("CarRally", "Vehicles\\Cars\\CarRally\\CarRally.VehicleTunings.Gbx"),
    ("CarDesert", "Vehicles\\Cars\\CarDesert\\DesertCar.VehicleTunings.Gbx"),
];

const TUNINGS: u32 = 0x090ec000;
const TUNING: u32 = 0x090ed000;
const TUNING_LIST: u32 = 0x090eb000;
const WATER_MODEL: u32 = 0x0915f000;
const MATERIALS: u32 = 0x01026000;
const MAX_ELEMENTS: usize = 65536;

pub struct CarTunings {
    pub tunings: Vec<Tuning>,
    pub active: usize,
    models: Vec<Models>,
}

impl CarTunings {
    pub fn fluid(&self, index: usize) -> Result<FluidTuning> {
        let owner = self.models.get(index).and_then(|m| m.water).context("missing car water model")?;
        Ok(self.models[owner].fluid.clone())
    }

    pub fn active_materials(&self) -> Option<&[Material]> {
        self.models.get(self.active)?.materials.as_deref()
    }
}

struct Models {
    fluid: FluidTuning,
    water: Option<usize>,
    materials: Option<Vec<Material>>,
}

struct Entry {
    index: usize,
    tuning: Tuning,
    models: Models,
}

#[derive(Clone, Copy, PartialEq)]
enum Target {
    Water,
    Materials,
    Other,
}

enum Node {
    Tuning,
    Water(usize),
    Materials(Vec<Material>),
    Other,
}

struct Archive<'a> {
    reader: Reader<'a>,
    layout: Layout,
    nodes: HashMap<u32, Node>,
    starts: HashMap<u32, usize>,
    ids_started: bool,
}

pub fn decode(buf: &[u8]) -> Result<CarTunings> {
    let layout = crate::nodes::layout(buf)?;
    ensure!(layout.head.class_id == TUNINGS, "not VehicleTunings");
    let mut reader = Reader::new(buf);
    reader.skip(layout.head.body_start)?;
    let mut archive = Archive {
        reader,
        starts: layout.nodes.iter().map(|n| (n.index, n.start)).collect(),
        layout,
        nodes: HashMap::new(),
        ids_started: false,
    };
    ensure!(archive.reader.u32()? == TUNINGS, "VehicleTunings chunk");
    ensure!(archive.reader.u32()? == 10, "unsupported VehicleTunings version");
    let count = archive.reader.u32()? as usize;
    ensure!((1..128).contains(&count), "tuning count {count}");
    let mut tunings = Vec::with_capacity(count);
    let mut models = Vec::with_capacity(count);
    for index in 0..count {
        let node = archive.reader.u32()?;
        ensure!(
            node != u32::MAX
                && !archive.nodes.contains_key(&node)
                && !archive.layout.head.refs.contains(&node),
            "expected unshared tuning node, got {node}"
        );
        ensure!(archive.reader.u32()? == TUNING, "expected car tuning class");
        let (tuning, fluid) = defaults::constructed();
        let mut entry =
            Entry { index, tuning, models: Models { fluid, water: Some(index), materials: None } };
        archive.nodes.insert(node, Node::Tuning);
        archive.chunks(TUNING, &mut entry).with_context(|| format!("car tuning {index}"))?;
        tunings.push(entry.tuning);
        models.push(entry.models);
    }
    let active = archive.reader.u32()? as usize;
    ensure!(active < count, "active tuning {active} / {count}");
    ensure!(
        archive.reader.u32()? == FACADE && archive.reader.remaining() == 0,
        "VehicleTunings trailing data"
    );
    Ok(CarTunings { tunings, active, models })
}

pub fn load(packs: &PackSet, car: &str) -> Result<CarTunings> {
    let file = CARS.iter().find(|entry| entry.0 == car).with_context(|| format!("unknown car {car}"))?.1;
    decode(&packs.read_path(file)?).with_context(|| format!("loading car tunings {file}"))
}

impl Archive<'_> {
    fn chunks(&mut self, class: u32, entry: &mut Entry) -> Result<()> {
        loop {
            let position = self.reader.pos();
            let id = self.reader.u32()?;
            if id == FACADE {
                return Ok(());
            }
            ensure!(
                id & !0xfff == class || id & !0xfff == TUNING_LIST,
                "unexpected chunk class {id:08x} at {position:x}"
            );
            self.chunk(id, entry).with_context(|| format!("tuning chunk {id:08x} at {position:x}"))?;
        }
    }

    fn node(&mut self, entry: &mut Entry, target: Target) -> Result<()> {
        let index = self.reader.u32()?;
        if index != u32::MAX
            && !self.layout.head.refs.contains(&index)
            && !self.nodes.contains_key(&index)
            && self.starts.get(&index).is_none_or(|&start| start == self.reader.pos() + 4)
        {
            let node = self.new_node(entry, target)?;
            self.nodes.insert(index, node);
        }
        let node = self.nodes.get(&index);
        match target {
            Target::Water => {
                entry.models.water = match node {
                    Some(Node::Water(owner)) => Some(*owner),
                    Some(Node::Tuning) => bail!("unsupported tuning as water model"),
                    _ => None,
                };
            }
            Target::Materials => {
                if let Some(Node::Materials(materials)) = node {
                    entry.models.materials = Some(materials.clone());
                }
            }
            Target::Other => {}
        }
        Ok(())
    }

    fn new_node(&mut self, entry: &mut Entry, target: Target) -> Result<Node> {
        let class = self.reader.u32()?;
        if class == WATER_MODEL {
            self.chunks(class, entry)?;
            return Ok(Node::Water(entry.index));
        }
        let start = self.reader.pos();
        let end = self
            .layout
            .by_start
            .get(&start)
            .and_then(|&i| self.layout.nodes[i].end)
            .with_context(|| format!("unknown end for tuning node {class:08x} at {start:x}"))?;
        let body = self.reader.bytes(end.checked_sub(start).context("invalid tuning node span")?)?;
        if class == MATERIALS && target == Target::Materials {
            Ok(Node::Materials(crate::car_aux::read_materials_body(&mut Reader::new(body))?))
        } else {
            Ok(Node::Other)
        }
    }

    fn node_array(&mut self, entry: &mut Entry, versioned: bool) -> Result<()> {
        if versioned {
            self.version(10)?;
        }
        let count = self.reader.u32()? as usize;
        ensure!(count < MAX_ELEMENTS, "tuning node array length {count}");
        for _ in 0..count {
            self.node(entry, Target::Other)?;
        }
        Ok(())
    }

    fn version(&mut self, expected: u32) -> Result<()> {
        let version = self.reader.u32()?;
        ensure!(version == expected, "unsupported tuning chunk version {version}");
        Ok(())
    }

    fn id(&mut self) -> Result<()> {
        if !self.ids_started {
            ensure!(self.reader.u32()? == 3, "identifier archive version");
            self.ids_started = true;
        }
        let id = self.reader.u32()?;
        if matches!(id & 0xc000_0000, 0x4000_0000 | 0x8000_0000) && id & 0x3fff_ffff == 0 {
            self.reader.string()?;
        }
        Ok(())
    }

    fn curve_header(&mut self) -> Result<(usize, u32)> {
        self.version(3)?;
        let count = self.reader.u32()? as usize;
        ensure!(count < MAX_ELEMENTS, "curve has {count} keys");
        Ok((count, self.reader.u16()?.into()))
    }

    fn curve(&mut self) -> Result<Curve> {
        let (count, flags) = self.curve_header()?;
        ensure!(flags & Curve::SPLINE == 0, "unsupported spline car tuning curve");
        let keys = (0..count)
            .map(|_| Ok(Key { x: self.reader.f32()?, y: self.reader.f32()? }))
            .collect::<Result<_>>()?;
        Ok(Curve::new(flags, keys))
    }

    fn skip_curves(&mut self, n: usize) -> Result<()> {
        for _ in 0..n {
            let (count, _) = self.curve_header()?;
            self.reader.skip(count * 8)?;
        }
        Ok(())
    }

    fn floats(&mut self) -> Result<Vec<f32>> {
        let count = self.reader.u32()? as usize;
        ensure!(count < MAX_ELEMENTS, "tuning array has {count} elements");
        (0..count).map(|_| self.reader.f32()).collect()
    }
}
