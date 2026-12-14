use crate::crystal::{Geometry, ReadMode, discard_marked, face_triangles, next_age};
use crate::crystal_modifiers::{Layer, in_group};
use crate::reader_math::{angle_approx, matrix_to_quat_values, maxss, minss, quat_matrix};
use anyhow::{Result, bail, ensure};

#[derive(Clone, Copy, Debug)]
struct Frame {
    rotation: [f32; 9],
    position: [f32; 3],
    parameter: f32,
}
const EPS: f32 = 0.00001;
const TINY: f32 = 1.0e-10;
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn length(p: [f32; 3]) -> f32 {
    (p[1] * p[1] + p[0] * p[0] + p[2] * p[2]).sqrt()
}
fn difference(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}
fn near(a: f32, b: f32) -> bool {
    (a - b).abs() <= maxss(1.0, maxss(a.abs(), b.abs())) * EPS
}
fn normalize(mut p: [f32; 3], y_first: bool) -> [f32; 3] {
    let n = if y_first {
        p[1] * p[1] + p[0] * p[0] + p[2] * p[2]
    } else {
        p[0] * p[0] + p[1] * p[1] + p[2] * p[2]
    };
    if n > TINY && n < f32::MAX {
        let inv = 1.0 / n.sqrt();
        p = p.map(|v| v * inv);
    }
    p
}
fn basis(forward: [f32; 3], up: [f32; 3]) -> Result<[f32; 9]> {
    let right = cross(up, forward);
    let n = right[1] * right[1] + right[0] * right[0] + right[2] * right[2];
    ensure!(n > TINY && n < f32::MAX, "degenerate crystal deformation frame");
    let right = normalize(right, true);
    let forward = normalize(forward, false);
    let up = cross(forward, right);
    Ok([right[0], up[0], forward[0], right[1], up[1], forward[1], right[2], up[2], forward[2]])
}
fn column(r: [f32; 9], i: usize) -> [f32; 3] {
    [r[i], r[3 + i], r[6 + i]]
}
fn point(r: [f32; 9], p: [f32; 3]) -> [f32; 3] {
    std::array::from_fn(|i| (r[i * 3 + 1] * p[1] + r[i * 3] * p[0]) + r[i * 3 + 2] * p[2])
}
fn tangent(angle: f32) -> f32 {
    let mut x = angle.abs();
    let mut n = (x * 1.2732395).floor() as i32;
    if n & 1 != 0 {
        n += 1;
    }
    let nf = n as f32;
    x = ((x - nf * 0.7853981) - nf * 3.7748947e-8) - nf * 2.6951515e-15;
    let z = x * x;
    if z > 1.0e-14 {
        let numerator = ((1153516.6 - z * 13093.694) * z - 17956526.0) * z;
        let denominator = (((z + 13681.296) * z - 1320892.4) * z + 25008380.0) * z - 53869576.0;
        x = (numerator / denominator) * x + x;
    }
    if n & 2 != 0 {
        x = -1.0 / x;
    }
    if angle < 0.0 { -x } else { x }
}
fn handles(a: Frame, b: Frame, limit: f32) -> Result<([f32; 3], [f32; 3])> {
    let f0 = column(a.rotation, 2);
    let f1 = column(b.rotation, 2);
    let axis = cross(f1, f0);
    let axis_n = axis[1] * axis[1] + axis[0] * axis[0] + axis[2] * axis[2];
    let (h0, h1) = if axis_n <= TINY {
        let h = length(difference(b.position, a.position)) * 0.3;
        (h, h)
    } else {
        let u = cross(f0, axis);
        let v = cross(f1, axis);
        let d = difference(b.position, a.position);
        let delta = difference(u, v).map(f32::abs);
        let (det, n0, n1) = if delta[0] >= delta[2] && delta[1] >= delta[2] {
            (v[1] * u[0] - v[0] * u[1], d[0] * v[1] - d[1] * v[0], d[1] * u[0] - d[0] * u[1])
        } else if delta[0] >= delta[1] && delta[2] >= delta[1] {
            (v[2] * u[0] - v[0] * u[2], d[0] * v[2] - d[2] * v[0], d[2] * u[0] - d[0] * u[2])
        } else {
            (v[2] * u[1] - v[1] * u[2], d[1] * v[2] - d[2] * v[1], d[2] * u[1] - d[1] * u[2])
        };
        ensure!(
            det.abs() * 100000.0 > n0.abs() && det.abs() * 100000.0 > n1.abs(),
            "singular crystal deformation handles"
        );
        let inv = 1.0 / det;
        let h0 = minss((inv * n0).abs(), limit);
        let h1 = minss((inv * n1).abs(), limit);
        let c = cross(f1, f0);
        let dot = (f0[0] * f1[0] + f0[1] * f1[1]) + f0[2] * f1[2];
        let c_len = (c[1] * c[1] + c[0] * c[0] + c[2] * c[2]).sqrt();
        let factor = tangent(angle_approx(c_len, dot) * 0.25) * 1.3333334;
        ((factor * h1).abs(), (factor * h0).abs())
    };
    Ok((
        std::array::from_fn(|i| a.position[i] + f0[i] * h0),
        std::array::from_fn(|i| b.position[i] - f1[i] * h1),
    ))
}
fn transform_frames(frames: &mut [Frame], guides: &[Frame], limit: f32) -> Result<()> {
    let first = frames[0];
    let mut path = vec![Frame { rotation: quat_matrix(matrix_to_quat_values(first.rotation)), ..first }];
    path.extend_from_slice(guides);
    let mut distances = vec![0.0f32];
    for pair in path.windows(2) {
        distances.push(distances.last().unwrap() + length(difference(pair[1].position, pair[0].position)));
    }
    let total = *distances.last().unwrap();
    ensure!(total.is_finite() && total > 0., "invalid crystal deformation guide length {total}");
    let distances: Vec<_> = distances.iter().map(|v| v / total).collect();
    ensure!(distances.windows(2).all(|d| d[0] < d[1]), "invalid crystal deformation guide segment");
    for f in frames {
        let (segment, t) = if f.parameter <= 0.0 {
            (1, 0.0)
        } else if f.parameter >= 1.0 {
            (path.len() - 1, 1.0)
        } else {
            let i = distances.partition_point(|&d| d <= f.parameter).min(path.len() - 1);
            (i, (f.parameter - distances[i - 1]) / (distances[i] - distances[i - 1]))
        };
        let (a, b) = (path[segment - 1], path[segment]);
        let (h0, h1) = handles(a, b, limit)?;
        let s = 1.0 - t;
        f.position = if t.abs() < EPS {
            a.position
        } else if s.abs() < EPS {
            b.position
        } else {
            let ratio = t / s;
            let s3 = (s * s) * s;
            let a1 = (s3 * ratio) * 3.0;
            let a2 = ((s3 * ratio) * ratio) * 3.0;
            let a3 = ratio * ((s3 * ratio) * ratio);
            std::array::from_fn(|i| {
                (((a.position[i] * s3 + 0.0) + a1 * h0[i]) + a2 * h1[i]) + b.position[i] * a3
            })
        };
        let a0 = (s * s) * -3.0;
        let mix = (s * 6.0) * t;
        let a1 = (s * s) * 3.0 - mix;
        let a3 = (t * t) * 3.0;
        let a2 = mix - a3;
        let tangent = std::array::from_fn(|i| {
            (((a.position[i] * a0 + 0.0) + h0[i] * a1) + h1[i] * a2) + b.position[i] * a3
        });
        let tangent = normalize(tangent, false);
        let up0 = column(a.rotation, 1);
        let up1 = column(b.rotation, 1);
        let up = normalize(std::array::from_fn(|i| (up1[i] - up0[i]) * t + up0[i]), true);
        f.rotation = basis(tangent, up)?;
    }
    Ok(())
}

fn bounds(positions: &[[f32; 3]]) -> ([f32; 3], [f32; 3], [f32; 3]) {
    let mut lo = [f32::MAX; 3];
    let mut hi = [-f32::MAX; 3];
    for p in positions {
        for i in 0..3 {
            lo[i] = minss(p[i], lo[i]);
            hi[i] = maxss(p[i], hi[i]);
        }
    }
    let half = std::array::from_fn(|i| (hi[i] - lo[i]) * 0.5);
    let center = std::array::from_fn(|i| (lo[i] + hi[i]) * 0.5);
    // The exporter rounds the half extent before adding it to the lower bound.
    (center, half, std::array::from_fn(|i| lo[i] + half[i]))
}
#[derive(Clone, Copy, Debug)]
struct LocalPoint {
    position: [f32; 3],
    frame: usize,
}
fn source_frames(
    positions: &[[f32; 3]],
    anchor: [f32; 3],
    direction: [f32; 3],
    width: f32,
) -> Result<(Vec<Frame>, Vec<LocalPoint>, f32)> {
    let (mut center, mut half, _) = bounds(positions);
    for i in 0..3 {
        if half[i] == 0.0 && direction[i] != 0.0 {
            half[i] = 0.5;
            center[i] += direction[i] * 0.5;
        }
    }
    let mut start = std::array::from_fn::<_, 3, _>(|i| center[i] - half[i]);
    let mut end = std::array::from_fn::<_, 3, _>(|i| center[i] + half[i]);
    let axis = if direction[0] == 0.0 { 2 } else { 0 };
    if direction[axis] < 0.0 {
        std::mem::swap(&mut start[axis], &mut end[axis]);
    }
    let delta = std::array::from_fn::<_, 3, _>(|i| if i == axis { end[i] - start[i] } else { 0.0 });
    let origin = std::array::from_fn::<_, 3, _>(|i| if i == axis { start[i] } else { anchor[i] });
    let len = (delta[2] * delta[2] + delta[0] * delta[0]).sqrt();
    ensure!(len.is_finite() && len > 0., "invalid crystal deformation source length {len}");
    let inv = 1.0 / (len * len);
    let coefficients = [inv * delta[0], inv * delta[2]];
    let rotation = basis(direction, [0.0, 1.0, 0.0])?;
    let transpose = std::array::from_fn(|i| rotation[(i % 3) * 3 + i / 3]);
    let mut frames = Vec::<Frame>::new();
    let mut points = Vec::new();
    for &p in positions {
        let t = (p[2] - start[2]) * coefficients[1] + (p[0] - start[0]) * coefficients[0];
        ensure!(t.is_finite(), "non-finite crystal deformation parameter");
        let plane = [delta[0] * t + origin[0], t * 0.0 + origin[1], t * delta[2] + origin[2]];
        let index =
            frames.iter().position(|f| (0..3).all(|i| near(f.position[i], plane[i]))).unwrap_or_else(|| {
                let i = frames.len();
                frames.push(Frame { rotation, position: plane, parameter: t });
                i
            });
        points.push(LocalPoint { position: point(transpose, difference(p, plane)), frame: index });
    }
    let mut order: Vec<_> = (0..frames.len()).collect();
    order.sort_by(|&a, &b| frames[a].parameter.partial_cmp(&frames[b].parameter).unwrap());
    let mut remap = vec![0; frames.len()];
    for (new, &old) in order.iter().enumerate() {
        remap[old] = new;
    }
    frames = order.iter().map(|&i| frames[i]).collect();
    for p in &mut points {
        p.frame = remap[p.frame];
    }
    let first = frames[0].position;
    let length = (delta[0] * delta[0] + 0.0 + delta[2] * delta[2]).sqrt();
    for f in &mut frames {
        let scale = width / length;
        f.position = [
            (scale * delta[0]) * f.parameter + first[0],
            (scale * 0.0) * f.parameter + first[1],
            (scale * delta[2]) * f.parameter + first[2],
        ];
    }
    Ok((frames, points, len))
}
fn arc_length(frames: &[Frame]) -> f32 {
    frames.windows(2).fold(0.0, |sum, p| sum + length(difference(p[0].position, p[1].position)))
}
fn apply_frames(frames: &[Frame], points: &[LocalPoint]) -> Vec<[f32; 3]> {
    points
        .iter()
        .map(|p| {
            let f = frames[p.frame];
            let v = point(f.rotation, p.position);
            std::array::from_fn(|i| v[i] + f.position[i])
        })
        .collect()
}

#[derive(Clone)]
pub(crate) struct Deformation {
    mode: ReadMode,
    center: [f32; 3],
    half: [f32; 3],
    transform: [f32; 12],
    guides: Vec<[f32; 12]>,
}
pub(crate) fn read(r: &mut gearbox_gbx::reader::Reader<'_>, mode: ReadMode) -> Result<Deformation> {
    ensure!(r.u32()? == 0, "crystal deformation version");
    let center = r.vec3()?;
    let half = r.vec3()?;
    let mut transform = [0.; 12];
    for v in &mut transform {
        *v = r.f32()?;
    }
    let mut guides = Vec::new();
    for _ in 0..r.len()? {
        let mut g = [0.; 12];
        for v in &mut g {
            *v = r.f32()?;
        }
        guides.push(g);
    }
    Ok(Deformation { mode, center, half, transform, guides })
}
pub(crate) fn apply_layers(
    geometry: &mut [Geometry],
    layers: &[Layer],
    refs: &[(u32, Option<String>)],
    modifier: &Deformation,
    trigger: bool,
) -> Result<()> {
    let mut selected = Vec::new();
    for (group, id) in refs {
        if let Some((_, groups, _, index)) = layers.iter().find(|l| &l.0 == id && l.2 == trigger)
            && let Some(group) = groups.iter().position(|g| g == group)
        {
            selected.push((*index, group));
        }
    }
    if modifier.mode == ReadMode::Collision {
        return apply(geometry, &selected, modifier);
    }
    apply_compiled(geometry, selected, modifier)
}

fn apply_compiled(
    geometry: &mut [Geometry],
    mut selected: Vec<(usize, usize)>,
    modifier: &Deformation,
) -> Result<()> {
    let mut seen = std::collections::HashSet::new();
    selected.retain(|&group| seen.insert(group));
    let mut cursor = 0;
    while cursor < selected.len() {
        let (index, parent) = selected[cursor];
        for (group, &p) in geometry[index].group_parents.iter().enumerate() {
            if p as usize == parent && seen.insert((index, group)) {
                selected.push((index, group));
            }
        }
        cursor += 1;
    }
    apply(geometry, &selected, modifier)
}

fn apply(geometry: &mut [Geometry], selected: &[(usize, usize)], modifier: &Deformation) -> Result<()> {
    let mut ids = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let mut source_faces = Vec::new();
    for (part, &(index, group)) in selected.iter().enumerate() {
        let g = &geometry[index];
        let first = source_faces.len();
        // Short guides break ties by the first corner in reverse face order.
        for (f, &fg) in g.face_groups.iter().enumerate().rev() {
            if fg == group || (modifier.mode == ReadMode::Collision && in_group(&g.group_parents, fg, group))
            {
                source_faces.push((part, f));
                for &v in &g.faces[f].0 {
                    if seen.insert((index, v)) {
                        ids.push((index, v));
                    }
                }
            }
        }
        if modifier.mode != ReadMode::Collision {
            source_faces[first..].reverse();
        }
    }
    if ids.is_empty() {
        return Ok(());
    }
    ensure!(
        matches!(modifier.guides.len(), 1 | 2),
        "crystal deformation needs one or two explicit guides, found {}",
        modifier.guides.len()
    );
    let at = |&(i, v): &(usize, u32)| geometry[i].positions[v as usize];
    let positions: Vec<_> = ids.iter().map(at).collect();
    let (mut center, mut half, export_center) = bounds(&positions);
    let forward = column(modifier.transform[..9].try_into().unwrap(), 2);
    for i in 0..3 {
        if half[i] == 0.0 && forward[i] != 0.0 {
            half[i] = 0.05;
            center[i] += forward[i] * 0.05;
        }
    }
    let mut guides = modifier.guides.clone();
    if modifier.half[0] >= 0.0
        && !(0..3).all(|i| near(modifier.center[i], center[i]))
        && !(0..3).all(|i| near(modifier.half[i], half[i]))
    {
        let scale: [f32; 3] = std::array::from_fn(|i| half[i] / modifier.half[i]);
        for guide in &mut guides {
            for i in 0..3 {
                guide[9 + i] = (guide[9 + i] - modifier.center[i]) * scale[i] + center[i];
            }
        }
    }
    let axis = if forward[2].abs() > forward[0].abs() { 2 } else { 0 };
    let mut direction = [0.; 3];
    direction[axis] = if forward[axis].is_sign_negative() { -1.0 } else { 1.0 };
    let anchor = std::array::from_fn(|i| center[i] - half[i] * direction[i]);
    let width = ((half[1] + half[1]) * direction[1]
        + (half[0] + half[0]) * direction[0]
        + (half[2] + half[2]) * direction[2])
        .abs();
    let guides: Vec<_> = guides
        .iter()
        .map(|g| Frame {
            rotation: quat_matrix(matrix_to_quat_values(g[..9].try_into().unwrap())),
            position: g[9..].try_into().unwrap(),
            parameter: 0.,
        })
        .collect();
    let (mut frames, points, limit) = source_frames(&positions, anchor, direction, width)?;
    transform_frames(&mut frames, &guides, limit)?;
    let arc = arc_length(&frames);
    ensure!(arc.is_finite() && arc > 0., "invalid crystal deformation arc length {arc}");
    // A guide shorter than half a tile moves the source instead of replacing it with copies.
    let repeats = if width == 0.0 { 1 } else { (arc / width).round() as usize };
    let copies = repeats.max(1);
    ensure!(copies <= u32::MAX as usize / ids.len(), "crystal deformation vertex count exceeds u32 indices");
    let positions = if repeats == 0 {
        apply_frames(&frames, &points)
    } else {
        ids.sort_unstable();
        if modifier.mode == ReadMode::Collision {
            ids.reverse();
        }
        let source: Vec<_> = ids.iter().map(at).collect();
        let mut repeated = Vec::with_capacity(source.len() * repeats);
        let step = direction.map(|v| width * v);
        for copy in 0..repeats {
            let origin: [f32; 3] = std::array::from_fn(|i| export_center[i] + step[i] * copy as f32);
            for p in &source {
                repeated.push(std::array::from_fn(|i| (p[i] - export_center[i]) + origin[i]));
            }
        }
        let (mut frames, points, limit) = source_frames(&repeated, anchor, direction, width)?;
        transform_frames(&mut frames, &guides, limit)?;
        apply_frames(&frames, &points)
    };
    let source_map: std::collections::HashMap<_, _> =
        ids.iter().copied().enumerate().map(|(i, v)| (v, i as u32)).collect();
    let mut faces = Vec::new();
    let mut originals = Vec::new();
    let mut face_groups = Vec::new();
    for copy in 0..copies {
        for &(part, f) in &source_faces {
            let index = selected[part].0;
            let g = &geometry[index];
            let (face, material) = &g.faces[f];
            faces.push((
                face.iter().map(|&v| source_map[&(index, v)] + (copy * ids.len()) as u32).collect::<Vec<_>>(),
                *material,
            ));
            originals.push((index, f));
            face_groups.push(part);
        }
    }
    let weld_ends: Vec<_> = (0..selected.len())
        .map(|group| {
            modifier.mode == ReadMode::Collision && below_insertion_limit(&faces, &face_groups, group)
        })
        .collect();
    let groups = &(0..selected.len()).collect::<Vec<_>>();
    let (internal, mut paired) = internal_faces(&positions, &faces, &face_groups, groups, modifier.mode);
    discard_marked(&mut faces, &internal);
    discard_marked(&mut originals, &internal);
    discard_marked(&mut face_groups, &internal);
    discard_marked(&mut paired, &internal);
    let mut remap: Vec<_> = (0..positions.len()).collect();
    for &group in groups {
        // Keep first occurrence order because it determines which vertex survives welding.
        let mut seen = std::collections::HashSet::new();
        let mut points: Vec<_> = faces
            .iter()
            .zip(&face_groups)
            .rev()
            .filter(|(_, fg)| **fg == group)
            .flat_map(|((face, _), _)| face.iter().copied())
            .filter(|&v| seen.insert(v))
            .map(|v| v as usize)
            .take(3000)
            .collect();
        if points.len() >= 3000 {
            continue;
        }
        if weld_ends[group] {
            weld_edge_ends(&positions, &mut points, &mut remap);
        }
        let mut i = 0;
        while i < points.len() {
            let mut j = i + 1;
            while j < points.len() {
                let d = difference(positions[points[i]], positions[points[j]]);
                if (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2] < EPS {
                    remap[points[j]] = points[i];
                    points.swap_remove(j);
                } else {
                    j += 1;
                }
            }
            i += 1;
        }
    }
    // Collision welds edge ends first, then welds the surviving vertices.
    let welded = |v: u32| {
        let first = remap[v as usize];
        if modifier.mode == ReadMode::Collision { remap[first] } else { first }
    };
    for (face, _) in &mut faces {
        for v in face {
            *v = welded(*v) as u32;
        }
    }
    let internal = tiled_caps(&positions, &faces, &face_groups, groups, &paired);
    discard_marked(&mut faces, &internal);
    discard_marked(&mut originals, &internal);
    discard_marked(&mut face_groups, &internal);
    discard_marked(&mut paired, &internal);
    if let Err(error) = check_cleanup(&positions, &faces, &face_groups, groups, &paired) {
        if modifier.mode != ReadMode::Collision {
            return Err(error);
        }
        // Overlapping references can leave seams that need edge insertion. The source is
        // still untouched, so try the compiler's unique groups with the same cleanup checks.
        let compiled = Deformation { mode: ReadMode::Compile, ..modifier.clone() };
        return apply_compiled(geometry, selected.to_vec(), &compiled);
    }
    if repeats > 0 {
        let uvs = originals.iter().map(|&(i, f)| geometry[i].face_uvs[f].clone()).collect();
        replace_faces(geometry, selected, &ids, positions, faces, uvs, face_groups);
    } else {
        // Move in place to keep face ages and vertices shared with unselected neighbours.
        for (&(index, v), p) in ids.iter().zip(positions) {
            geometry[index].positions[v as usize] = p;
        }
        let mut removed: std::collections::HashSet<_> =
            source_faces.iter().map(|&(part, f)| (selected[part].0, f)).collect();
        for key in originals {
            removed.remove(&key);
        }
        for (index, g) in geometry.iter_mut().enumerate() {
            if !selected.iter().any(|s| s.0 == index) {
                continue;
            }
            let gone: Vec<_> = removed.iter().filter(|r| r.0 == index).map(|r| r.1).collect();
            g.remove_faces(&gone);
            for ((face, _), normal) in g.faces.iter_mut().zip(&mut g.normals) {
                let mut changed = false;
                for v in face.iter_mut() {
                    if let Some(&id) = source_map.get(&(index, *v)) {
                        *v = ids[welded(id)].1;
                        changed = true;
                    }
                }
                if changed {
                    *normal = face_normal(&g.positions, face);
                }
            }
        }
    }
    Ok(())
}

// The collision loader skips vertex insertion for larger groups. It counts the
// group before removing any face.
fn below_insertion_limit(faces: &[(Vec<u32>, i32)], face_groups: &[usize], group: usize) -> bool {
    let mut points = std::collections::HashSet::new();
    let mut edges = std::collections::HashSet::new();
    for ((face, _), _) in faces.iter().zip(face_groups).filter(|(_, g)| **g == group) {
        points.extend(face.iter().copied());
        edges.extend(sides(face).map(|(a, b)| (a.min(b), a.max(b))));
        if points.len() >= 1000 || edges.len() >= 1000 {
            return false;
        }
    }
    true
}

// Vertex insertion runs before the final weld. A vertex takes over every edge
// end that equals it and the list keeps its order, unlike in the final weld.
fn weld_edge_ends(positions: &[[f32; 3]], points: &mut Vec<usize>, remap: &mut [usize]) {
    let mut i = 0;
    while i < points.len() {
        let keep = points[i];
        let mut at = 0;
        points.retain(|&v| {
            at += 1;
            if at <= i + 1 || !(0..3).all(|k| near(positions[keep][k], positions[v][k])) {
                return true;
            }
            // Another group may have welded the same pair the other way.
            if remap[keep] != v {
                remap[v] = keep;
            }
            false
        });
        i += 1;
    }
}

fn replace_faces(
    geometry: &mut [Geometry],
    selected: &[(usize, usize)],
    ids: &[(usize, u32)],
    positions: Vec<[f32; 3]>,
    faces: Vec<(Vec<u32>, i32)>,
    face_uvs: Vec<Vec<[f32; 2]>>,
    face_groups: Vec<usize>,
) {
    let age = next_age(geometry);
    let mut involved = Vec::new();
    for &(i, _) in selected {
        if !involved.contains(&i) {
            involved.push(i);
        }
    }
    for &i in &involved {
        let g = &mut geometry[i];
        let removed: Vec<_> = g
            .face_groups
            .iter()
            .enumerate()
            .filter_map(|(f, &group)| {
                selected
                    .iter()
                    .any(|&(index, root)| index == i && in_group(&g.group_parents, group, root))
                    .then_some(f)
            })
            .collect();
        g.remove_faces(&removed);
        if g.faces.is_empty() {
            g.positions.clear();
            g.edges.clear();
        } else {
            let remaining: std::collections::HashSet<_> =
                g.faces.iter().flat_map(|(face, _)| sides(face)).collect();
            g.edges.retain(|&[a, b]| remaining.contains(&(a, b)) || remaining.contains(&(b, a)));
        }
    }
    let mut local = Vec::with_capacity(positions.len());
    for (position, &(index, _)) in positions.into_iter().zip(ids.iter().cycle()) {
        let g = &mut geometry[index];
        local.push(g.positions.len() as u32);
        g.positions.push(position);
    }
    for (f, (((mut face, material), uv), part)) in
        faces.into_iter().zip(face_uvs).zip(face_groups).enumerate()
    {
        let (index, group) = selected[part];
        let g = &mut geometry[index];
        for v in &mut face {
            *v = local[*v as usize];
        }
        g.normals.push(face_normal(&g.positions, &face));
        g.faces.push((face, material));
        g.face_groups.push(group);
        g.face_uvs.push(uv);
        g.ages.push((age, f as u32));
    }
}

pub(crate) fn face_normal(positions: &[[f32; 3]], face: &[u32]) -> [f32; 3] {
    let mut normal = [0.0; 3];
    let Some(&first) = face.first() else { return normal };
    let origin = positions[first as usize];
    for pair in face[1..].windows(2) {
        let a = difference(positions[pair[0] as usize], origin);
        let b = difference(positions[pair[1] as usize], origin);
        let n = cross(a, b);
        for i in 0..3 {
            normal[i] += n[i];
        }
    }
    normalize(normal, false)
}

fn on_edge(p: [f32; 3], a: [f32; 3], b: [f32; 3]) -> bool {
    let d = difference(b, a);
    let len = length(d);
    let inv = 1.0 / len;
    let v = difference(p, a);
    let projection = ((inv * d[1]) * v[1] + (inv * d[0]) * v[0]) + (inv * d[2]) * v[2];
    projection >= -EPS && projection <= len + EPS && (length(v) - projection).abs() <= EPS
}

fn same_direction(a: [f32; 3], b: [f32; 3]) -> bool {
    let c = cross(a, b);
    (a[1] * b[1] + a[0] * b[0]) + a[2] * b[2] > 0.0 && (c[1] * c[1] + c[0] * c[0]) + c[2] * c[2] < 0.001
}

fn cap_seeds(faces: &[(Vec<u32>, i32)], part: &[usize], normals: &[[f32; 3]]) -> Vec<bool> {
    let mut visited = vec![false; part.len()];
    let mut seeds = vec![false; part.len()];
    let mut pending = Vec::new();
    for start in 0..part.len() {
        if visited[start] {
            continue;
        }
        seeds[start] = true;
        visited[start] = true;
        pending.push(start);
        while let Some(i) = pending.pop() {
            for (j, &other) in part.iter().enumerate() {
                if !visited[j]
                    && same_direction(normals[i], normals[j])
                    && faces[part[i]].0.iter().any(|v| faces[other].0.contains(v))
                {
                    visited[j] = true;
                    pending.push(j);
                }
            }
        }
    }
    seeds
}

fn opposite_corners(a: &[u32], b: &[u32], positions: &[[f32; 3]]) -> bool {
    a.len() == b.len()
        && (0..b.len()).any(|start| {
            a.iter().enumerate().all(|(corner, &v)| {
                let other = b[(start + b.len() - corner) % b.len()];
                (0..3).all(|k| near(positions[v as usize][k], positions[other as usize][k]))
            })
        })
}

fn internal_faces(
    positions: &[[f32; 3]],
    faces: &[(Vec<u32>, i32)],
    face_groups: &[usize],
    groups: &[usize],
    mode: ReadMode,
) -> (Vec<bool>, Vec<bool>) {
    let mut internal = vec![false; faces.len()];
    let mut retained = vec![false; faces.len()];
    for &group in groups {
        let part: Vec<_> = (0..faces.len()).filter(|&i| face_groups[i] == group).collect();
        if part.len() >= 500 {
            continue;
        }
        let normals: Vec<_> = part.iter().map(|&i| face_normal(positions, &faces[i].0)).collect();
        let mut pairs = Vec::new();
        for (index, &i) in part.iter().enumerate() {
            let a = &faces[i].0;
            if internal[i] || a.len() < 3 {
                continue;
            }
            for (other, &j) in part[..index].iter().enumerate() {
                let b = &faces[j].0;
                if internal[j]
                    || a.len() != b.len()
                    || !(0..3).all(|k| near(normals[index][k], -normals[other][k]))
                {
                    continue;
                }
                if opposite_corners(a, b, positions) {
                    pairs.push((index, other));
                    internal[i] = true;
                    internal[j] = true;
                    break;
                }
            }
        }
        if mode == ReadMode::Collision && !pairs.is_empty() {
            let seeds = cap_seeds(faces, &part, &normals);
            for (a, b) in pairs {
                if !seeds[a] && !seeds[b] {
                    for i in [part[a], part[b]] {
                        internal[i] = false;
                        retained[i] = true;
                    }
                }
            }
        }
    }
    (internal, retained)
}

fn sides(face: &[u32]) -> impl Iterator<Item = (u32, u32)> + '_ {
    face.iter().copied().zip(face.iter().copied().cycle().skip(1))
}

fn tiled_caps(
    positions: &[[f32; 3]],
    faces: &[(Vec<u32>, i32)],
    face_groups: &[usize],
    groups: &[usize],
    paired: &[bool],
) -> Vec<bool> {
    let mut internal = vec![false; faces.len()];
    for &group in groups {
        let part: Vec<_> = (0..faces.len()).filter(|&i| face_groups[i] == group).collect();
        if part.len() >= 500 {
            continue;
        }
        let mut neighbors = std::collections::HashMap::<_, Vec<usize>>::new();
        let normals: Vec<_> = part
            .iter()
            .enumerate()
            .map(|(index, &i)| {
                for edge in sides(&faces[i].0) {
                    neighbors.entry(edge).or_default().push(index);
                }
                face_normal(positions, &faces[i].0)
            })
            .collect();
        for (&i, &n) in part.iter().zip(&normals) {
            if internal[i] || paired[i] || length(n) <= TINY {
                continue;
            }
            let origin = positions[faces[i].0[0] as usize];
            let mut boundary: Vec<_> = sides(&faces[i].0).collect();
            let mut matched = vec![i];
            while let Some(&(a, b)) = boundary.last() {
                let Some(adjacent) = neighbors.get(&(b, a)) else { break };
                let Some(j) = adjacent.iter().find_map(|&index| {
                    let j = part[index];
                    (!internal[j]
                        && !paired[j]
                        && !matched.contains(&j)
                        && (0..3).all(|k| near(n[k], -normals[index][k]))
                        && faces[j].0.iter().all(|&v| {
                            let d = difference(positions[v as usize], origin);
                            (n[1] * d[1] + n[0] * d[0] + n[2] * d[2]).abs() <= EPS
                        }))
                    .then_some(j)
                }) else {
                    break;
                };
                matched.push(j);
                for (v, w) in sides(&faces[j].0) {
                    if let Some(at) = boundary.iter().position(|&edge| edge == (w, v)) {
                        boundary.swap_remove(at);
                    } else {
                        boundary.push((v, w));
                    }
                }
            }
            if boundary.is_empty() {
                for j in matched {
                    internal[j] = true;
                }
            }
        }
    }
    internal
}

// Use the same diagonal as the collision mesh. A shared edge alone has no area.
fn overlaps(positions: &[[f32; 3]], a: &[u32], b: &[u32], normal: [f32; 3]) -> Result<bool> {
    let triangles = |face: &[u32], tri: &[usize; 3]| tri.map(|i| positions[face[i] as usize]);
    let left = face_triangles(a.len())?;
    let right = face_triangles(b.len())?;
    Ok(left.iter().any(|i| {
        right.iter().any(|j| {
            let a = triangles(a, i);
            let b = triangles(b, j);
            !separated(a, b, normal) && !separated(b, a, normal)
        })
    }))
}

fn separated(a: [[f32; 3]; 3], b: [[f32; 3]; 3], normal: [f32; 3]) -> bool {
    // The inward half-plane of each edge must contain part of the other triangle.
    (0..3).any(|i| {
        let origin = a[i];
        let axis = cross(normal, difference(a[(i + 1) % 3], origin));
        let project = |p| {
            let d = difference(p, origin);
            axis[0] * d[0] + axis[1] * d[1] + axis[2] * d[2]
        };
        let inside = project(a[(i + 2) % 3]).signum();
        let tolerance = EPS * length(axis);
        b.iter().all(|&p| inside * project(p) <= tolerance)
    })
}

fn check_cleanup(
    positions: &[[f32; 3]],
    faces: &[(Vec<u32>, i32)],
    face_groups: &[usize],
    groups: &[usize],
    paired: &[bool],
) -> Result<()> {
    'groups: for &group in groups {
        let part: Vec<_> = faces
            .iter()
            .zip(face_groups)
            .enumerate()
            .filter(|(_, (_, g))| **g == group)
            .map(|(i, (f, _))| (&f.0, paired[i]))
            .collect();
        if part.len() < 500 {
            let normals: Vec<_> = part.iter().map(|(f, _)| face_normal(positions, f)).collect();
            for (i, &(a, keep_a)) in part.iter().enumerate() {
                let n = normals[i];
                if n[0] * n[0] + n[1] * n[1] + n[2] * n[2] <= TINY {
                    continue;
                }
                let p = positions[a[0] as usize];
                let plane = (n[1] * p[1] + n[0] * p[0]) + n[2] * p[2];
                for (j, &(b, keep_b)) in part[..i].iter().enumerate() {
                    if !(0..3).all(|k| near(n[k], -normals[j][k])) {
                        continue;
                    }
                    let p = positions[b[0] as usize];
                    if !(keep_a && keep_b && opposite_corners(a, b, positions))
                        && (((n[1] * p[1] + n[0] * p[0]) + n[2] * p[2]) - plane).abs() <= EPS
                        && overlaps(positions, a, b, n)?
                    {
                        bail!("unsupported coplanar crystal deformation faces {i} and {j} in group {group}");
                    }
                }
            }
        }
        let mut points = std::collections::BTreeSet::new();
        let mut edges = std::collections::BTreeSet::new();
        for (face, _) in part {
            for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
                points.insert(a);
                edges.insert((a.min(b), a.max(b)));
            }
            if points.len() >= 1000 {
                continue 'groups;
            }
        }
        for v in points {
            let p = positions[v as usize];
            for &(a, b) in &edges {
                if v == a || v == b {
                    continue;
                }
                let start = positions[a as usize];
                let end = positions[b as usize];
                if (0..3).all(|i| near(p[i], start[i])) || (0..3).all(|i| near(p[i], end[i])) {
                    continue;
                }
                if on_edge(p, start, end) {
                    bail!("unsupported crystal deformation vertex {v} on edge {a}-{b} in group {group}");
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn strip(x: f32) -> Geometry {
        let positions = vec![[x, 0., 0.], [x, 0.4, 0.], [0., 0.4, 1.], [0., 0., 1.]];
        let face = vec![0, 1, 2, 3];
        Geometry {
            normals: vec![face_normal(&positions, &face)],
            positions,
            faces: vec![(face, 7)],
            face_uvs: vec![vec![[0., 0.], [0., 1.], [1., 1.], [1., 0.]]],
            face_groups: vec![0],
            group_parents: vec![u32::MAX],
            edges: Vec::new(),
            ages: vec![(0, 0)],
        }
    }

    fn straight(x: f32, length: f32) -> Deformation {
        let transform = [1., 0., 0., 0., 1., 0., 0., 0., 1., x, 0.2, 0.];
        let mut guide = transform;
        guide[11] = length;
        Deformation {
            mode: ReadMode::Compile,
            center: [x, 0.2, 0.5],
            half: [x, 0.2, 0.5],
            transform,
            guides: vec![guide],
        }
    }

    fn add_face(g: &mut Geometry, group: usize, face: Vec<u32>, material: i32) {
        g.normals.push(face_normal(&g.positions, &face));
        g.face_uvs.push(vec![[0.; 2]; face.len()]);
        g.ages.push((0, g.faces.len() as u32));
        g.faces.push((face, material));
        g.face_groups.push(group);
    }

    #[test]
    fn compiler_keeps_one_remap_for_vertices_shared_between_groups() {
        let mut g = strip(0.);
        g.positions.push([0., 2e-6, 0.]);
        g.group_parents.push(u32::MAX);
        // The groups encounter the same seam in opposite orders.
        for (first, group) in [(4, 0), (4, 1), (0, 1)] {
            add_face(&mut g, group, vec![first, 1, 2, 3], 7);
        }
        apply(std::slice::from_mut(&mut g), &[(0, 0), (0, 1)], &straight(0., 1.)).unwrap();
        assert_eq!(g.faces.iter().map(|f| f.0[0]).collect::<Vec<_>>(), [4, 0, 0, 4]);
    }

    #[test]
    fn repeated_seams_are_welded_before_edge_checks() {
        let mut g = strip(0.0015);
        let uvs = g.face_uvs[0].clone();
        apply(std::slice::from_mut(&mut g), &[(0, 0)], &straight(0.00075, 2.)).unwrap();
        assert_eq!(g.faces.len(), 2);
        assert_eq!(g.faces[0].0[2], g.faces[1].0[1]);
        assert_eq!(g.faces[0].0[3], g.faces[1].0[0]);
        assert_eq!(g.face_uvs, [uvs.clone(), uvs]);
        assert_eq!(g.positions[g.faces[0].0[0] as usize][2], 0.);
        assert_eq!(g.positions[g.faces[1].0[2] as usize][2], 2.);
    }

    #[test]
    fn tied_planes_follow_compiler_and_collision_vertex_order() {
        for (lower, higher) in [(1. - 8e-6, 1.), (1., 1. - 8e-6)] {
            for (mode, expected) in [(ReadMode::Compile, lower), (ReadMode::Collision, higher)] {
                let mut g = strip(0.);
                g.positions[2][2] = lower;
                g.positions[3][2] = higher;
                let modifier = Deformation { mode, ..straight(0., 2.) };
                apply(std::slice::from_mut(&mut g), &[(0, 0)], &modifier).unwrap();
                let seam: Vec<_> =
                    g.positions.iter().map(|p| p[2]).filter(|z| (z - 1.).abs() < 0.1).collect();
                assert_eq!(seam.len(), 4);
                assert!(seam.iter().all(|z| (z - expected).abs() < 2e-6), "{expected} {seam:?}");
            }
        }
    }

    #[test]
    fn runtime_deformation_visits_nested_faces_newest_first_per_reference() {
        let mut g = strip(0.);
        g.group_parents = vec![u32::MAX, 0, 1];
        g.face_groups[0] = 1;
        let face = g.faces[0].0.clone();
        add_face(&mut g, 2, face, 9);
        let layers = [(Some("road".into()), vec![1, 2, 3], false, 0)];
        let refs = [(1, Some("road".into())), (3, Some("road".into()))];
        let modifier = Deformation { mode: ReadMode::Collision, ..straight(0., 1.) };
        apply_layers(std::slice::from_mut(&mut g), &layers, &refs, &modifier, false).unwrap();
        assert_eq!(g.faces.iter().map(|f| f.1).collect::<Vec<_>>(), [9, 7, 9]);
    }

    #[test]
    fn runtime_removes_opposites_of_connected_cap_seeds() {
        let positions = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]];
        let mut faces = [(vec![0, 1, 2], 0), (vec![0, 2, 3], 0), (vec![0, 2, 1], 0), (vec![0, 3, 2], 0)];
        let cancel = |faces: &[(Vec<u32>, i32)], mode| internal_faces(&positions, faces, &[0; 4], &[0], mode);
        let (removed, kept) = cancel(&faces, ReadMode::Collision);
        assert_eq!(removed, [true, false, true, false]);
        assert_eq!(kept, [false, true, false, true]);
        assert_eq!(cancel(&faces, ReadMode::Compile).0, [true; 4]);
        faces.swap(2, 3);
        assert_eq!(cancel(&faces, ReadMode::Collision).0, [true; 4]);
    }

    #[test]
    fn unmatched_faces_can_precede_a_coincident_pair() {
        let positions = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [-1., 0., 0.], [0., -1., 0.]];
        let faces = [(vec![0, 2, 3], 0), (vec![0, 1, 2], 0), (vec![0, 4, 3], 0), (vec![0, 2, 1], 0)];
        let (removed, kept) = internal_faces(&positions, &faces, &[0; 4], &[0], ReadMode::Collision);
        assert_eq!(removed, [false; 4]);
        assert_eq!(kept, [false, true, false, true]);
        let pair = [faces[1].clone(), faces[3].clone()];
        assert_eq!(tiled_caps(&positions, &pair, &[0, 0], &[0], &[true; 2]), [false; 2]);
        check_cleanup(&positions, &pair, &[0, 0], &[0], &[true; 2]).unwrap();
    }

    #[test]
    fn cap_normals_are_connected_through_shared_vertices() {
        let faces = [(vec![0, 1, 2], 0), (vec![4, 5, 6], 0), (vec![2, 3, 4], 0), (vec![7, 8, 9], 0)];
        let mut normals = [[0., 0., 1.]; 4];
        let seeds = |normals: &[[f32; 3]]| cap_seeds(&faces, &[0, 1, 2, 3], normals);
        assert_eq!(seeds(&normals), [true, false, false, true]);
        normals[0] = [-0.02, 0., 0.9998];
        normals[1] = [0.02, 0., 0.9998];
        assert!(!same_direction(normals[0], normals[1]));
        assert_eq!(seeds(&normals), [true, false, false, true]);
        normals[2] = [0., 1., 0.];
        assert_eq!(seeds(&normals), [true; 4]);
        assert!(!same_direction([0., 0., 1.], [0., 0., -1.]));
        for (x, expected) in [(0.03162f32, true), (0.03163, false)] {
            assert_eq!(same_direction([0., 0., 1.], [x, 0., (1. - x * x).sqrt()]), expected);
        }
    }

    #[test]
    fn only_complete_opposite_tilings_cancel() {
        let mut positions = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.], [0.5, 0.5, 0.]];
        let mut faces = [
            (vec![0, 1, 2, 3], 3),
            (vec![1, 0, 4], 1),
            (vec![2, 1, 4], 1),
            (vec![3, 2, 4], 1),
            (vec![0, 3, 4], 1),
        ];
        assert_eq!(tiled_caps(&positions, &faces, &[0; 5], &[0], &[false; 5]), [true; 5]);
        assert_eq!(tiled_caps(&positions, &faces[..4], &[0; 4], &[0], &[false; 4]), [false; 4]);
        assert_eq!(tiled_caps(&positions, &faces, &[0, 0, 1, 0, 0], &[0, 1], &[false; 5]), [false; 5]);
        faces[0].0.reverse();
        assert_eq!(tiled_caps(&positions, &faces, &[0; 5], &[0], &[false; 5]), [false; 5]);
        faces[0].0.reverse();
        positions[4][2] = 0.1;
        assert_eq!(tiled_caps(&positions, &faces, &[0; 5], &[0], &[false; 5]), [false; 5]);
    }

    #[test]
    fn layers_share_the_guide_and_keep_local_indices() {
        let mut geometry = [strip(0.), strip(0.)];
        for (i, g) in geometry.iter_mut().enumerate() {
            for p in &mut g.positions {
                p[2] = (p[2] + i as f32) * 0.5;
            }
            g.faces[0].1 = i as i32;
            g.ages[0] = (i as u32, 0);
        }
        let layers = [(Some("a".into()), vec![5], false, 0), (Some("b".into()), vec![5], false, 1)];
        let refs = [(5, Some("b".into())), (5, Some("a".into()))];
        apply_layers(&mut geometry, &layers, &refs, &straight(0., 2.), false).unwrap();
        let [a, b] = &geometry;
        for (i, g) in geometry.iter().enumerate() {
            assert_eq!(g.faces.len(), 2);
            assert_eq!(g.positions.len(), 8);
            assert_eq!(g.faces[1].1, i as i32);
            assert_eq!(g.face_groups, [0, 0]);
        }
        assert_eq!(a.positions[0][2], 0.);
        assert_eq!(a.positions[2], b.positions[1]);
        assert_eq!(a.positions[4], b.positions[3]);
        assert_eq!(b.positions[6][2], 2.);
        assert_eq!(a.ages, [(2, 1), (2, 3)]);
        assert_eq!(b.ages, [(2, 0), (2, 2)]);
    }

    #[test]
    fn replacing_a_whole_layer_orders_its_faces_after_later_layers() {
        let mut geometry = [strip(0.), strip(0.)];
        geometry[1].ages[0] = (1, 0);
        apply(&mut geometry, &[(0, 0)], &straight(0., 2.)).unwrap();
        assert_eq!(geometry[0].ages, [(2, 0), (2, 1)]);
        assert_eq!(geometry[1].ages, [(1, 0)]);
    }

    // The final weld moves the last vertex into each gap, so after welding 3 into
    // 0 it would keep 8 instead of 4. Edge ends are welded in list order first.
    #[test]
    fn edge_ends_are_welded_in_list_order_before_the_final_weld() {
        let mut g = Geometry {
            positions: vec![
                [0., 0., 0.],
                [-1., 0., 1.],
                [-1., 1., 1.],
                [0., 2e-6, 0.],
                [2., 0., 0.],
                [1., 1., 0.],
                [3., 0., 1.],
                [3., 1., 1.],
                [2., 2e-6, 0.],
            ],
            ..strip(0.)
        };
        g.faces = [[0, 1, 2], [3, 4, 5], [6, 7, 8]].map(|f| (f.to_vec(), 0)).to_vec();
        g.face_uvs = vec![vec![[0.; 2]; 3]; 3];
        g.face_groups = vec![0; 3];
        g.normals = g.faces.iter().map(|(f, _)| face_normal(&g.positions, f)).collect();
        g.ages = vec![(0, 0), (0, 1), (0, 2)];
        let modifier = Deformation {
            mode: ReadMode::Collision,
            center: [1., 0.5, 0.5],
            half: [2., 0.5, 0.5],
            ..straight(1., 1.)
        };
        apply(std::slice::from_mut(&mut g), &[(0, 0)], &modifier).unwrap();
        let faces: Vec<_> = g.faces.iter().map(|(f, _)| f.clone()).collect();
        // Collision output numbers source vertices in descending order.
        assert_eq!(faces, [[2, 1, 4], [8, 4, 3], [8, 7, 6]]);
    }

    #[test]
    fn nested_groups_keep_the_first_edge_end_weld() {
        let mut g = strip(0.);
        g.positions.push([0., 2e-6, 0.]);
        g.group_parents = vec![u32::MAX, 0];
        // The parent meets vertex 0 first and its child meets 4 first.
        for first in [4, 0] {
            add_face(&mut g, 1, vec![first, 1, 2, 3], 7);
        }
        let modifier = Deformation { mode: ReadMode::Collision, ..straight(0., 1.) };
        apply(std::slice::from_mut(&mut g), &[(0, 0), (0, 1)], &modifier).unwrap();
        assert_eq!(g.faces.iter().map(|f| f.0[0]).collect::<Vec<_>>(), [4; 5]);
    }

    #[test]
    fn nested_selection_preserves_unselected_faces_sharing_an_edge() {
        let mut g = strip(0.);
        g.group_parents = vec![u32::MAX, 0, 1, u32::MAX];
        g.face_groups = vec![2, 3];
        g.positions.push([1., 0., 1.]);
        g.faces.push((vec![2, 3, 4], 5));
        g.face_uvs.push(vec![[0.5, 0.5]; 3]);
        g.normals.push(face_normal(&g.positions, &g.faces[1].0));
        g.ages.push((0, 1));
        g.edges = vec![[0, 1], [2, 3], [3, 4]];
        let original = g.clone();
        let layers = [(Some("road".into()), vec![5, 6, 7, 8], false, 0)];
        let refs = [(5, Some("road".into())), (6, Some("road".into()))];
        apply_layers(std::slice::from_mut(&mut g), &layers, &refs, &straight(0., 2.), false).unwrap();
        assert_eq!(g.group_parents, original.group_parents);
        assert_eq!(g.face_groups, [3, 2, 2]);
        assert_eq!(g.faces[0], original.faces[1]);
        assert_eq!(g.face_uvs[0], original.face_uvs[1]);
        assert_eq!(g.ages, [(0, 1), (1, 0), (1, 1)]);
        assert_eq!(g.normals[0], original.normals[1]);
        assert_eq!(g.positions[2..5], original.positions[2..5]);
        assert_eq!(g.edges, [[2, 3], [3, 4]]);
        assert_eq!(g.positions[g.faces[2].0[2] as usize][2], 2.);
    }

    #[test]
    fn short_guides_move_faces_without_creating_them_again() {
        let mut g = strip(0.);
        // An unselected face shares a side. One of its corners is welded with the strip.
        g.positions.extend([[0., 0.3995, 1.], [1., 0.4, 2.], [1., 0., 2.]]);
        for (face, group) in [(vec![1, 4, 3], 0), (vec![3, 4, 5, 6], 1)] {
            add_face(&mut g, group, face, 8);
        }
        g.group_parents.push(u32::MAX);
        let ages = g.ages.clone();
        apply(std::slice::from_mut(&mut g), &[(0, 0)], &straight(0., 0.49)).unwrap();
        assert_eq!(g.ages, ages);
        assert_eq!(g.face_groups, [0, 0, 1]);
        assert_eq!(g.faces[0].1, 7);
        let z = |f: usize| g.faces[f].0.iter().map(|&v| g.positions[v as usize][2]).collect::<Vec<_>>();
        assert_eq!(z(0), [0., 0., 0.49, 0.49]);
        assert_eq!(z(2), [0.49, 0.49, 2., 2.]);
        assert_eq!(g.faces[0].0[2], g.faces[2].0[1]);
        assert_eq!(g.normals[2], face_normal(&g.positions, &g.faces[2].0));
    }

    #[test]
    fn short_guides_use_the_first_corner_on_tied_planes() {
        for (face, expected) in [(vec![2, 4, 5, 3], 0.49 - 4e-6), (vec![3, 2, 4, 5], 0.49)] {
            let mut g = strip(0.);
            g.positions[2][2] -= 8e-6;
            g.positions.extend([[0., 0.4, 2.], [0., 0., 2.]]);
            add_face(&mut g, 0, face, 7);
            let modifier = Deformation {
                mode: ReadMode::Collision,
                center: [0., 0.2, 1.],
                half: [0., 0.2, 1.],
                ..straight(0., 0.98)
            };
            apply(std::slice::from_mut(&mut g), &[(0, 0)], &modifier).unwrap();
            let middle: Vec<_> =
                g.positions.iter().map(|p| p[2]).filter(|z| (z - 0.49).abs() < 0.1).collect();
            assert_eq!(middle.len(), 2);
            assert!(middle.iter().all(|z| (z - expected).abs() < 1e-6), "{middle:?}");
        }
    }

    #[test]
    fn unequal_guide_segments_sample_both_curves_by_distance() {
        let start =
            Frame { rotation: [1., 0., 0., 0., 1., 0., 0., 0., 1.], position: [0.; 3], parameter: 0. };
        // The first chord is 5 units and the second is 15. With parallel
        // handles each cubic passes through its chord midpoint at local t=0.5.
        let guides = [Frame { position: [3., 0., 4.], ..start }, Frame { position: [-6., 0., 16.], ..start }];
        let mut frames = [0., 0.125, 0.25, 0.625, 1.].map(|parameter| Frame { parameter, ..start });
        transform_frames(&mut frames, &guides, 20.).unwrap();
        assert_eq!(frames[1].position, [1.5, 0., 2.]);
        assert_eq!(frames[2].position, guides[0].position);
        assert_eq!(frames[3].position, [-1.5, 0., 10.]);
        assert_eq!(frames[4].position, guides[1].position);
    }

    #[test]
    fn two_guides_bend_the_shared_seam_and_keep_both_faces() {
        let mut g = strip(0.);
        let mut modifier = straight(0., 2.);
        let mut middle = modifier.transform;
        middle[9] = 0.5;
        middle[11] = 1.;
        modifier.guides.insert(0, middle);
        apply(std::slice::from_mut(&mut g), &[(0, 0)], &modifier).unwrap();

        assert_eq!(g.faces.len(), 2);
        let (first, second) = (&g.faces[0].0, &g.faces[1].0);
        assert_eq!(first[2], second[1]);
        assert_eq!(first[3], second[0]);
        assert_eq!(g.positions[first[0] as usize], [0., 0., 0.]);
        assert_eq!(g.positions[first[3] as usize], [0.5, 0., 1.]);
        assert_eq!(g.positions[second[3] as usize], [0., 0., 2.]);
    }

    #[test]
    fn invalid_guides_fail_before_replacing_faces() {
        let mut g = strip(0.);
        let original = g.clone();
        let error = apply(std::slice::from_mut(&mut g), &[(0, 0)], &straight(0., 0.)).unwrap_err();
        assert!(error.to_string().contains("guide length"), "{error}");
        let mut modifier = straight(0., 1.);
        modifier.guides.push(modifier.guides[0]);
        let error = apply(std::slice::from_mut(&mut g), &[(0, 0)], &modifier).unwrap_err();
        assert!(error.to_string().contains("guide segment"), "{error}");
        modifier.guides.push(modifier.guides[0]);
        let error = apply(std::slice::from_mut(&mut g), &[(0, 0)], &modifier).unwrap_err();
        assert!(error.to_string().contains("found 3"), "{error}");
        assert_eq!(g.positions, original.positions);
        assert_eq!(g.faces, original.faces);
        assert_eq!(g.ages, original.ages);
    }

    #[test]
    fn coplanar_faces_need_positive_overlap() {
        let positions = [
            [0., 0., 0.],
            [2., 0., 0.],
            [0., 2., 0.],
            [2., 2., 0.],
            [2., 0.5, 0.],
            [0.5, 2., 0.],
            [0.5, 0.5, 0.],
        ];
        let check =
            |face| check_cleanup(&positions, &[(vec![0, 1, 2], 0), (face, 0)], &[0, 0], &[0], &[false; 2]);
        check(vec![1, 2, 3]).unwrap();
        check(vec![4, 5, 3]).unwrap();
        assert!(check(vec![1, 6, 3]).is_err());
        let faces = [(vec![0, 1, 2], 0), (vec![1, 6, 3], 0)];
        assert!(check_cleanup(&positions, &faces, &[0, 0], &[0], &[true; 2]).is_err());
    }

    #[test]
    fn unsupported_intersections_report_the_group_and_elements() {
        let positions = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0.5, 0., 0.], [0., 0., 1.]];
        let mut faces = [(vec![0, 1, 2], 0), (vec![3, 2, 4], 0)];
        let error = check_cleanup(&positions, &faces, &[1, 1], &[1], &[false; 2]).unwrap_err();
        assert!(error.to_string().contains("vertex 3 on edge 0-1 in group 1"), "{error}");
        faces[1].0 = vec![2, 3, 0];
        let error = check_cleanup(&positions, &faces, &[1, 1], &[1], &[false; 2]).unwrap_err();
        assert!(error.to_string().contains("faces 1 and 0 in group 1"), "{error}");
    }
}
