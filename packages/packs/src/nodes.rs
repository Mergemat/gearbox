use std::collections::{HashMap, HashSet};

use anyhow::{Context, Result, ensure};

use crate::unpack::{GbxHead, is_class, is_node_class, parse_head};

#[derive(Clone, Debug)]
pub struct NodeSpan {
    pub index: u32,
    pub class_id: u32,
    pub start: usize,
    pub end: Option<usize>,
}

pub struct Layout {
    pub head: GbxHead,
    pub nodes: Vec<NodeSpan>,
    pub by_start: HashMap<usize, usize>,
}

// Packed vertex attributes can contain the bytes of a VisualIndexed chunk.
// Only accept the direct index buffer recorded inside this visual by layout().
pub(crate) fn visual_indices<'a>(buf: &'a [u8], nodes: &[NodeSpan], start: usize) -> Result<&'a [u8]> {
    let i = nodes.partition_point(|n| n.start < start);
    let end = nodes.get(i).filter(|n| n.start == start).and_then(|n| n.end).context("visual without end")?;
    let buffer = nodes[i + 1..]
        .iter()
        .take_while(|n| n.start < end)
        .find(|n| n.class_id == 0x09057000 && n.index == u32::MAX)
        .context("visual without direct index buffer")?;
    let header = buffer.start.checked_sub(8).filter(|&p| p >= start).context("invalid index buffer start")?;
    let stop = buffer.end.filter(|&p| p <= end).context("invalid index buffer end")?;
    let chunk = buf.get(header..stop).context("index buffer bounds")?;
    ensure!(chunk.starts_with(&0x0906a001u32.to_le_bytes()), "invalid index buffer header");
    Ok(&chunk[4..])
}

const FACADE: [u8; 4] = 0xfacade01u32.to_le_bytes();
const SPRITE_PARAMS: [u8; 4] = 0x0901_0008u32.to_le_bytes();

pub fn layout(buf: &[u8]) -> Result<Layout> {
    let head = match parse_head(buf) {
        Some(h) => h?,
        None => anyhow::bail!("truncated GBX header"),
    };
    ensure!(!head.body_compressed, "LZO-compressed body");
    let mut nodes = Vec::new();
    let mut seen = HashSet::new();
    let main_chunked = buf.len() >= head.body_start + 4
        && is_class(
            u32::from_le_bytes(buf[head.body_start..head.body_start + 4].try_into().unwrap()) & !0xfff,
        );
    let mut stack: Vec<usize> = Vec::new();
    nodes.push(NodeSpan { index: 0, class_id: head.class_id, start: head.body_start, end: None });
    if main_chunked {
        stack.push(0);
    }
    let mut p = head.body_start;
    while p + 4 <= buf.len() {
        if buf.get(p..p + 8) == Some(&[4, 0x30, 0, 9, b'P', b'I', b'K', b'S']) {
            let size = buf.get(p + 8..p + 12).map(|b| u32::from_le_bytes(b.try_into().unwrap()) as usize);
            let end = size.and_then(|n| (p + 12).checked_add(n)).filter(|&e| e <= buf.len());
            ensure!(end.is_some(), "truncated crystal editor cache at {p}");
            p = end.unwrap();
            continue;
        }
        if buf[p..p + 4] == FACADE && !stack.is_empty() {
            let i = stack.pop().unwrap();
            nodes[i].end = Some(p + 4);
            p += 4;
            continue;
        }
        if buf.get(p..p + 8) == Some(&[1, 0xa0, 6, 9, 1, 0, 0, 0]) {
            let chunk = buf.get(p + 8..p + 12).map(|b| u32::from_le_bytes(b.try_into().unwrap()));
            ensure!(matches!(chunk, Some(0x0905_7000 | 0x0905_7001)), "invalid direct index buffer at {p}");
            nodes.push(NodeSpan { index: u32::MAX, class_id: 0x09057000, start: p + 8, end: None });
            stack.push(nodes.len() - 1);
            p += 8;
            continue;
        }
        if buf[p..p + 4] == SPRITE_PARAMS
            && let Some(chunk) = buf.get(p + 4..p + 8).map(|b| u32::from_le_bytes(b.try_into().unwrap()))
            && is_class(chunk & !0xfff)
        {
            nodes.push(NodeSpan { index: u32::MAX, class_id: chunk & !0xfff, start: p + 4, end: None });
            stack.push(nodes.len() - 1);
            p += 4;
            continue;
        }
        if p + 8 <= buf.len() {
            let w = u32::from_le_bytes(buf[p..p + 4].try_into().unwrap());
            if w != 0 && w < head.num_nodes {
                let cid = u32::from_le_bytes(buf[p + 4..p + 8].try_into().unwrap());
                if is_node_class(cid) && !head.refs.contains(&w) && seen.insert(w) {
                    let chunked = buf
                        .get(p + 8..p + 12)
                        .is_some_and(|b| is_class(u32::from_le_bytes(b.try_into().unwrap()) & !0xfff));
                    nodes.push(NodeSpan { index: w, class_id: cid, start: p + 8, end: None });
                    if chunked {
                        stack.push(nodes.len() - 1);
                    }
                    p += 8;
                    continue;
                }
            }
        }
        p += 1;
    }
    let by_start = nodes.iter().enumerate().map(|(i, n)| (n.start, i)).collect();
    Ok(Layout { head, nodes, by_start })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inline_parent_can_have_a_higher_index_than_its_children() {
        use gearbox_gbx::reader::FACADE;

        let mut buf = b"GBX\x06\0BUUR".to_vec();
        let header = [0x090bb000, 0, 4, 1, 0, 0, 4, 0, 2, 0];
        let body = [
            0x090bb000, 3, 0x0901d000, 0x0901d003, 1, 0x0400b000, 0x0400100a, FACADE, FACADE, 2, 0x0901d000,
            3, 0x0901d000, FACADE,
        ];
        buf.extend(header.into_iter().chain(body).flat_map(u32::to_le_bytes));
        let nodes = layout(&buf).unwrap().nodes;
        assert_eq!(nodes.iter().map(|n| n.index).collect::<Vec<_>>(), [0, 3, 1]);
        assert_eq!(nodes[0].end, Some(buf.len()));
        assert_eq!(nodes[1].end, Some(buf.len() - 20));
        assert_eq!(nodes[2].end, Some(buf.len() - 24));
    }

    #[test]
    fn visual_index_buffer_ignores_a_chunk_id_in_vertex_data() {
        use gearbox_gbx::reader::FACADE;
        let mut buf = b"GBX\x06\0BUUR".to_vec();
        let words = [
            0x0901e000, 0, 2, 0, // Header
            0x0900600f, 1, 0x09056000, 0x09056000, // Visual with an inline stream
            0x0906a001, 154824706, FACADE, // Packed normals containing a false chunk ID
            0x0906a001, 1, 0x09057001, 0, 0, FACADE, FACADE,
        ];
        buf.extend(words.into_iter().flat_map(u32::to_le_bytes));
        let mut nodes = layout(&buf).unwrap().nodes;
        let start = nodes[0].start;
        assert_eq!(nodes.len(), 3);
        assert_eq!(visual_indices(&buf, &nodes, start).unwrap(), &buf[buf.len() - 24..buf.len() - 4]);
        assert!(visual_indices(&buf, &nodes, nodes[1].start).is_err());
        nodes[2].end = Some(buf.len() + 1);
        assert!(visual_indices(&buf, &nodes, start).is_err());
        nodes[2].end = None;
        assert!(visual_indices(&buf, &nodes, start).is_err());
    }
}
