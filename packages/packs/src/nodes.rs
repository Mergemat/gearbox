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

// A shared reference can introduce an inline child. Only skip unshared
// attributes that end exactly at the stream's closing marker.
fn vertex_stream_end(data: &[u8]) -> Option<usize> {
    let mut r = gearbox_gbx::reader::Reader::new(data);
    let count = crate::vertex::header(&mut r).ok()?;
    if r.u32().ok()? != u32::MAX {
        return None;
    }
    for (_, _, bytes) in crate::vertex::declarations(&mut r, count).ok()? {
        r.skip(bytes).ok()?;
    }
    data[r.pos()..].starts_with(&FACADE).then_some(r.pos())
}

pub fn layout(buf: &[u8]) -> Result<Layout> {
    let head = match parse_head(buf) {
        Some(h) => h?,
        None => anyhow::bail!("truncated GBX header"),
    };
    ensure!(!head.body_compressed, "LZO-compressed body");
    let nodes = scan(buf, &head)?;
    let by_start = nodes.iter().enumerate().map(|(i, n)| (n.start, i)).collect();
    Ok(Layout { head, nodes, by_start })
}

struct InlineNode {
    index: u32,
    class_id: u32,
    chunked: bool,
    model: bool,
}

fn inline_node(buf: &[u8], head: &GbxHead, p: usize) -> Option<InlineNode> {
    let word = |p: usize| buf.get(p..p + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()));
    let (index, class_id) = (word(p)?, word(p + 4)?);
    if index == 0 || index >= head.num_nodes || head.refs.contains(&index) || !is_node_class(class_id) {
        return None;
    }
    let start = word(p + 8);
    Some(InlineNode {
        index,
        class_id,
        chunked: start.is_some_and(|chunk| is_class(chunk & !0xfff)),
        model: start.is_some_and(|version| crate::prefab::is_model_header(class_id, version)),
    })
}

fn scan(buf: &[u8], head: &GbxHead) -> Result<Vec<NodeSpan>> {
    let mut nodes = Vec::new();
    let mut seen = HashSet::new();
    let mut next = 1;
    while head.refs.contains(&next) {
        next += 1;
    }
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
        if let Some(&i) = stack.last()
            && nodes[i].start == p
            && nodes[i].class_id == crate::vertex::CLASS
            && let Some(size) = vertex_stream_end(&buf[p..])
        {
            p += size;
        }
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
        // Packed crystal indices can mimic a sprite parameters chunk and its child header.
        if buf[p..p + 4] == SPRITE_PARAMS
            && stack.last().is_none_or(|&i| nodes[i].class_id != 0x09003000)
            && let Some(chunk) = buf.get(p + 4..p + 8).map(|b| u32::from_le_bytes(b.try_into().unwrap()))
            && is_class(chunk & !0xfff)
        {
            nodes.push(NodeSpan { index: u32::MAX, class_id: chunk & !0xfff, start: p + 4, end: None });
            stack.push(nodes.len() - 1);
            p += 4;
            continue;
        }
        let out_of_order = |n: &InlineNode| (n.chunked || n.model) && !seen.contains(&n.index);
        let overlapped = || {
            (p + 1..p + 4)
                .any(|q| inline_node(buf, head, q).is_some_and(|n| n.index == next || out_of_order(&n)))
        };
        if let Some(node) = inline_node(buf, head, p)
            && (node.index == next || out_of_order(&node) && !overlapped())
        {
            nodes.push(NodeSpan { index: node.index, class_id: node.class_id, start: p + 8, end: None });
            if node.chunked {
                stack.push(nodes.len() - 1);
            }
            seen.insert(node.index);
            while head.refs.contains(&next) || seen.contains(&next) {
                next += 1;
            }
            p += 8;
            continue;
        }
        p += 1;
    }
    Ok(nodes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sprite_like_indices_do_not_consume_the_crystal_end() {
        use gearbox_gbx::reader::FACADE;

        let mut buf = b"GBX\x06\0BUUR".to_vec();
        let header = [0x09010000, 0, 2, 0];
        let body = [
            0x09010008, 0x03020000, FACADE, 1, 0x09003000, 0x09003005, 0x09010008, 0x03020000, FACADE, FACADE,
        ];
        buf.extend(header.into_iter().chain(body).flat_map(u32::to_le_bytes));
        let nodes = layout(&buf).unwrap().nodes;
        assert_eq!(nodes.iter().map(|n| n.index).collect::<Vec<_>>(), [0, u32::MAX, 1]);
        assert_eq!(nodes[0].end, Some(buf.len()));
        assert_eq!(nodes[1].end, Some(buf.len() - 28));
        assert_eq!(nodes[2].end, Some(buf.len() - 4));
    }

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
    fn misaligned_bytes_do_not_replace_the_next_node() {
        use gearbox_gbx::reader::FACADE;

        let words = |w: &[u32]| w.iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<u8>>();
        for out_of_order in [false, true] {
            let mut buf = b"GBX\x06\0BUUR".to_vec();
            let count = if out_of_order { 260 } else { 257 };
            buf.extend(words(&[0x03051000, 0, count, 256 - 2]));
            buf.extend(words(&[0, 0]));
            for index in 2..256 {
                buf.extend(words(&[4, 0, index, 0]));
            }
            buf.extend(words(&[0x0304e000]));
            buf.push(0);
            buf.extend(words(&[1, 0x03122000, 0x03122002, FACADE]));
            if out_of_order {
                buf.extend(words(&[
                    259, 0x0901d000, 0x0901d003, 257, 0x0400b000, 0x0400100a, FACADE, FACADE,
                ]));
                buf.extend(words(&[258, 0x0901d000, 0x0901d003, FACADE]));
            }
            buf.extend(words(&[256, 0x03036000, 0x03036000, FACADE, FACADE]));
            let nodes = layout(&buf).unwrap().nodes;
            let found: Vec<_> = nodes.iter().map(|n| (n.index, n.class_id)).collect();
            let mut expected = vec![(0, 0x03051000), (1, 0x03122000)];
            if out_of_order {
                expected.extend([(259, 0x0901d000), (257, 0x0400b000), (258, 0x0901d000)]);
            }
            expected.push((256, 0x03036000));
            assert_eq!(found, expected);
            assert!(nodes.iter().all(|n| n.end.is_some()));
            assert_eq!(nodes[0].end, Some(buf.len()));
        }
    }

    #[test]
    fn versioned_model_can_precede_its_lower_index_child() {
        use gearbox_gbx::reader::FACADE;

        let mut buf = b"GBX\x06\0BUUR".to_vec();
        let words =
            [0x090bb000, 0, 3, 0, 0x090bb000, 2, 0x09159000, 3, 1, 0x090bb000, 0x090bb000, FACADE, FACADE];
        buf.extend(words.into_iter().flat_map(u32::to_le_bytes));
        let nodes = layout(&buf).unwrap().nodes;
        assert_eq!(nodes.iter().map(|n| n.index).collect::<Vec<_>>(), [0, 2, 1]);
    }

    #[test]
    fn unrelated_data_does_not_replace_a_later_node() {
        use gearbox_gbx::reader::FACADE;

        for word in [0, 1, 0x00302060] {
            let mut buf = b"GBX\x06\0BUUR".to_vec();
            let words = [
                0x090bb000, 0, 3, 0, // Header
                0x090bb000, 2, 0x0a040000, word, // Data resembling node 2
                1, 0x0901e000, 0x09006001, FACADE, 2, 0x09079000, 0x09079001, FACADE, FACADE,
            ];
            buf.extend(words.into_iter().flat_map(u32::to_le_bytes));
            let nodes = layout(&buf).unwrap().nodes;
            let found: Vec<_> = nodes.iter().map(|n| (n.index, n.class_id)).collect();
            assert_eq!(found, [(0, 0x090bb000), (1, 0x0901e000), (2, 0x09079000)]);
            assert_eq!(nodes[0].end, Some(buf.len()));
        }
    }

    #[test]
    fn packed_attributes_do_not_introduce_nodes_or_end_the_stream() {
        use gearbox_gbx::reader::FACADE;

        let mut buf = b"GBX\x06\0BUUR".to_vec();
        let header = [0x0901e000, 0, 4, 0, 0x0900600f, 1, 0x09056000];
        let stream = [0x09056000, 1, 4, 1, u32::MAX, 1, 0x10a01c12, 0x80, 0x240000, 1];
        let packed = [3, 0x08010000, 0x08010008, FACADE];
        let end = [FACADE, 2, 0x090fd000, 0x090fd000, FACADE, FACADE];
        let words = header.into_iter().chain(stream).chain(packed).chain(end);
        buf.extend(words.flat_map(u32::to_le_bytes));
        let nodes = layout(&buf).unwrap().nodes;
        assert_eq!(nodes.iter().map(|n| n.index).collect::<Vec<_>>(), [0, 1, 2]);
        assert_eq!(nodes[1].end, Some(buf.len() - 20));
        assert_eq!(nodes[0].end, Some(buf.len()));
    }

    #[test]
    fn shared_vertex_stream_keeps_its_inline_child() {
        use gearbox_gbx::reader::FACADE;

        let mut buf = b"GBX\x06\0BUUR".to_vec();
        let parent = [0x09056000, 0, 2, 0, 0x09056000, 2, 1, 1];
        let child = [1, 0x09056000, 0x09056000, 2, 1, 1, u32::MAX, 1, 0x400, 0, 1];
        let words = parent.into_iter().chain(child).chain([0, 0, 0, FACADE, FACADE]);
        buf.extend(words.flat_map(u32::to_le_bytes));
        let nodes = layout(&buf).unwrap().nodes;
        assert_eq!(nodes.len(), 2);
        assert_eq!(nodes[1].end, Some(buf.len() - 4));
        assert_eq!(nodes[0].end, Some(buf.len()));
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
