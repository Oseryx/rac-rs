//! Pure-Rust in-memory binary and ASCII `.stl` parser converting triangles into a Bevy [`Mesh`]
//! with crease-angle vertex normals so curved housings look smooth while sharp flanges stay crisp.

use std::io::Cursor;

use bevy::{
    asset::RenderAssetUsages,
    mesh::{Indices, Mesh, PrimitiveTopology},
    prelude::Vec3,
};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum StlLoadError {
    #[error("STL byte buffer is empty")]
    EmptyBuffer,
    #[error("Failed to parse STL geometry: {0}")]
    Io(#[from] std::io::Error),
    #[error("STL mesh contains no valid non-degenerate triangles")]
    NoValidTriangles,
}

/// Default crease threshold (`35°`): faces meeting at a shallower angle share smooth normals;
/// sharper mechanical edges stay crisp.
const CREASE_COS_THRESHOLD: f32 = 0.819_152; // cos(35 deg)

/// Parses an in-memory binary or ASCII `.stl` byte slice into a Bevy `TriangleList` [`Mesh`].
pub fn parse_stl_bytes_to_mesh(bytes: &[u8]) -> Result<Mesh, StlLoadError> {
    if bytes.is_empty() {
        return Err(StlLoadError::EmptyBuffer);
    }

    let mut cursor = Cursor::new(bytes);
    let indexed = stl_io::read_stl(&mut cursor)?;

    if indexed.faces.is_empty() || indexed.vertices.is_empty() {
        return Err(StlLoadError::NoValidTriangles);
    }

    // 1. Compute geometric area-weighted & unit normals per face, filtering zero-area slivers.
    struct ValidFace {
        v_idx: [usize; 3],
        unit_normal: Vec3,
    }

    let mut valid_faces = Vec::with_capacity(indexed.faces.len());
    let mut vertex_to_faces: Vec<Vec<usize>> = vec![Vec::new(); indexed.vertices.len()];

    for face in &indexed.faces {
        let p0 = Vec3::from_array(indexed.vertices[face.vertices[0]].0);
        let p1 = Vec3::from_array(indexed.vertices[face.vertices[1]].0);
        let p2 = Vec3::from_array(indexed.vertices[face.vertices[2]].0);

        if !p0.is_finite() || !p1.is_finite() || !p2.is_finite() {
            continue;
        }

        let cross = (p1 - p0).cross(p2 - p0);
        let len_sq = cross.length_squared();
        if len_sq < 1e-18 {
            continue;
        }
        let unit_normal = cross / len_sq.sqrt();

        let valid_idx = valid_faces.len();
        for &vi in &face.vertices {
            vertex_to_faces[vi].push(valid_idx);
        }
        valid_faces.push(ValidFace {
            v_idx: face.vertices,
            unit_normal,
        });
    }

    if valid_faces.is_empty() {
        return Err(StlLoadError::NoValidTriangles);
    }

    // 2. Emit unindexed or crease-split triangle corners with crease-averaged normals.
    let corner_count = valid_faces.len() * 3;
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(corner_count);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(corner_count);
    let mut indices: Vec<u32> = Vec::with_capacity(corner_count);

    for face in &valid_faces {
        for &vi in &face.v_idx {
            let pos = indexed.vertices[vi].0;
            let mut accum = Vec3::ZERO;
            for &adj_face_idx in &vertex_to_faces[vi] {
                let adj_n = valid_faces[adj_face_idx].unit_normal;
                if face.unit_normal.dot(adj_n) >= CREASE_COS_THRESHOLD {
                    accum += adj_n;
                }
            }
            let n = accum.try_normalize().unwrap_or(face.unit_normal);

            let out_idx = positions.len() as u32;
            positions.push(pos);
            normals.push(n.to_array());
            indices.push(out_idx);
        }
    }

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_indices(Indices::U32(indices));

    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_ascii_stl_and_computes_unit_normals() {
        let ascii = br#"solid right_tri
facet normal 0 0 0
    outer loop
        vertex 0.0 0.0 0.0
        vertex 1.0 0.0 0.0
        vertex 0.0 1.0 0.0
    endloop
endfacet
endsolid right_tri"#;

        let mesh = parse_stl_bytes_to_mesh(ascii).expect("ASCII STL must parse");
        assert_eq!(mesh.count_vertices(), 3);
        let normals = mesh
            .attribute(Mesh::ATTRIBUTE_NORMAL)
            .and_then(|a| a.as_float3())
            .expect("normals attribute present");
        for n in normals {
            assert!((Vec3::from_array(*n) - Vec3::Z).length() < 1e-6);
        }
    }

    #[test]
    fn parses_binary_stl_written_in_memory() {
        let tris = [stl_io::Triangle {
            normal: stl_io::Normal::new([0.0, 0.0, 1.0]),
            vertices: [
                stl_io::Vertex::new([0.0, 0.0, 0.2]),
                stl_io::Vertex::new([0.5, 0.0, 0.2]),
                stl_io::Vertex::new([0.0, 0.5, 0.2]),
            ],
        }];
        let mut buf = Vec::new();
        stl_io::write_stl(&mut buf, tris.iter()).expect("write binary STL");

        let mesh = parse_stl_bytes_to_mesh(&buf).expect("Binary STL must parse");
        assert_eq!(mesh.count_vertices(), 3);
    }

    #[test]
    fn rejects_empty_and_degenerate_stl_buffers_gracefully() {
        assert!(matches!(
            parse_stl_bytes_to_mesh(&[]),
            Err(StlLoadError::EmptyBuffer)
        ));

        // Collinear zero-area triangle
        let degen = br#"solid sliver
facet normal 0 0 1
    outer loop
        vertex 0.0 0.0 0.0
        vertex 1.0 0.0 0.0
        vertex 2.0 0.0 0.0
    endloop
endfacet
endsolid sliver"#;
        assert!(matches!(
            parse_stl_bytes_to_mesh(degen),
            Err(StlLoadError::NoValidTriangles)
        ));
    }
}
