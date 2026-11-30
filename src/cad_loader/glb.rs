//! In-memory `.glb` / `.gltf` CAD loader backed by Bevy's [`EmbeddedAssetRegistry`].
//!
//! Registering raw uploaded bytes under `embedded://cad_uploads/...` lets Bevy's native
//! `GltfLoader` construct full multi-primitive PBR scenes without touching `std::fs`.

use std::path::{Path, PathBuf};

use bevy::{
    asset::io::embedded::EmbeddedAssetRegistry,
    gltf::GltfAssetLabel,
    prelude::*,
    world_serialization::WorldAsset,
};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum GlbLoadError {
    #[error("glTF/GLB byte buffer is too small")]
    BufferTooSmall,
    #[error("Invalid GLB header or malformed glTF JSON")]
    InvalidFormat,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GlbKind {
    BinaryGlb,
    JsonGltf,
}

/// Validates that `bytes` starts with either the binary glTF 2.0 magic (`b"glTF"`) or valid JSON `{`.
pub fn validate_gltf_or_glb_bytes(bytes: &[u8]) -> Result<GlbKind, GlbLoadError> {
    if bytes.len() < 12 {
        return Err(GlbLoadError::BufferTooSmall);
    }
    if &bytes[0..4] == b"glTF" {
        let version = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
        if version != 2 {
            return Err(GlbLoadError::InvalidFormat);
        }
        return Ok(GlbKind::BinaryGlb);
    }

    let trimmed = bytes.iter().copied().find(|b| !b.is_ascii_whitespace());
    if trimmed == Some(b'{') && serde_json::from_slice::<serde_json::Value>(bytes).is_ok() {
        Ok(GlbKind::JsonGltf)
    } else {
        Err(GlbLoadError::InvalidFormat)
    }
}

/// Inserts raw `.glb` or `.gltf` bytes into Bevy's `embedded://` asset source and returns a `Scene(0)` handle.
pub fn load_glb_scene_from_bytes(
    embedded: &EmbeddedAssetRegistry,
    asset_server: &AssetServer,
    link_index: usize,
    upload_serial: u64,
    bytes: Vec<u8>,
) -> Result<Handle<WorldAsset>, GlbLoadError> {
    let ext = match validate_gltf_or_glb_bytes(&bytes)? {
        GlbKind::BinaryGlb => "glb",
        GlbKind::JsonGltf => "gltf",
    };

    let virtual_rel = format!("cad_uploads/link_{link_index}_v{upload_serial}.{ext}");
    embedded.insert_asset(PathBuf::from(&virtual_rel), Path::new(&virtual_rel), bytes);

    let asset_uri = format!("embedded://{virtual_rel}");
    Ok(asset_server.load(GltfAssetLabel::Scene(0).from_asset(asset_uri)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_glb_header_and_rejects_random_bytes() {
        // Minimal 12-byte GLB 2.0 header: magic "glTF", version 2, length 12
        let mut header = Vec::new();
        header.extend_from_slice(b"glTF");
        header.extend_from_slice(&2_u32.to_le_bytes());
        header.extend_from_slice(&12_u32.to_le_bytes());

        assert_eq!(
            validate_gltf_or_glb_bytes(&header).unwrap(),
            GlbKind::BinaryGlb
        );
        assert!(validate_gltf_or_glb_bytes(b"not a glb at all").is_err());
        assert!(validate_gltf_or_glb_bytes(b"short").is_err());
    }
}
