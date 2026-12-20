//! Zero-dependency decoder for the pre-baked 384x308 analytical 3D Mazda Crest normal & chamfer map.
//!
//! Baked offline by `tools/kodo-atlas-baker/mazda_crest_normal.cpp` from the shared
//! `MazdaEmblemSDF` cubic-Bezier contours:
//! - `R = nx * 0.5 + 0.5` (+X right)
//! - `G = ny * 0.5 + 0.5` (+Y up, Cartesian)
//! - `B = bevel_band` (machined chamfer edge + subtle center spine ridge)
//! - `A = aa_mask` (6x6 supersampled silhouette coverage)

pub const CREST_NORMAL_WIDTH: usize = 384;
pub const CREST_NORMAL_HEIGHT: usize = 308;
pub const CREST_NORMAL_RGBA_BYTES: usize = CREST_NORMAL_WIDTH * CREST_NORMAL_HEIGHT * 4;

const GLNR_MAGIC: [u8; 4] = *b"GLNR";
const EMBEDDED_CREST_NORMAL_RLE: &[u8] = include_bytes!("../assets/mazda-crest-normal.rle");

/// Decoded RGBA8 normal & chamfer map ready for a single `glTexImage2D(GL_RGBA)` upload.
pub struct CrestNormalMap {
    pub width: usize,
    pub height: usize,
    pub rgba: Vec<u8>,
}

/// Decode the embedded `384x308` RGBA8 normal & chamfer map (`< 0.4 ms` on Cortex-A9).
pub fn decode_embedded() -> CrestNormalMap {
    decode_glnr(EMBEDDED_CREST_NORMAL_RLE)
        .filter(|m| m.width == CREST_NORMAL_WIDTH && m.height == CREST_NORMAL_HEIGHT)
        .unwrap_or_else(|| {
            eprintln!("KODO_CREST_NORMAL_ERR: embedded GLNR decode failed");
            CrestNormalMap {
                width: 1,
                height: 1,
                rgba: vec![128, 128, 0, 0],
            }
        })
}

/// Decode a `GLNR` lossless RGBA32 RLE stream, failing closed (`None`) on any truncation,
/// bad magic, zero dimensions, or pixel count mismatch.
pub fn decode_glnr(data: &[u8]) -> Option<CrestNormalMap> {
    if data.len() < 8 || data[0..4] != GLNR_MAGIC {
        return None;
    }
    let width = usize::from(u16::from_le_bytes([data[4], data[5]]));
    let height = usize::from(u16::from_le_bytes([data[6], data[7]]));
    if width == 0 || height == 0 {
        return None;
    }
    let total_pixels = width.checked_mul(height)?;
    let total_bytes = total_pixels.checked_mul(4)?;
    // Hard sanity cap (<= 16 MiB) against corrupted untrusted streams.
    if total_bytes > 16 * 1024 * 1024 {
        return None;
    }

    let mut rgba = Vec::with_capacity(total_bytes);
    let mut pos = 8usize;
    let mut decoded_pixels = 0usize;

    while pos < data.len() {
        let tag = data[pos];
        pos += 1;
        if (tag & 0x80) != 0 {
            let count = usize::from(tag & 0x7F) + 2;
            if pos + 4 > data.len() || decoded_pixels + count > total_pixels {
                return None;
            }
            let px = [data[pos], data[pos + 1], data[pos + 2], data[pos + 3]];
            pos += 4;
            for _ in 0..count {
                rgba.extend_from_slice(&px);
            }
            decoded_pixels += count;
        } else {
            let count = usize::from(tag) + 1;
            let nbytes = count * 4;
            if pos + nbytes > data.len() || decoded_pixels + count > total_pixels {
                return None;
            }
            rgba.extend_from_slice(&data[pos..pos + nbytes]);
            pos += nbytes;
            decoded_pixels += count;
        }
    }

    if decoded_pixels != total_pixels || rgba.len() != total_bytes {
        return None;
    }
    Some(CrestNormalMap {
        width,
        height,
        rgba,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_crest_normal_map_decodes_with_exact_baker_checksums() {
        let map = decode_embedded();
        assert_eq!(map.width, CREST_NORMAL_WIDTH);
        assert_eq!(map.height, CREST_NORMAL_HEIGHT);
        assert_eq!(map.rgba.len(), CREST_NORMAL_RGBA_BYTES);

        let (mut opaque, mut aa) = (0usize, 0usize);
        let (mut min_r, mut max_r) = (255u8, 0u8);
        let (mut min_g, mut max_g) = (255u8, 0u8);
        for px in map.rgba.as_chunks::<4>().0 {
            if px[3] > 0 {
                min_r = min_r.min(px[0]);
                max_r = max_r.max(px[0]);
                min_g = min_g.min(px[1]);
                max_g = max_g.max(px[1]);
            }
            if px[3] == 255 {
                opaque += 1;
            } else if px[3] > 0 {
                aa += 1;
            }
        }
        assert_eq!(opaque, 27_564, "opaque pixel count must match baker SSOT");
        assert_eq!(aa, 4_348, "anti-aliased pixel count must match baker SSOT");
        assert!(min_r <= 12 && max_r >= 243, "R range [{min_r}..{max_r}]");
        assert!(min_g <= 12 && max_g >= 243, "G range [{min_g}..{max_g}]");
    }

    #[test]
    fn decode_glnr_rejects_malformed_or_truncated_streams() {
        assert!(decode_glnr(b"").is_none());
        assert!(decode_glnr(b"BAD!xxxx").is_none());
        // Valid header for 2x1 but truncated stream
        assert!(decode_glnr(&[b'G', b'L', b'N', b'R', 2, 0, 1, 0, 0x00, 1, 2, 3]).is_none());
        // Overflow past expected pixel count
        assert!(decode_glnr(&[b'G', b'L', b'N', b'R', 1, 0, 1, 0, 0x80, 1, 2, 3, 4]).is_none());
        // Valid 3x1: repeat 2 + literal 1
        let valid = [
            b'G', b'L', b'N', b'R', 3, 0, 1, 0, 0x80, 10, 20, 30, 40, 0x00, 50, 60, 70, 80,
        ];
        let m = decode_glnr(&valid).expect("valid stream");
        assert_eq!(m.width, 3);
        assert_eq!(m.height, 1);
        assert_eq!(m.rgba, vec![10, 20, 30, 40, 10, 20, 30, 40, 50, 60, 70, 80]);
    }
}
