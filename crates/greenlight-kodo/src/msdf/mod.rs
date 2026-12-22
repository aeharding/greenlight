//! Offline-baked MSDF Typography & Zero-Alloc GLES2 Text Batcher.
//!
//! Owned by the `Kodo MSDF` specialist (`t70`).
//! Strictly obeys Rule 01 (Inter 400/500/600, >=18px hard floor, zero thin hairlines)
//! and Rule 06 (zero runtime glyph rasterization, zero heap allocations per frame,
//! zero `OES_standard_derivatives` dependency on Vivante GC2000).

#[rustfmt::skip]
mod atlas_data;

pub const FALLBACK_CODEPOINT: u32 = 0xFFFD;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FontWeight {
    Regular = 0,  // 400
    Medium = 1,   // 500
    Semibold = 2, // 600
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextAlign {
    Left,
    Center,
    Right,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct TextVertex {
    pub x: f32,
    pub y: f32,
    pub u: f32,
    pub v: f32,
    pub r: f32,
    pub g: f32,
    pub b: f32,
    pub a: f32,
    /// Precomputed `atlas.px_range * (font_size_px / atlas.glyph_px)` so GLSL ES 1.00
    /// computes crisp anti-aliasing on Vivante GC2000 without `fwidth()` / `OES_standard_derivatives`.
    pub screen_px_range: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct GlyphMetric {
    pub codepoint: u32,
    pub weight: u8,
    /// Horizontal advance in normalized em units (`advance_px / glyph_px`).
    pub advance: f32,
    /// Quad bounds relative to baseline origin `(0, 0)` in normalized em units (`y` down).
    pub plane_left: f32,
    pub plane_top: f32,
    pub plane_right: f32,
    pub plane_bottom: f32,
    /// Normalized texture UV coordinates `[0..1]`.
    pub uv_left: f32,
    pub uv_top: f32,
    pub uv_right: f32,
    pub uv_bottom: f32,
}

pub struct MsdfAtlas {
    pub width: u32,
    pub height: u32,
    pub px_range: f32,
    pub glyph_px: f32,
    pub ascender: f32,
    pub descender: f32,
    pub cap_height: f32,
    /// Packed RGB8 (`width * height * 3` bytes) MSDF texture ready for `glTexImage2D(GL_RGB, GL_UNSIGNED_BYTE)`.
    pub rgb_pixels: &'static [u8],
    pub glyphs: &'static [GlyphMetric],
}

impl MsdfAtlas {
    /// Zero-cost `&'static` built-in Inter 400/500/600 MSDF atlas embedded via `include_bytes!`.
    pub fn builtin() -> &'static Self {
        &atlas_data::BUILTIN_ATLAS
    }

    /// Exact O(log N) lookup for `(weight, ch)` with no weight or replacement fallback.
    pub fn lookup_exact(&self, weight: FontWeight, ch: char) -> Option<&'static GlyphMetric> {
        let cp = ch as u32;
        let w = weight as u8;
        self.glyphs
            .binary_search_by_key(&(w, cp), |g| (g.weight, g.codepoint))
            .ok()
            .map(|i| &self.glyphs[i])
    }

    /// Look up the clean replacement fallback glyph (`U+FFFD`, or `'?'` if absent).
    pub fn fallback_glyph(&self, weight: FontWeight) -> Option<&'static GlyphMetric> {
        let w = weight as u8;
        let reg = FontWeight::Regular as u8;
        for &(try_w, try_cp) in &[
            (w, FALLBACK_CODEPOINT),
            (reg, FALLBACK_CODEPOINT),
            (w, '?' as u32),
            (reg, '?' as u32),
        ] {
            if let Ok(i) = self
                .glyphs
                .binary_search_by_key(&(try_w, try_cp), |g| (g.weight, g.codepoint))
            {
                return Some(&self.glyphs[i]);
            }
        }
        None
    }

    /// O(log N) glyph lookup with weight fallback to `Regular` and clean replacement glyph fallback
    /// for unknown non-control codepoints so missing characters never crash or vanish silently.
    pub fn lookup(&self, weight: FontWeight, ch: char) -> Option<&'static GlyphMetric> {
        let cp = ch as u32;
        let w = weight as u8;
        self.glyphs
            .binary_search_by_key(&(w, cp), |g| (g.weight, g.codepoint))
            .ok()
            .map(|i| &self.glyphs[i])
            .or_else(|| {
                self.glyphs
                    .binary_search_by_key(&(FontWeight::Regular as u8, cp), |g| {
                        (g.weight, g.codepoint)
                    })
                    .ok()
                    .map(|i| &self.glyphs[i])
            })
            .or_else(|| {
                if ch.is_control() {
                    None
                } else {
                    self.fallback_glyph(weight)
                }
            })
    }
}

/// GLSL ES 1.00 MSDF Vertex Shader (supports 3D projective `uMVP` + Settings optical feather).
pub const MSDF_VERT_SRC: &str = r#"
attribute vec2 aPos;
attribute vec2 aUv;
attribute vec4 aColor;
attribute float aPxRange;

uniform mat4 uMVP;

varying vec2 vUv;
varying vec4 vColor;
varying float vPxRange;
varying float vPlaneY;

void main() {
    vUv = aUv;
    vColor = aColor;
    vPxRange = aPxRange;
    vPlaneY = aPos.y;
    gl_Position = uMVP * vec4(aPos, 0.0, 1.0);
}
"#;

/// GLSL ES 1.00 MSDF Fragment Shader (zero `OES_standard_derivatives`, GC2000-safe!).
/// `uFeather`: x=enabled (0 or 1), y=topFadeStart (130), z=topFadeEnd (161), w=bottomFadeStart (424)
pub const MSDF_FRAG_SRC: &str = r#"
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif

uniform sampler2D uAtlas;
uniform vec4 uFeather; // (enable, top0, top1, bot0)
uniform vec2 uFeatherBot; // (botMid=458, botEnd=476)

varying vec2 vUv;
varying vec4 vColor;
varying float vPxRange;
varying float vPlaneY;

float median3(float r, float g, float b) {
    return max(min(r, g), min(max(r, g), b));
}

void main() {
    vec3 msd = texture2D(uAtlas, vUv).rgb;
    float sd = median3(msd.r, msd.g, msd.b);
    float screenPxDist = max(vPxRange, 1.0) * (sd - 0.5);
    float alpha = clamp(screenPxDist + 0.5, 0.0, 1.0);
    if (uFeather.x > 0.5) {
        float topM = smoothstep(uFeather.y, uFeather.z, vPlaneY);
        float botM = mix(
            1.0,
            mix(0.36, 0.0, smoothstep(uFeatherBot.x, uFeatherBot.y, vPlaneY)),
            smoothstep(uFeather.w, uFeatherBot.x, vPlaneY)
        );
        alpha *= topM * botM;
    }
    float a = alpha * vColor.a;
    if (a < 0.004) discard;
    gl_FragColor = vec4(vColor.rgb * a, a);
}
"#;

/// Zero-alloc MSDF triangle batcher (pre-allocates vertex buffer once at init).
pub struct TextBatcher {
    atlas: &'static MsdfAtlas,
    verts: Vec<TextVertex>,
}

impl TextBatcher {
    pub fn new(atlas: &'static MsdfAtlas, max_glyphs: usize) -> Self {
        Self {
            atlas,
            verts: Vec::with_capacity(max_glyphs * 6),
        }
    }

    pub fn atlas(&self) -> &'static MsdfAtlas {
        self.atlas
    }

    pub fn clear(&mut self) {
        self.verts.clear();
    }

    pub fn vertices(&self) -> &[TextVertex] {
        &self.verts
    }

    pub fn measure_width(&self, text: &str, weight: FontWeight, size_px: f32) -> f32 {
        if size_px <= 0.0 {
            return 0.0;
        }
        let mut w = 0.0f32;
        for ch in text.chars() {
            if let Some(g) = self.atlas.lookup(weight, ch) {
                w += g.advance * size_px;
            }
        }
        w
    }

    /// Measure width using fixed tabular digit cells (`'0'` advance for `'0'..='9'`) so live
    /// telemetry counters never jitter horizontally (zero heap allocations).
    pub fn measure_tabular_width(&self, text: &str, weight: FontWeight, size_px: f32) -> f32 {
        if size_px <= 0.0 {
            return 0.0;
        }
        let digit_adv = self
            .atlas
            .lookup(weight, '0')
            .map(|g| g.advance * size_px)
            .unwrap_or(0.6 * size_px);
        let mut w = 0.0f32;
        for ch in text.chars() {
            if ch.is_ascii_digit() {
                w += digit_adv;
            } else if let Some(g) = self.atlas.lookup(weight, ch) {
                w += g.advance * size_px;
            }
        }
        w
    }

    /// Push text with fixed tabular digit cells (`'0'..='9'` centered inside `'0'`'s advance box)
    /// for rock-steady live automotive telemetry readouts (zero heap allocations).
    #[allow(clippy::too_many_arguments)]
    pub fn push_tabular_text(
        &mut self,
        text: &str,
        x: f32,
        y_middle: f32,
        weight: FontWeight,
        size_px: f32,
        align: TextAlign,
        color: [f32; 4],
    ) {
        if text.is_empty() || size_px <= 0.0 {
            return;
        }
        let digit_adv = self
            .atlas
            .lookup(weight, '0')
            .map(|g| g.advance * size_px)
            .unwrap_or(0.6 * size_px);
        let total_w = self.measure_tabular_width(text, weight, size_px);
        let mut pen_x = match align {
            TextAlign::Left => x,
            TextAlign::Center => x - total_w * 0.5,
            TextAlign::Right => x - total_w,
        };
        let baseline_y = y_middle + (self.atlas.cap_height * 0.5) * size_px;
        let screen_px_range = (self.atlas.px_range * (size_px / self.atlas.glyph_px)).max(1.0);

        for ch in text.chars() {
            let Some(g) = self.atlas.lookup(weight, ch) else {
                continue;
            };
            let cell_w = if ch.is_ascii_digit() {
                digit_adv
            } else {
                g.advance * size_px
            };
            let glyph_x = if ch.is_ascii_digit() {
                pen_x + (cell_w - g.advance * size_px) * 0.5
            } else {
                pen_x
            };
            if g.uv_right > g.uv_left && g.uv_bottom > g.uv_top {
                if self.verts.len() + 6 > self.verts.capacity() {
                    break;
                }
                let x0 = glyph_x + g.plane_left * size_px;
                let x1 = glyph_x + g.plane_right * size_px;
                let y0 = baseline_y + g.plane_top * size_px;
                let y1 = baseline_y + g.plane_bottom * size_px;
                let mk = |px, py, u, v| TextVertex {
                    x: px,
                    y: py,
                    u,
                    v,
                    r: color[0],
                    g: color[1],
                    b: color[2],
                    a: color[3],
                    screen_px_range,
                };
                let tl = mk(x0, y0, g.uv_left, g.uv_top);
                let tr = mk(x1, y0, g.uv_right, g.uv_top);
                let bl = mk(x0, y1, g.uv_left, g.uv_bottom);
                let br = mk(x1, y1, g.uv_right, g.uv_bottom);
                self.verts.extend_from_slice(&[tl, bl, tr, tr, bl, br]);
            }
            pen_x += cell_w;
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn push_text(
        &mut self,
        text: &str,
        x: f32,
        y_middle: f32,
        weight: FontWeight,
        size_px: f32,
        align: TextAlign,
        color: [f32; 4],
    ) {
        self.push_text_scaled(text, x, y_middle, weight, size_px, align, color, 1.0, 1.0);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn push_text_scaled(
        &mut self,
        text: &str,
        x: f32,
        y_middle: f32,
        weight: FontWeight,
        size_px: f32,
        align: TextAlign,
        color: [f32; 4],
        sx: f32,
        sy: f32,
    ) {
        if text.is_empty() || size_px <= 0.0 || sx <= 0.0 || sy <= 0.0 {
            return;
        }
        let total_w = self.measure_width(text, weight, size_px) * sx;
        let mut pen_x = match align {
            TextAlign::Left => x,
            TextAlign::Center => x - total_w * 0.5,
            TextAlign::Right => x - total_w,
        };
        let baseline_y = y_middle + (self.atlas.cap_height * 0.5) * size_px * sy;
        let screen_px_range =
            (self.atlas.px_range * (size_px / self.atlas.glyph_px) * sx.min(sy)).max(1.0);

        for ch in text.chars() {
            let Some(g) = self.atlas.lookup(weight, ch) else {
                continue;
            };
            if g.uv_right > g.uv_left && g.uv_bottom > g.uv_top {
                if self.verts.len() + 6 > self.verts.capacity() {
                    break;
                }
                let x0 = pen_x + g.plane_left * size_px * sx;
                let x1 = pen_x + g.plane_right * size_px * sx;
                let y0 = baseline_y + g.plane_top * size_px * sy;
                let y1 = baseline_y + g.plane_bottom * size_px * sy;
                let mk = |px, py, u, v| TextVertex {
                    x: px,
                    y: py,
                    u,
                    v,
                    r: color[0],
                    g: color[1],
                    b: color[2],
                    a: color[3],
                    screen_px_range,
                };
                let tl = mk(x0, y0, g.uv_left, g.uv_top);
                let tr = mk(x1, y0, g.uv_right, g.uv_top);
                let bl = mk(x0, y1, g.uv_left, g.uv_bottom);
                let br = mk(x1, y1, g.uv_right, g.uv_bottom);
                self.verts.extend_from_slice(&[tl, bl, tr, tr, bl, br]);
            }
            pen_x += g.advance * size_px * sx;
        }
    }

    /// Measure exact rendered width of `push_truncated(text, max_w, ..., weight, size_px, ...)`.
    pub fn measure_truncated(
        &self,
        text: &str,
        max_w: f32,
        weight: FontWeight,
        size_px: f32,
    ) -> f32 {
        if text.is_empty() || max_w <= 0.0 || size_px <= 0.0 {
            return 0.0;
        }
        let full_w = self.measure_width(text, weight, size_px);
        if full_w <= max_w {
            return full_w;
        }
        let ell_w = self.measure_width("…", weight, size_px);
        let budget = (max_w - ell_w).max(0.0);
        let mut acc = 0.0f32;
        let mut end_byte = 0usize;
        for (idx, ch) in text.char_indices() {
            let cw = self
                .atlas
                .lookup(weight, ch)
                .map(|g| g.advance * size_px)
                .unwrap_or(0.0);
            if acc + cw > budget {
                break;
            }
            acc += cw;
            end_byte = idx + ch.len_utf8();
        }
        let prefix = text[..end_byte].trim_end_matches(' ');
        let prefix_w = if prefix.len() == end_byte {
            acc
        } else {
            self.measure_width(prefix, weight, size_px)
        };
        prefix_w + ell_w
    }

    #[allow(clippy::too_many_arguments)]
    pub fn push_truncated(
        &mut self,
        text: &str,
        max_w: f32,
        x: f32,
        y_middle: f32,
        weight: FontWeight,
        size_px: f32,
        align: TextAlign,
        color: [f32; 4],
    ) {
        if text.is_empty() || max_w <= 0.0 || size_px <= 0.0 {
            return;
        }
        if self.measure_width(text, weight, size_px) <= max_w {
            self.push_text(text, x, y_middle, weight, size_px, align, color);
            return;
        }
        let ell_w = self.measure_width("…", weight, size_px);
        let budget = (max_w - ell_w).max(0.0);
        let mut acc = 0.0f32;
        let mut end_byte = 0usize;
        for (idx, ch) in text.char_indices() {
            let cw = self
                .atlas
                .lookup(weight, ch)
                .map(|g| g.advance * size_px)
                .unwrap_or(0.0);
            if acc + cw > budget {
                break;
            }
            acc += cw;
            end_byte = idx + ch.len_utf8();
        }
        // Trim trailing whitespace before the ellipsis without allocating.
        let prefix = text[..end_byte].trim_end_matches(' ');
        let prefix_w = if prefix.len() == end_byte {
            acc
        } else {
            self.measure_width(prefix, weight, size_px)
        };
        let total_w = prefix_w + ell_w;
        let start_x = match align {
            TextAlign::Left => x,
            TextAlign::Center => x - total_w * 0.5,
            TextAlign::Right => x - total_w,
        };
        self.push_text(
            prefix,
            start_x,
            y_middle,
            weight,
            size_px,
            TextAlign::Left,
            color,
        );
        self.push_text(
            "…",
            start_x + prefix_w,
            y_middle,
            weight,
            size_px,
            TextAlign::Left,
            color,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn push_wrapped(
        &mut self,
        text: &str,
        max_w: f32,
        max_lines: usize,
        line_height: f32,
        x: f32,
        y_first_middle: f32,
        weight: FontWeight,
        size_px: f32,
        align: TextAlign,
        color: [f32; 4],
    ) {
        if max_lines == 0 || max_w <= 0.0 || size_px <= 0.0 {
            return;
        }
        if max_lines == 1 {
            self.push_truncated(
                text.trim(),
                max_w,
                x,
                y_first_middle,
                weight,
                size_px,
                align,
                color,
            );
            return;
        }
        let space_w = self.measure_width(" ", weight, size_px);
        let mut line_idx = 0usize;
        let mut line_start = 0usize;
        let mut line_end = 0usize;
        let mut line_w = 0.0f32;

        let bytes = text.as_bytes();
        let mut i = 0usize;
        while i < bytes.len() {
            while i < bytes.len() && bytes[i] == b' ' {
                i += 1;
            }
            if i >= bytes.len() {
                break;
            }
            let w_start = i;
            while i < bytes.len() && bytes[i] != b' ' {
                i += 1;
            }
            let word = &text[w_start..i];
            let ww = self.measure_width(word, weight, size_px);
            if line_end == line_start {
                line_start = w_start;
                line_end = i;
                line_w = ww;
            } else if line_w + space_w + ww <= max_w {
                line_end = i;
                line_w += space_w + ww;
            } else {
                let y = y_first_middle + line_idx as f32 * line_height;
                self.push_truncated(
                    &text[line_start..line_end],
                    max_w,
                    x,
                    y,
                    weight,
                    size_px,
                    align,
                    color,
                );
                line_idx += 1;
                if line_idx + 1 >= max_lines {
                    let y_last = y_first_middle + line_idx as f32 * line_height;
                    self.push_truncated(
                        text[w_start..].trim_end(),
                        max_w,
                        x,
                        y_last,
                        weight,
                        size_px,
                        align,
                        color,
                    );
                    return;
                }
                line_start = w_start;
                line_end = i;
                line_w = ww;
            }
        }
        if line_end > line_start && line_idx < max_lines {
            let y = y_first_middle + line_idx as f32 * line_height;
            self.push_truncated(
                &text[line_start..line_end],
                max_w,
                x,
                y,
                weight,
                size_px,
                align,
                color,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL_WEIGHTS: [FontWeight; 3] = [
        FontWeight::Regular,
        FontWeight::Medium,
        FontWeight::Semibold,
    ];

    const KODO_REQUIRED_SYMBOLS: [char; 11] =
        ['‹', '›', '—', '…', '↱', '⏮', '⏸', '⏭', '◎', '⌂', '⏻'];

    #[test]
    fn atlas_dimensions_rgb_buffer_and_multichannel_signal() {
        let atlas = MsdfAtlas::builtin();
        assert!(atlas.width.is_power_of_two());
        assert!(atlas.height.is_power_of_two());
        let expected_len = (atlas.width as usize) * (atlas.height as usize) * 3;
        assert_eq!(atlas.rgb_pixels.len(), expected_len);
        assert!(
            atlas.rgb_pixels.len() <= 1_600_000,
            "atlas must stay <= ~1.5 MB for Vivante GC2000 (got {} bytes)",
            atlas.rgb_pixels.len()
        );
        assert!(atlas.px_range >= 2.0);
        assert!(atlas.glyph_px >= 24.0);
        assert!(atlas.cap_height > 0.5 && atlas.cap_height < 1.0);
        assert!(atlas.ascender > atlas.cap_height);
        assert!(atlas.descender < 0.0);

        // Verify genuine 3-channel MSDF (R, G, B diverge around sharp corners!)
        let mut diverged_texels = 0usize;
        #[allow(clippy::chunks_exact_to_as_chunks)]
        for px in atlas.rgb_pixels.chunks_exact(3) {
            if px[0] != px[1] || px[1] != px[2] {
                diverged_texels += 1;
            }
        }
        assert!(
            diverged_texels > 10_000,
            "expected substantial multi-channel RGB divergence across MSDF corners (got {diverged_texels})"
        );
    }

    #[test]
    fn glyph_table_strictly_sorted_and_uvs_valid() {
        let atlas = MsdfAtlas::builtin();
        assert!(!atlas.glyphs.is_empty());

        for win in atlas.glyphs.windows(2) {
            let k0 = (win[0].weight, win[0].codepoint);
            let k1 = (win[1].weight, win[1].codepoint);
            assert!(
                k0 < k1,
                "glyph table not strictly sorted at {k0:?} vs {k1:?}"
            );
        }

        for g in atlas.glyphs {
            assert!(g.weight <= FontWeight::Semibold as u8);
            assert!(g.advance >= 0.0 && g.advance.is_finite());
            assert!(g.uv_left >= 0.0 && g.uv_left <= 1.0);
            assert!(g.uv_right >= 0.0 && g.uv_right <= 1.0);
            assert!(g.uv_top >= 0.0 && g.uv_top <= 1.0);
            assert!(g.uv_bottom >= 0.0 && g.uv_bottom <= 1.0);
            assert!(g.uv_right >= g.uv_left);
            assert!(g.uv_bottom >= g.uv_top);
        }
    }

    #[test]
    fn ascii_latin1_and_kodo_symbols_present_across_all_weights() {
        let atlas = MsdfAtlas::builtin();

        for weight in ALL_WEIGHTS {
            // Printable ASCII (0x20..=0x7E)
            for cp in 0x20u32..=0x7Eu32 {
                let ch = char::from_u32(cp).unwrap();
                let g = atlas
                    .lookup_exact(weight, ch)
                    .unwrap_or_else(|| panic!("missing ASCII U+{cp:04X} for {weight:?}"));
                assert!(g.advance > 0.0);
                if cp != 0x20 {
                    assert!(
                        g.uv_right > g.uv_left && g.uv_bottom > g.uv_top,
                        "ASCII U+{cp:04X} ({weight:?}) has empty UV box"
                    );
                }
            }

            // Latin-1 Supplement (0xA0..=0xFF, incl. deg °, middot ·, plus-minus ±)
            for cp in 0xA0u32..=0xFFu32 {
                let ch = char::from_u32(cp).unwrap();
                let g = atlas
                    .lookup_exact(weight, ch)
                    .unwrap_or_else(|| panic!("missing Latin-1 U+{cp:04X} for {weight:?}"));
                if cp != 0xA0 && cp != 0xAD {
                    assert!(
                        g.uv_right > g.uv_left && g.uv_bottom > g.uv_top,
                        "Latin-1 U+{cp:04X} ({weight:?}) has empty UV box"
                    );
                }
            }

            // Required Kodo UI symbols
            for ch in KODO_REQUIRED_SYMBOLS {
                let g = atlas.lookup_exact(weight, ch).unwrap_or_else(|| {
                    panic!(
                        "missing Kodo symbol '{ch}' (U+{:04X}) for {weight:?}",
                        ch as u32
                    )
                });
                assert!(g.advance > 0.0);
                assert!(
                    g.uv_right > g.uv_left && g.uv_bottom > g.uv_top,
                    "Kodo symbol '{ch}' ({weight:?}) has empty UV box"
                );
            }

            // Clean fallback glyph U+FFFD
            let fb = atlas
                .lookup_exact(weight, '\u{FFFD}')
                .expect("missing U+FFFD fallback glyph");
            assert!(fb.advance > 0.0);
            assert!(fb.uv_right > fb.uv_left && fb.uv_bottom > fb.uv_top);
        }
    }

    #[test]
    fn tabular_digits_have_uniform_advance_per_weight() {
        let atlas = MsdfAtlas::builtin();
        let batcher = TextBatcher::new(atlas, 64);

        for weight in ALL_WEIGHTS {
            let adv0 = atlas.lookup_exact(weight, '0').unwrap().advance;
            assert!(adv0 > 0.4 && adv0 < 0.9);
            for d in '1'..='9' {
                let adv = atlas.lookup_exact(weight, d).unwrap().advance;
                assert!(
                    (adv - adv0).abs() < 1e-6,
                    "digit '{d}' ({weight:?}) advance {adv} != '0' advance {adv0}"
                );
            }

            // Real automotive telemetry strings must have zero horizontal jitter
            let w_a = batcher.measure_width("91.5 MHz", weight, 68.0);
            let w_b = batcher.measure_width("11.1 MHz", weight, 68.0);
            let w_c = batcher.measure_width("88.7 MHz", weight, 68.0);
            assert!((w_a - w_b).abs() < 1e-3);
            assert!((w_a - w_c).abs() < 1e-3);
        }

        // Verify distinct optical progression across weights (Regular < Medium < Semibold)
        let r0 = atlas
            .lookup_exact(FontWeight::Regular, '0')
            .unwrap()
            .advance;
        let m0 = atlas.lookup_exact(FontWeight::Medium, '0').unwrap().advance;
        let s0 = atlas
            .lookup_exact(FontWeight::Semibold, '0')
            .unwrap()
            .advance;
        assert!(r0 < m0 && m0 < s0);
    }

    #[test]
    fn fallback_glyph_handles_unknown_codepoints_safely() {
        let atlas = MsdfAtlas::builtin();
        let mut batcher = TextBatcher::new(atlas, 32);

        // Missing visible codepoints fall back cleanly to U+FFFD (never crash or vanish silently)
        for unknown in ['🚗', 'Ж', '中', '∑'] {
            let g = atlas
                .lookup(FontWeight::Medium, unknown)
                .expect("unknown visible char must resolve to fallback glyph");
            assert_eq!(g.codepoint, FALLBACK_CODEPOINT);
            assert_eq!(g.weight, FontWeight::Medium as u8);
            assert!(g.uv_right > g.uv_left && g.uv_bottom > g.uv_top);
        }

        // Control chars do not produce tofu boxes
        assert!(atlas.lookup(FontWeight::Regular, '\n').is_none());
        assert!(atlas.lookup(FontWeight::Regular, '\0').is_none());

        batcher.push_text(
            "A🚗B",
            0.0,
            100.0,
            FontWeight::Medium,
            24.0,
            TextAlign::Left,
            [1.0, 1.0, 1.0, 1.0],
        );
        // 3 visible glyphs ('A', fallback, 'B') => 18 vertices
        assert_eq!(batcher.vertices().len(), 18);
    }

    #[test]
    fn shaders_are_strict_glsl_es_100_without_derivatives() {
        for (name, src) in [("vert", MSDF_VERT_SRC), ("frag", MSDF_FRAG_SRC)] {
            assert!(
                !src.contains("OES_standard_derivatives"),
                "{name} shader must not require OES_standard_derivatives"
            );
            assert!(
                !src.contains("fwidth"),
                "{name} shader must not call fwidth()"
            );
            assert!(!src.contains("dFdx"), "{name} shader must not call dFdx()");
            assert!(!src.contains("dFdy"), "{name} shader must not call dFdy()");
            assert!(
                !src.contains("#version 300"),
                "{name} shader must be GLSL ES 1.00"
            );
        }
        assert!(MSDF_VERT_SRC.contains("uMVP"));
        assert!(MSDF_FRAG_SRC.contains("median3"));
        assert!(MSDF_FRAG_SRC.contains("texture2D"));
    }

    #[test]
    fn zero_alloc_batcher_never_reallocates_even_on_overflow() {
        let atlas = MsdfAtlas::builtin();
        let max_glyphs = 16;
        let mut batcher = TextBatcher::new(atlas, max_glyphs);
        let init_ptr = batcher.verts.as_ptr();
        let init_cap = batcher.verts.capacity();
        assert_eq!(init_cap, max_glyphs * 6);

        // Push a long string exceeding capacity (> 16 visible glyphs)
        batcher.push_text(
            "Debussy — Clair de Lune · Los Angeles Philharmonic",
            20.0,
            240.0,
            FontWeight::Regular,
            24.0,
            TextAlign::Left,
            [1.0, 1.0, 1.0, 1.0],
        );
        assert_eq!(batcher.vertices().len(), max_glyphs * 6);
        assert_eq!(batcher.verts.as_ptr(), init_ptr);
        assert_eq!(batcher.verts.capacity(), init_cap);

        // Clear and reuse without reallocating
        batcher.clear();
        assert_eq!(batcher.vertices().len(), 0);
        batcher.push_text(
            "91.5 MHz",
            400.0,
            200.0,
            FontWeight::Medium,
            68.0,
            TextAlign::Center,
            [1.0, 1.0, 1.0, 1.0],
        );
        assert_eq!(batcher.vertices().len(), 7 * 6); // space emits 0 quads
        assert_eq!(batcher.verts.as_ptr(), init_ptr);
        assert_eq!(batcher.verts.capacity(), init_cap);
    }

    #[test]
    fn alignment_scaling_and_screen_px_range() {
        let atlas = MsdfAtlas::builtin();
        let mut batcher = TextBatcher::new(atlas, 64);

        let text = "CarPlay";
        let size = 52.0;
        let w = batcher.measure_width(text, FontWeight::Medium, size);
        assert!(w > 120.0 && w < 260.0);

        // Left vs Center vs Right X-shift exactness
        batcher.push_text(
            text,
            400.0,
            240.0,
            FontWeight::Medium,
            size,
            TextAlign::Left,
            [1.0; 4],
        );
        let left_x0 = batcher.vertices()[0].x;
        let expected_px_range = (atlas.px_range * (size / atlas.glyph_px)).max(1.0);
        assert!((batcher.vertices()[0].screen_px_range - expected_px_range).abs() < 1e-5);

        batcher.clear();
        batcher.push_text(
            text,
            400.0,
            240.0,
            FontWeight::Medium,
            size,
            TextAlign::Center,
            [1.0; 4],
        );
        let center_x0 = batcher.vertices()[0].x;
        assert!(((left_x0 - center_x0) - w * 0.5).abs() < 1e-3);

        batcher.clear();
        batcher.push_text(
            text,
            400.0,
            240.0,
            FontWeight::Medium,
            size,
            TextAlign::Right,
            [1.0; 4],
        );
        let right_x0 = batcher.vertices()[0].x;
        assert!(((left_x0 - right_x0) - w).abs() < 1e-3);

        // Non-uniform scale respects min(sx, sy) for crisp AA
        batcher.clear();
        batcher.push_text_scaled(
            "FM",
            100.0,
            100.0,
            FontWeight::Semibold,
            32.0,
            TextAlign::Left,
            [1.0; 4],
            0.75,
            0.50,
        );
        let scaled_range = (atlas.px_range * (32.0 / atlas.glyph_px) * 0.50).max(1.0);
        assert!((batcher.vertices()[0].screen_px_range - scaled_range).abs() < 1e-5);
    }

    #[test]
    fn push_truncated_fits_within_budget_with_ellipsis() {
        let atlas = MsdfAtlas::builtin();
        let mut batcher = TextBatcher::new(atlas, 128);
        let init_ptr = batcher.verts.as_ptr();

        let long_text = "Debussy — Clair de Lune · Los Angeles Philharmonic";
        let max_w = 240.0;
        let size = 22.0;

        batcher.push_truncated(
            long_text,
            max_w,
            40.0,
            300.0,
            FontWeight::Regular,
            size,
            TextAlign::Left,
            [1.0; 4],
        );

        let verts = batcher.vertices();
        assert!(!verts.is_empty());
        assert_eq!(batcher.verts.as_ptr(), init_ptr); // zero alloc

        // Last emitted quad must be the ellipsis '…' UV rect
        let ell = atlas.lookup_exact(FontWeight::Regular, '…').unwrap();
        let last_tl = verts[verts.len() - 6];
        assert!((last_tl.u - ell.uv_left).abs() < 1e-6);
        assert!((last_tl.v - ell.uv_top).abs() < 1e-6);

        // Rightmost vertex should fit within start_x + max_w (+ tiny MSDF pad)
        let pad_px = (3.5 / atlas.glyph_px) * size;
        let max_x = verts.iter().map(|v| v.x).fold(f32::NEG_INFINITY, f32::max);
        assert!(
            max_x <= 40.0 + max_w + pad_px,
            "truncated text overflowed max_w: max_x={max_x}, budget={}",
            40.0 + max_w + pad_px
        );
    }

    #[test]
    fn push_wrapped_handles_zero_single_and_multi_line() {
        let atlas = MsdfAtlas::builtin();
        let mut batcher = TextBatcher::new(atlas, 256);
        let init_ptr = batcher.verts.as_ptr();

        let prose = "Khruangbin — Time (You and I) · Morning Becomes Eclectic";
        let size = 22.0;
        let line_h = 28.0;

        // max_lines == 0 emits nothing
        batcher.push_wrapped(
            prose,
            220.0,
            0,
            line_h,
            40.0,
            100.0,
            FontWeight::Regular,
            size,
            TextAlign::Left,
            [1.0; 4],
        );
        assert!(batcher.vertices().is_empty());

        // max_lines == 1 strictly stays on 1 line and truncates with ellipsis
        batcher.push_wrapped(
            prose,
            220.0,
            1,
            line_h,
            40.0,
            100.0,
            FontWeight::Regular,
            size,
            TextAlign::Left,
            [1.0; 4],
        );
        assert!(!batcher.vertices().is_empty());
        let max_y_1 = batcher
            .vertices()
            .iter()
            .map(|v| v.y)
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(
            max_y_1 < 100.0 + line_h,
            "max_lines=1 spilled onto a second line (max_y={max_y_1})"
        );
        let ell = atlas.lookup_exact(FontWeight::Regular, '…').unwrap();
        let last_tl_1 = batcher.vertices()[batcher.vertices().len() - 6];
        assert!((last_tl_1.u - ell.uv_left).abs() < 1e-6);

        // max_lines == 2 emits 2 distinct rows and truncates overflow on line 2
        batcher.clear();
        batcher.push_wrapped(
            prose,
            220.0,
            2,
            line_h,
            40.0,
            100.0,
            FontWeight::Regular,
            size,
            TextAlign::Left,
            [1.0; 4],
        );
        let verts = batcher.vertices();
        assert!(!verts.is_empty());
        let min_y_2 = verts.iter().map(|v| v.y).fold(f32::INFINITY, f32::min);
        let max_y_2 = verts.iter().map(|v| v.y).fold(f32::NEG_INFINITY, f32::max);
        assert!(
            max_y_2 - min_y_2 > line_h * 0.9,
            "expected 2 wrapped lines (span = {})",
            max_y_2 - min_y_2
        );
        let last_tl_2 = verts[verts.len() - 6];
        assert!((last_tl_2.u - ell.uv_left).abs() < 1e-6);
        assert_eq!(batcher.verts.as_ptr(), init_ptr); // zero alloc throughout
    }
}
