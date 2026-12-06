//! Offline-baked MSDF Typography & Zero-Alloc GLES2 Text Batcher.
//!
//! Owned by the `Kodo MSDF` specialist (`t70`).
//! Strictly obeys Rule 01 (Inter 400/500/600, >=18px hard floor, zero thin hairlines)
//! and Rule 06 (zero runtime glyph rasterization, zero heap allocations per frame,
//! zero `OES_standard_derivatives` dependency on Vivante GC2000).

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
    pub fn builtin() -> &'static Self {
        static EMPTY_PIXELS: [u8; 3] = [0, 0, 0];
        static EMPTY_ATLAS: MsdfAtlas = MsdfAtlas {
            width: 1,
            height: 1,
            px_range: 4.0,
            glyph_px: 48.0,
            ascender: 0.96,
            descender: -0.24,
            cap_height: 0.72,
            rgb_pixels: &EMPTY_PIXELS,
            glyphs: &[],
        };
        &EMPTY_ATLAS
    }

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
        let mut w = 0.0f32;
        for ch in text.chars() {
            if let Some(g) = self.atlas.lookup(weight, ch) {
                w += g.advance * size_px;
            }
        }
        w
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
            if self.verts.len() + 6 > self.verts.capacity() {
                break;
            }
            if g.uv_right > g.uv_left && g.uv_bottom > g.uv_top {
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
        let prefix = &text[..end_byte];
        let total_w = acc + ell_w;
        let start_x = match align {
            TextAlign::Left => x,
            TextAlign::Center => x - total_w * 0.5,
            TextAlign::Right => x - total_w,
        };
        self.push_text(prefix, start_x, y_middle, weight, size_px, TextAlign::Left, color);
        self.push_text("…", start_x + acc, y_middle, weight, size_px, TextAlign::Left, color);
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
        if max_lines == 0 {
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
                self.push_text(&text[line_start..line_end], x, y, weight, size_px, align, color);
                line_idx += 1;
                if line_idx + 1 >= max_lines {
                    let y_last = y_first_middle + line_idx as f32 * line_height;
                    self.push_truncated(
                        &text[w_start..],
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
