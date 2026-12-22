//! Strict GLSL ES 1.00 Shaders for Kodo Obsidian v1.3 (Vivante GC2000 60.0 FPS Budget).
//!
//! Architecture (Rule 06 — NEVER a monolithic full-screen fragment SDF):
//! 1. `MIST_FRAG`: runs ONLY on a 200x120 (1/4-res = 24k px, <0.3 ms) FBO for obsidian
//!    atmospheric veils, 3D starlight dust, focus aura, perspective road ribs, and daylight lift.
//! 2. `KAWASE_FRAG`: 4-tap Dual-Kawase blur pyramid (`200x120 -> 100x60 -> 50x30 -> 100x60`,
//!    <0.3 ms total) over live CarPlay video (supports both `GL_TEXTURE_2D` and `GL_TEXTURE_EXTERNAL_OES`).
//! 3. `COMPOSITE_FRAG`: single full-screen pass blending `fbo_mist` + live/blurred CarPlay glass
//!    (rack-focusing `28px/1.18x` <-> razor-sharp `1.0x`) + smoked vignette.
//! 4. `RIBBON_VERT/FRAG`: geometry-tight pre-allocated triangle-strip ribbons (<12% screen fill)
//!    with vertex-shader `mat4 uMVP` 3D projective hinges and analytic smooth glow falloff.
//! 5. `MERCURY_VERT/FRAG`: tight 136x52 quad (<1.8% screen fill) for the `smin()` liquid-mercury
//!    3-stop page indicator on Home's 3D plane.
//! 6. `VOL_VEIL_VERT/FRAG`: tight 800x112 bottom strip for Volume's progressive vertical Kawase
//!    blur + smoked-obsidian readability scrim (0% -> 88%).

/// Full-screen / FBO quad vertex shader (aPos in NDC `-1..1`).
pub const FULLSCREEN_VERT: &str = r#"
attribute vec2 aPos;
varying vec2 vUv;
void main() {
    vUv = aPos * 0.5 + 0.5;
    gl_Position = vec4(aPos, 0.0, 1.0);
}
"#;

/// Pass 1 (160x96 1/5-res FBO = 15,360 px): Obsidian atmospheric mist, 2-layer 3D starlight dust,
/// subtle perspective horizon road ribs while cruising in Z-depth, focus aura, and daylight floor.
pub const MIST_FRAG: &str = r#"
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vUv;

uniform float uTime;
uniform vec3  uColA;
uniform vec3  uColB;
uniform float uSetW;
uniform float uWake;
uniform float uCamZ;
uniform float uCamVel;
uniform vec4  uCamPose;   // x=roll, y=yaw, z=pitch, w=motionEnergy
uniform vec2  uFocusPos;
uniform float uHomeShift;
uniform float uDayW;
uniform float uRipple;

float starLayer(vec2 suv, float scale, float seed) {
    vec2 g = suv * scale;
    vec2 id = floor(g);
    vec2 f = fract(g) - 0.5;
    vec2 h = fract(sin(vec2(
        dot(id, vec2(127.1, 311.7)) + seed,
        dot(id, vec2(269.5, 183.3)) + seed
    )) * 43758.5453);
    vec2 off = (h - 0.5) * 0.66;
    float d = length(f - off);
    float rad = 0.024 + 0.022 * h.x;
    return (1.0 - smoothstep(0.0, rad, d)) * smoothstep(0.64, 0.98, h.y);
}

void main() {
    vec2 p = vec2(vUv.x * 800.0, (1.0 - vUv.y) * 480.0);
    vec2 uv = p / vec2(800.0, 480.0);
    float t = uTime * 0.24;
    float mistVis = smoothstep(0.18, 0.96, uWake);

    vec2 cDist = (uv - vec2(0.5, 0.52)) * vec2(1.14, 1.38);
    float vig = 1.0 - smoothstep(0.14, 0.98, length(cDist));

    float zDepth = max(0.0, uCamZ - 0.5);
    float zScale = 1.0 / (1.0 + zDepth * 0.15);
    vec2 centered = (uv - 0.5) * vec2(1.6667, 1.0);
    float cR = cos(uCamPose.x), sR = sin(uCamPose.x);
    vec2 rotUv = vec2(centered.x * cR + centered.y * sR, -centered.x * sR + centered.y * cR);
    vec2 pUv = (rotUv * zScale + vec2(uCamPose.y * 0.26, uCamPose.z * 0.22)) / vec2(1.6667, 1.0) + 0.5;

    float phase = uHomeShift * 0.72;
    float w1 = sin(pUv.x * 3.0 + t + phase + sin(pUv.y * 2.2 - t * 0.5) * 0.65);
    float w2 = cos(pUv.x * 2.1 - t * 0.7 + phase * 0.5 + cos(pUv.y * 2.8 + t * 0.4) * 0.55);

    float spread = mix(1.0, 0.64, uSetW);
    float v1d = (pUv.y - (0.54 + 0.12 * w1)) * (2.6 * spread);
    float veil1 = exp(-(v1d * v1d));
    float v2d = (pUv.y - (0.45 + 0.14 * w2)) * (2.3 * spread);
    float veil2 = exp(-(v2d * v2d));

    vec2 dustA = rotUv * (1.0 / (1.0 + zDepth * 0.14)) + vec2(uHomeShift * 0.055 + uCamPose.y * 0.30 + t * 0.014, uCamPose.z * 0.26);
    vec2 dustB = rotUv * (1.0 / (1.0 + zDepth * 0.32)) + vec2(uHomeShift * 0.12  + uCamPose.y * 0.62 - t * 0.010, uCamPose.z * 0.52);
    float stars = starLayer(dustA, 4.6, 1.7) * 0.45 + starLayer(dustB, 3.2, 9.3) * 0.65;
    float starBright = (0.11 + 0.24 * clamp(uCamPose.w, 0.0, 1.0)) * (1.0 - uDayW * 0.72);

    float zMotion = clamp(uCamPose.w * 0.55 + abs(uCamVel) * 0.36, 0.0, 1.0);
    float roadRibs = 0.0;
    if (zMotion > 0.005 && p.y > 198.0) {
        float belowCrest = smoothstep(198.0, 275.0, p.y) * (1.0 - smoothstep(395.0, 480.0, p.y));
        float perspRoad = 440.0 / max(16.0, p.y - 182.0);
        float rx = (uv.x - 0.5) * 1.95;
        float roadArch = exp(-(rx * rx));
        roadRibs = exp(-abs(fract(perspRoad * 0.36 - uCamZ * 1.15) - 0.5) * 24.0) * belowCrest * roadArch * zMotion * 0.22;
    }

    vec2 fp = (p - uFocusPos) / vec2(230.0, 130.0);
    float focusAura = exp(-dot(fp, fp)) * (0.17 + 0.07 * uRipple);

    vec3 baseFloor = mix(vec3(0.0), vec3(0.028, 0.033, 0.044), uDayW);
    vec3 col = baseFloor * mistVis;
    col += uColA * (veil1 * (0.14 + 0.08 * uDayW) + focusAura * (1.0 + 0.22 * uDayW)) * mistVis;
    col += uColB * (veil2 * (0.12 + 0.06 * uDayW)) * mistVis;
    col += mix(vec3(0.86, 0.92, 1.0), uColA + vec3(0.45), 0.35) * (stars * starBright + roadRibs) * mistVis;
    // Issue #19 backlit-LCD obsidian floor: pull Night ambient mist ~28% deeper while keeping Day full.
    col *= (0.16 + 0.84 * vig) * mix(1.0, 0.72, uSetW) * mix(0.72, 1.0, uDayW);

    // Pack vignette into alpha so the composite pass reuses it for zero extra ALU!
    gl_FragColor = vec4(col, vig);
}
"#;

/// Pass 2: 4-tap Dual-Kawase blur kernel (runs on 200x120 -> 100x60 -> 50x30 -> 100x60 FBOs).
/// `uSat` = 1.22 on first CarPlay downsample pass (matches `saturate(1.22)`), 1.0 on subsequent passes.
pub const KAWASE_FRAG: &str = r#"
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vUv;
uniform sampler2D uTex;
uniform vec2 uHalfPixel;
uniform float uOffset;
uniform float uSat;
uniform float uFlipY;
uniform float uVibGain;

void main() {
    vec2 baseUv = vec2(vUv.x, mix(vUv.y, 1.0 - vUv.y, uFlipY));
    vec2 d = uHalfPixel * uOffset;
    vec3 c = texture2D(uTex, baseUv + vec2(-d.x, -d.y)).rgb
           + texture2D(uTex, baseUv + vec2( d.x, -d.y)).rgb
           + texture2D(uTex, baseUv + vec2(-d.x,  d.y)).rgb
           + texture2D(uTex, baseUv + vec2( d.x,  d.y)).rgb;
    c *= 0.25;
    if (uSat > 1.01) {
        float luma = dot(c, vec3(0.2126, 0.7152, 0.0722));
        c = clamp(mix(vec3(luma), c, uSat), 0.0, 1.0);
    }
    if (uVibGain > 0.01) {
        // Apple UIVisualEffectView Dark Vibrancy grade pre-baked on the 100x60 K4 FBO
        // (64x fewer pixels than 800x480 composite -> keeps GC2000 locked at 60.0 fps!).
        float luma = dot(c, vec3(0.2126, 0.7152, 0.0722));
        vec3 vib = clamp(mix(vec3(luma), c, 1.42), 0.0, 1.0);
        vec3 rich = vib * mix(vec3(1.0), vib, 0.38);
        c = rich * uVibGain;
    }
    gl_FragColor = vec4(c, 1.0);
}
"#;

/// Pass 2b (ARMv7 Etnaviv zero-copy CODA960 EGLImage): same first Kawase downsample over `samplerExternalOES`.
pub const KAWASE_EXT_FRAG: &str = r#"
#extension GL_OES_EGL_image_external : require
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vUv;
uniform samplerExternalOES uTex;
uniform vec2 uHalfPixel;
uniform float uOffset;
uniform float uSat;
uniform float uFlipY;

void main() {
    vec2 baseUv = vec2(vUv.x, mix(vUv.y, 1.0 - vUv.y, uFlipY));
    vec2 d = uHalfPixel * uOffset;
    vec3 c = texture2D(uTex, clamp(baseUv + vec2(-d.x, -d.y), 0.0, 1.0)).rgb
           + texture2D(uTex, clamp(baseUv + vec2( d.x, -d.y), 0.0, 1.0)).rgb
           + texture2D(uTex, clamp(baseUv + vec2(-d.x,  d.y), 0.0, 1.0)).rgb
           + texture2D(uTex, clamp(baseUv + vec2( d.x,  d.y), 0.0, 1.0)).rgb;
    c *= 0.25;
    if (uSat > 1.01) {
        float luma = dot(c, vec3(0.2126, 0.7152, 0.0722));
        c = clamp(mix(vec3(luma), c, uSat), 0.0, 1.0);
    }
    gl_FragColor = vec4(c, 1.0);
}
"#;

/// Pass 3: Base screen composite (1/4-res `fbo_mist` + live/blurred CarPlay glass with rack-focus zoom,
/// OR instant 0ms Reverse Camera cut when `uRevW > 0.5`).
pub const COMPOSITE_FRAG: &str = r#"
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vUv;

uniform sampler2D uMistTex;
uniform sampler2D uCarPlaySharp;
uniform sampler2D uCarPlayBlur;
uniform sampler2D uReverseTex;

uniform float uCpW;
uniform float uCpBgVis;
uniform float uWake;
uniform float uDayW;
uniform float uRevW;
uniform vec4  uTransition; // x=revBlurMix (when uRevW>0.5) or modalScrimW, y=zoomOverride, z=smokeOverride, w=dstBlurDissolve

void main() {
    // Flip V for top-down 2D texture uploads (`uCarPlaySharp` / `uReverseTex`) vs bottom-up GL FBOs (`uMistTex` / `uCarPlayBlur`).
    vec2 uvTop = vec2(vUv.x, 1.0 - vUv.y);

    // Single-pass GL_BLEND-OFF Reverse feed & optical blur transitions (Drive #8, locked 60.0 fps):
    // - Settled LiveVideo (bm<=0.001): 1 texture fetch (uReverseTex)
    // - Blurred Reverse hold (bm>=0.999): 1 100x60 texture fetch (uCarPlayBlur)
    // - 200 ms entry / 160 ms exit blur: 1 single non-blended mix pass (0 overdraw!)
    if (uRevW > 0.5) {
        float bm = clamp(uTransition.x, 0.0, 1.0);
        vec3 col;
        if (bm <= 0.001) {
            col = texture2D(uReverseTex, uvTop).rgb;
        } else {
            float rz = max(uTransition.y, 1.0);
            vec2 zBlurUv = clamp((vUv - 0.5) / rz + 0.5, 0.0, 1.0);
            vec3 blurCol = texture2D(uCarPlayBlur, zBlurUv).rgb * (1.0 - clamp(uTransition.z, 0.0, 1.0));
            if (bm >= 0.999) {
                col = blurCol;
            } else {
                vec2 zRevUv = clamp((uvTop - 0.5) / rz + 0.5, 0.0, 1.0);
                vec3 revCol = texture2D(uReverseTex, zRevUv).rgb;
                col = mix(revCol, blurCol, bm);
            }
        }
        gl_FragColor = vec4(col, 1.0);
        return;
    }

    // Reverse Exit Phase 3 -> CarPlay / Greenlight -> CarPlay (240 ms easeOutQuart rack-focus un-blur;
    // uTransition.x carries `fade_from_dark` (`0.0` from Home Stop 0 / Reverse, `1.0` from dark native screens)).
    if (uTransition.y > 0.5 && uTransition.w <= 0.001) {
        float t = clamp(uCpW, 0.0, 1.0);
        float zoom = mix(uTransition.y, 1.0, t);
        vec2 zoomedFbo = clamp((vUv - 0.5) / zoom + 0.5, 0.0, 1.0);
        vec2 zoomedTop = clamp((uvTop - 0.5) / zoom + 0.5, 0.0, 1.0);
        vec3 blurCol = texture2D(uCarPlayBlur, zoomedFbo).rgb * (1.0 - clamp(uTransition.z, 0.0, 1.0) * (1.0 - t));
        vec3 sharpCol = texture2D(uCarPlaySharp, zoomedTop).rgb;
        float reveal = mix(1.0, smoothstep(0.0, 0.65, t), clamp(uTransition.x, 0.0, 1.0));
        gl_FragColor = vec4(mix(blurCol, sharpCol, t) * reveal, 1.0);
        return;
    }

    vec4 mistSample = texture2D(uMistTex, vUv);
    vec3 mistCol = mistSample.rgb;
    float vig = mistSample.a;
    float mistVis = smoothstep(0.18, 0.96, uWake);

    float cpUnderlayVis = max(uCpW, uCpBgVis * uWake);
    vec3 outCol = mistCol;

    float modalW = clamp(uTransition.x, 0.0, 1.0);

    if (cpUnderlayVis > 0.01) {
        // Optical rack-focus zoom: 1.18x blurred on Home Stop 0, 1.09x blurred behind B3 overlays,
        // 1.00x razor-sharp in live CarPlay!
        float blurZoom = mix(1.18, 1.09, modalW);
        float zoom = mix(blurZoom, 1.0, clamp(uCpW, 0.0, 1.0));
        vec2 zoomedFbo = (vUv - 0.5) / zoom + 0.5;
        // Skip uCarPlaySharp completely on settled Home / blur-only transitions (`uTransition.z > 0.5`
        // or `blurMix >= 0.999`) and skip uCarPlayBlur completely on settled CarPlay (`blurMix <= 0.001`).
        // Apple Dark Vibrancy is pre-baked in 80x48 Kawase K2 (100x fewer pixels than 800x480).
        float blurMix = (uTransition.z > 0.5) ? 1.0 : clamp((1.0 - uCpW) * 1.15, 0.0, 1.0);
        vec3 cpCol;
        if (blurMix >= 0.999) {
            cpCol = texture2D(uCarPlayBlur, zoomedFbo).rgb;
        } else {
            vec2 zoomedTop = (uvTop - 0.5) / zoom + 0.5;
            vec3 cpSharp = texture2D(uCarPlaySharp, zoomedTop).rgb;
            if (blurMix <= 0.001) {
                cpCol = cpSharp;
            } else {
                vec3 cpBlur = texture2D(uCarPlayBlur, zoomedFbo).rgb;
                cpCol = mix(cpSharp, cpBlur, blurMix);
            }
        }

        // Calibrated smoked obsidian vignette + quieted mist over blurred CarPlay for lush bokeh contrast
        float cpSmokeAlpha = mix(mix(0.90, 0.86, uDayW), mix(0.46, 0.54, uDayW), vig);
        float baseAlpha = mix(1.0, cpSmokeAlpha, uCpBgVis * mistVis);
        float overlayAlpha = clamp(baseAlpha * (1.0 - uCpW) * (1.0 - modalW * 0.50), 0.0, 1.0);
        vec3 smokedMist = mistCol * mix(1.0, 0.22, uCpBgVis * (1.0 - uCpW));
        float cpWakeVis = mix(mistVis, smoothstep(0.42, 0.98, uWake), uCpW);

        outCol = mix(cpCol * cpWakeVis, smokedMist, overlayAlpha);
    }

    // Reverse Exit Phase 3 -> Native screen (220 ms easeOutCubic single-pass cross-dissolve)
    if (uTransition.w > 0.001) {
        float rz = max(uTransition.y, 1.0);
        vec2 zBlurUv = clamp((vUv - 0.5) / rz + 0.5, 0.0, 1.0);
        vec3 revBlurCol = texture2D(uCarPlayBlur, zBlurUv).rgb * (1.0 - clamp(uTransition.z, 0.0, 1.0));
        outCol = mix(outCol, revBlurCol, clamp(uTransition.w, 0.0, 1.0));
    }

    // Calibrated radial dark obsidian scrim for B3 Confirm / USB Overlays (0.58 center -> 0.85 edge, 0 extra blended passes!).
    if (modalW > 0.001) {
        float scrimA = mix(0.85, 0.58, vig) * modalW;
        vec3 scrimCol = mix(vec3(0.008, 0.016, 0.031), vec3(0.016, 0.027, 0.051), vig);
        outCol = mix(outCol, scrimCol, scrimA);
    }

    gl_FragColor = vec4(outCol, 1.0);
}
"#;

/// Pass 3b (ARMv7 Etnaviv zero-copy CODA960 EGLImage): Dedicated lightweight 2-texture optical
/// rack-focus un-blur (`Home/Settings/Native -> CarPlay` and `Reverse -> CarPlay`, 240 ms easeOutQuart).
/// Samples ONLY `uCarPlayBlur` (`80x48` 2D) + `uCarPlaySharp` (NV12 `samplerExternalOES`) with
/// zero `uMistTex`, zero smoke/vignette/modal branches -> locked 60.0 fps on Vivante GC2000!
/// `uParams = (t, zoomStart, smoke, fadeFromDark)`:
/// - `Home Stop 0 -> CarPlay` & `Reverse -> CarPlay`: `fadeFromDark = 0.0` (`reveal = 1.0`, bit-exact!).
/// - `Settings / FM / Maps / Home Stop 1..3 -> CarPlay`: `fadeFromDark = 1.0` (`reveal = smoothstep(0.0, 0.65, t)`),
///   smoothly lifting CarPlay out of dark obsidian as the outgoing native plane recedes over `0..0.55`.
pub const UNBLUR_EXT_FRAG: &str = r#"
#extension GL_OES_EGL_image_external : require
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vUv;

uniform samplerExternalOES uCarPlaySharp;
uniform sampler2D uCarPlayBlur;
uniform vec4 uParams;

void main() {
    float t = clamp(uParams.x, 0.0, 1.0);
    float zoom = mix(uParams.y, 1.0, t);
    vec2 uvTop = vec2(vUv.x, 1.0 - vUv.y);
    vec2 zoomedFbo = clamp((vUv - 0.5) / zoom + 0.5, 0.0, 1.0);
    vec2 zoomedTop = clamp((uvTop - 0.5) / zoom + 0.5, 0.0, 1.0);
    vec3 blurCol = texture2D(uCarPlayBlur, zoomedFbo).rgb * (1.0 - clamp(uParams.z, 0.0, 1.0) * (1.0 - t));
    vec3 sharpCol = texture2D(uCarPlaySharp, zoomedTop).rgb;
    float reveal = mix(1.0, smoothstep(0.0, 0.65, t), clamp(uParams.w, 0.0, 1.0));
    gl_FragColor = vec4(mix(blurCol, sharpCol, t) * reveal, 1.0);
}
"#;

/// Pass 3d: Ultra-lightweight 1-sampler, 0-branch full-screen 2D backdrop blit (max Vivante GC2000
/// shader core occupancy, saving ~3.5-5.0 ms/frame vs 4-sampler 5-branch `COMPOSITE_FRAG`!).
/// Samples either `fbo_mist` directly (pure-mist Settings / non-CarPlay Home) or the cached
/// `160x96` `fbo_backdrop` (settled Home CarPlay bokeh, CarPlay -> Native dissolve, B3 Modal).
pub const BLIT_2D_FRAG: &str = r#"
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vUv;
uniform sampler2D uTex;

void main() {
    gl_FragColor = vec4(texture2D(uTex, vUv).rgb, 1.0);
}
"#;

/// Pass 3c (ARMv7 Etnaviv zero-copy ADV7180 CSI EGLImage): Direct 0ms FMVSS 111 Reverse cut
/// sampling live camera feed via `GL_OES_EGL_image_external` (`samplerExternalOES`).
pub const REVERSE_EXT_FRAG: &str = r#"
#extension GL_OES_EGL_image_external : require
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vUv;
uniform samplerExternalOES uReverseTex;
uniform float uRevAlpha;

void main() {
    vec2 uvTop = vec2(vUv.x, 1.0 - vUv.y);
    float a = clamp(uRevAlpha, 0.0, 1.0);
    gl_FragColor = vec4(texture2D(uReverseTex, uvTop).rgb * a, a);
}
"#;

/// Pass 4: Geometry-tight luminous silk ribbon, polyline, radial glow, elliptical Gaussian aura,
/// anti-aliased disc, and gradient-quad shader.
/// Vertex layout (36 bytes = 9 floats):
///   loc 0 `aPos`:    vec2 (pixel space 0..800, 0..480)
///   loc 1 `aDist`:   vec3 (xy = local offset/distance, z = falloff mode:
///                          z > 0.0:   exp(-length(xy) * z)       [luminous ribbon or radial glow]
///                          z < -0.5:  exp(-dot(xy, xy) * (-z-1)) [elliptical Gaussian aura]
///                          z < 0.0:   smoothstep(1.0, 1+z*2, length(xy)) [crisp AA disc/capsule]
///                          z == 0.0:  1.0                        [solid / vertex-gradient quad])
///   loc 2 `aColor`:  vec4 (RGB + alpha; premultiplied in fragment)
pub const RIBBON_VERT: &str = r#"
attribute vec2 aPos;
attribute vec3 aDist;
attribute vec4 aColor;

uniform mat4 uMVP;

varying vec3 vDist;
varying vec4 vColor;
varying float vPlaneY;

void main() {
    vDist = aDist;
    vColor = aColor;
    vPlaneY = aPos.y;
    gl_Position = uMVP * vec4(aPos, 0.0, 1.0);
}
"#;

pub const RIBBON_FRAG: &str = r#"
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

uniform vec4 uFeather;    // (enable, top0=130, top1=161, bot0=424)
uniform vec2 uFeatherBot; // (botMid=458, botEnd=476)

varying vec3 vDist;
varying vec4 vColor;
varying float vPlaneY;

void main() {
    float profile;
    if (vDist.z > 0.0) {
        float r = length(vDist.xy);
        profile = exp(-r * vDist.z) * (1.0 - smoothstep(0.68, 1.0, r));
    } else if (vDist.z < -0.5) {
        float edge = (1.0 - smoothstep(1.60, 2.15, abs(vDist.x)))
                   * (1.0 - smoothstep(1.60, 2.15, abs(vDist.y)));
        profile = exp(-dot(vDist.xy, vDist.xy) * (-vDist.z - 1.0)) * edge;
    } else if (vDist.z < 0.0) {
        float inner = min(0.999, max(0.0, 1.0 + vDist.z * 2.0));
        profile = 1.0 - smoothstep(inner, 1.0, length(vDist.xy));
    } else {
        profile = 1.0;
    }

    if (uFeather.x > 0.5) {
        float topM = smoothstep(uFeather.y, uFeather.z, vPlaneY);
        float botM = mix(
            1.0,
            mix(0.36, 0.0, smoothstep(uFeatherBot.x, uFeatherBot.y, vPlaneY)),
            smoothstep(uFeather.w, uFeatherBot.x, vPlaneY)
        );
        profile *= topM * botM;
    }

    float a = profile * vColor.a;
    if (a < 0.003) discard;
    gl_FragColor = vec4(vColor.rgb * a, a);
}
"#;

/// Pass 5: Morphic `smin()` liquid-mercury 3-stop indicator rendered on a tight 136x52 quad
/// projected by Home's exact 3D `uMVP` (<1.8% screen fill!).
pub const MERCURY_VERT: &str = r#"
attribute vec2 aPos;
uniform mat4 uMVP;
varying vec2 vPlanePos;
void main() {
    vPlanePos = aPos;
    gl_Position = uMVP * vec4(aPos, 0.0, 1.0);
}
"#;

pub const MERCURY_FRAG: &str = r#"
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vPlanePos;

uniform vec2  uDotPos;   // (lead, trail) in [0..3]
uniform vec3  uColA;
uniform float uAlpha;
uniform float uDayBoost;

float smin(float a, float b, float k) {
    float h = clamp(0.5 + 0.5 * (b - a) / k, 0.0, 1.0);
    return mix(b, a, h) - k * h * (1.0 - h);
}

float sdCapsule(vec2 p, vec2 a, vec2 b, float r) {
    vec2 pa = p - a, ba = b - a;
    float h = clamp(dot(pa, ba) / max(dot(ba, ba), 1e-4), 0.0, 1.0);
    return length(pa - ba * h) - r;
}

void main() {
    vec2 p = vPlanePos;
    float indY = 430.0;
    float threadSpan = smoothstep(322.0, 344.0, p.x) * (1.0 - smoothstep(456.0, 478.0, p.x));
    float thread = exp(-abs(p.y - indY) * 2.0) * 0.18 * threadSpan * uDayBoost;

    float leadX  = 346.0 + uDotPos.x * 36.0;
    float trailX = 346.0 + uDotPos.y * 36.0;
    float dDrop = sdCapsule(p, vec2(min(leadX, trailX) - 7.2, indY), vec2(max(leadX, trailX) + 7.2, indY), 3.0);

    float dB0 = length(p - vec2(346.0, indY)) - 2.5;
    float dB1 = length(p - vec2(382.0, indY)) - 2.5;
    float dB2 = length(p - vec2(418.0, indY)) - 2.5;
    float dB3 = length(p - vec2(454.0, indY)) - 2.5;
    float dBeads = min(min(dB0, dB1), min(dB2, dB3));
    float dMorph = smin(dDrop, dBeads, 7.4);

    float activeGlow = (1.0 - smoothstep(-0.6, 1.8, dDrop)) * 0.90 + exp(-max(dDrop, 0.0) * 0.22) * 0.30;
    float morphSkin  = (1.0 - smoothstep(-0.5, 1.4, dMorph)) * 0.44;
    vec3 rgb = (vec3(0.96, 0.98, 1.0) * (thread + activeGlow + morphSkin)
              + (uColA + vec3(0.30)) * exp(-max(dDrop, 0.0) * 0.15) * 0.24) * uAlpha * uDayBoost;
    float a = clamp(max(rgb.r, max(rgb.g, rgb.b)), 0.0, 1.0);
    if (a < 0.003) discard;
    gl_FragColor = vec4(rgb, a);
}
"#;

/// Pass 6: Macro Right Crescent frosted optical right wing (`x = 528..800`).
/// Scissor-clipped (`272x480`, 34% of screen) with smooth elliptical Gaussian-bell feather around
/// `(936, 240)` (`rx=390, ry=355`, exact `0.0` at `x <= 546` so `x <= 550` stays razor-sharp!),
/// Auto Daylight Pearl <-> Night Smoked tint stops, and Night whisper tip glow.
/// Samples 1-pass 200x120 K1 frost in `fbo_blur_a` (0 new FBOs, never clobbers `fbo_blur_b`!).
pub const VOL_VEIL_VERT: &str = r#"
attribute vec2 aPos;
varying vec2 vScreenPx;
varying vec2 vScreenUv;
void main() {
    // aPos.x in [528..800], aPos.y in [0..480]
    vScreenPx = aPos;
    vScreenUv = vec2(aPos.x / 800.0, 1.0 - aPos.y / 480.0);
    float ndcX = (aPos.x / 400.0) - 1.0;
    float ndcY = 1.0 - (aPos.y / 240.0);
    gl_Position = vec4(ndcX, ndcY, 0.0, 1.0);
}
"#;

pub const VOL_VEIL_FRAG: &str = r#"
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vScreenPx;
varying vec2 vScreenUv;

uniform sampler2D uBlurTex;
uniform vec4 uVolParams;  // (veilA, veilReach, pearlW, useBlur)
uniform vec4 uTipGlow;    // (tipX, tipY, tipAlpha, 0.0)
uniform vec3 uAccentRgb;  // Night stream ambient glow accent

float evalWingMask(float t) {
    float a0 = mix(1.00, 0.92, clamp(t / 0.36, 0.0, 1.0));
    float a1 = mix(a0,   0.58, clamp((t - 0.36) / 0.26, 0.0, 1.0));
    float a2 = mix(a1,   0.20, clamp((t - 0.62) / 0.20, 0.0, 1.0));
    return     mix(a2,   0.00, clamp((t - 0.82) / 0.18, 0.0, 1.0));
}

float evalPearlTint(float t) {
    float a0 = mix(0.87, 0.67, clamp(t / 0.46, 0.0, 1.0));
    float a1 = mix(a0,   0.28, clamp((t - 0.46) / 0.30, 0.0, 1.0));
    return     mix(a1,   0.00, clamp((t - 0.76) / 0.24, 0.0, 1.0));
}

float evalNightTint(float t) {
    float a0 = mix(0.76, 0.55, clamp(t / 0.46, 0.0, 1.0));
    float a1 = mix(a0,   0.23, clamp((t - 0.46) / 0.30, 0.0, 1.0));
    return     mix(a1,   0.00, clamp((t - 0.76) / 0.24, 0.0, 1.0));
}

float evalPearlScrim(float t) {
    float a0 = mix(0.92, 0.44, clamp(t / 0.58, 0.0, 1.0));
    return     mix(a0,   0.00, clamp((t - 0.58) / 0.42, 0.0, 1.0));
}

float evalNightScrim(float t) {
    float a0 = mix(0.84, 0.38, clamp(t / 0.58, 0.0, 1.0));
    return     mix(a0,   0.00, clamp((t - 0.58) / 0.42, 0.0, 1.0));
}

void main() {
    float veilA     = uVolParams.x;
    float veilReach = uVolParams.y;
    float pearlW    = uVolParams.z;
    float useBlur   = uVolParams.w;

    // Elliptical optical wing around (936, 240): cushions 20px macro arc (y=44..436) &
    // 56px icon (x=674) in daylight glare while hitting exact 0.0 at x <= 546!
    vec2 rad = vec2(mix(190.0, 390.0, veilReach), mix(175.0, 355.0, veilReach));
    float e  = length((vScreenPx - vec2(936.0, 240.0)) / rad);

    // Early discard outside the elliptical wing (skips ~35% wasted corner texture2D fetches on GC2000!)
    if (e >= 1.0 && uTipGlow.z <= 0.001) discard;

    float maskT = clamp((e - 0.28) / 0.72, 0.0, 1.0);
    float tintT = clamp((e - 0.14) / 0.86, 0.0, 1.0);

    float mask   = evalWingMask(maskT);
    float tintA  = mix(evalNightTint(tintT),  evalPearlTint(tintT),  pearlW);
    float scrimA = mix(evalNightScrim(tintT), evalPearlScrim(tintT), pearlW);

    vec3 nightRgb = vec3(0.0157, 0.0314, 0.0588); // rgb(4,8,15)
    vec3 pearlRgb = vec3(0.9882, 0.9961, 1.0000); // rgb(252,254,255)
    vec3 tintRgb  = mix(nightRgb, pearlRgb, pearlW);

    float wingA;
    vec3 wingRgb;
    if (useBlur > 0.5 && mask > 0.003) {
        vec3 blurRgb = texture2D(uBlurTex, vScreenUv).rgb;
        wingRgb = mix(blurRgb, tintRgb, tintA);
        wingA   = mask * veilA;
    } else {
        wingRgb = tintRgb;
        wingA   = scrimA * veilA;
    }
    vec3 outPrem = wingRgb * wingA;
    float outA   = wingA;

    // Whisper-faint ambient stream glow breathing near the active tip in Night mode
    if (uTipGlow.z > 0.001) {
        float tipD = length(vScreenPx - uTipGlow.xy);
        float tipF = 1.0 - clamp((tipD - 10.0) / 132.0, 0.0, 1.0);
        float tipA = tipF * uTipGlow.z;
        outPrem = uAccentRgb * tipA + outPrem * (1.0 - tipA);
        outA    = clamp(tipA + outA * (1.0 - tipA), 0.0, 1.0);
    }

    if (outA < 0.003) discard;
    gl_FragColor = vec4(outPrem, outA);
}
"#;

/// Pass 9 (Wave 22B): Sculpted Low-Profile Mazda Crest Boot Veil (`Obsidian Ghost`).
/// Renders a single geometry-tight textured quad (`~303x243 px` centered at `(400, 230.4)`)
/// using the pre-baked `384x308` analytical 3D normal & chamfer texture (`GL_RGBA`) with
/// exact Cartesian `+Y` up metric alignment (`vMetric`).
pub const CREST_VEIL_VERT: &str = r#"
attribute vec2 aPos;
uniform vec4 uQuadRect;
varying vec2 vUv;
varying vec2 vMetric;

void main() {
    float px = uQuadRect.x + aPos.x * uQuadRect.z;
    float py = uQuadRect.y - aPos.y * uQuadRect.w;
    vUv = vec2(aPos.x * 0.5 + 0.5, 0.5 - aPos.y * 0.5);
    vMetric = vec2((px - 400.0) / 480.0, (240.0 - py) / 480.0);
    gl_Position = vec4((px / 400.0) - 1.0, 1.0 - (py / 240.0), 0.0, 1.0);
}
"#;

/// Pass 9 fragment shader (Wave 22B): Perpendicular-edge traveling point-light normal-map shader.
/// Locked `Obsidian Ghost` preset constants (`0.8%` TN-safe obsidian base, `focus = 68%` ->
/// `perpPower = 2.76`, `shininess = 51.6`, `specGain = 1.18`, `bodyReflect = 0.055`,
/// `falloff = 4.2`, `lightZ = 0.17`). Strict GLSL ES 1.00 (`< 0.35 ms` on Vivante GC2000).
pub const CREST_VEIL_FRAG: &str = r#"
#ifdef GL_ES
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
#endif

varying vec2 vUv;
varying vec2 vMetric;

uniform sampler2D uNormalMap;
uniform vec3 uLightPos;
uniform vec4 uVeilParams;

void main() {
    vec4 tex = texture2D(uNormalMap, vUv);
    float alpha = tex.a;
    if (alpha <= 0.002) {
        gl_FragColor = vec4(0.0, 0.0, 0.0, 0.0);
        return;
    }

    vec2 nxy = tex.rg * 2.0 - 1.0;
    float nxyLen = length(nxy);
    float nz = sqrt(max(1.0 - dot(nxy, nxy), 0.02));
    vec3 N = normalize(vec3(nxy, nz));
    vec2 N2 = nxy / max(nxyLen, 0.001);
    float bevel = tex.b;

    vec2 toLight2 = uLightPos.xy - vMetric;
    float r2 = dot(toLight2, toLight2);
    float r = sqrt(r2 + 1e-6);
    vec2 L2 = toLight2 / r;
    vec3 toLight3 = uLightPos - vec3(vMetric, 0.0);
    vec3 L3 = normalize(toLight3);
    vec3 V = vec3(0.0, 0.0, 1.0);
    vec3 H = normalize(L3 + V);

    float align = dot(N2, L2);
    float slopeMask = smoothstep(0.06, 0.42, nxyLen);
    float posAlign = max(align, 1e-5);
    float log2PosAlign = log2(posAlign);
    float perpFace = exp2(2.76 * log2PosAlign) * slopeMask;

    float z2 = uLightPos.z * uLightPos.z;
    float atten3 = (z2 + 0.065) / (r2 + z2 + 0.065);
    float attenLocal = 1.0 / (1.0 + 4.2 * r2);
    float atten = atten3 * attenLocal * uVeilParams.x;

    float ndh = max(dot(N, H), 1e-5);
    float ndl = max(dot(N, L3), 1e-5);
    float log2Ndh = log2(ndh);
    float chamferCatch = exp2(1.85 * log2(ndl));
    float specShoulder = exp2(28.38 * log2Ndh);
    float specBroad = exp2(12.384 * log2Ndh);

    vec3 baseCol = vec3(0.88, 0.91, 0.96) * (0.008 * (0.58 + 0.42 * nz));
    float edgeReflect = 1.18 * bevel * (0.82 * chamferCatch + 0.78 * specShoulder) * perpFace;
    float bodySheen = 0.055 * (1.0 - 0.50 * bevel) * (0.28 * ndl + 0.72 * specBroad)
        * (0.12 + 0.88 * exp2(1.4 * log2PosAlign));

    float hotPeak = clamp(edgeReflect * atten * 0.85, 0.0, 0.70);
    vec3 glintTint = mix(vec3(0.95, 0.97, 1.00), vec3(1.0), hotPeak);
    vec3 crestCol = baseCol + glintTint * ((edgeReflect + bodySheen) * atten);
    crestCol = crestCol / (1.0 + 0.22 * crestCol);

    float outA = alpha * uVeilParams.y;
    gl_FragColor = vec4(crestCol * outA, outA * uVeilParams.z);
}
"#;
