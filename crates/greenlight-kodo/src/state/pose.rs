//! Exact 3D projective hinge poses and column-major OpenGL `mat4` projection matching
//! CSS `perspective(900px) translate3d(pos) rotateZ rotateY rotateX` around pivot `(400, 240, 0)`
//! and GLSL `projPlane3D` identically.

use super::springs::KodoSprings;
use super::{Pose3D, Screen};

pub const PERSPECTIVE_PX: f32 = 900.0;
pub const PIVOT_X: f32 = 400.0;
pub const PIVOT_Y: f32 = 240.0;

// Perspective depth mapping for near = 45 px (matching projPlane3D's t > 0.05) and far = 4500 px.
const DEPTH_NEAR: f32 = 45.0;
const DEPTH_FAR: f32 = 4500.0;
const DEPTH_A: f32 = (DEPTH_FAR + DEPTH_NEAR) / (DEPTH_FAR - DEPTH_NEAR);
const DEPTH_B: f32 = -(2.0 * DEPTH_FAR * DEPTH_NEAR) / ((DEPTH_FAR - DEPTH_NEAR) * PERSPECTIVE_PX);

/// Builds the column-major OpenGL `mat4` mapping 2D UI pixels `(0..800, 0..480)` (top-left origin)
/// into clip space with exact `perspective(900px)` around pivot `(400, 240, 0)`.
///
/// For any vertex `(u, v, 0, 1)` on the plane, transforming by this matrix and dividing by `w`
/// yields NDC `(ndc_x, ndc_y)` whose screen pixel `((ndc_x + 1) * 400, (1 - ndc_y) * 240)` is the
/// exact mathematical inverse of GLSL `projPlane3D(p, pose.pos, pose.rot)`.
pub fn pose_to_mvp_800x480(pose: &Pose3D) -> [f32; 16] {
    let [tx, ty, tz] = pose.pos;
    let [rx, ry, rz] = pose.rot;

    let (sx, cx) = rx.sin_cos();
    let (sy, cy) = ry.sin_cos();
    let (sz, cz) = rz.sin_cos();

    // Orthonormal basis columns of R = Rz(rz) * Ry(ry) * Rx(rx), identical to GLSL projPlane3D.
    let u = [cz * cy, sz * cy, -sy];
    let v = [cz * sy * sx - sz * cx, sz * sy * sx + cz * cx, cy * sx];
    let n = [cz * sy * cx + sz * sx, sz * sy * cx - cz * sx, cy * cx];

    // Origin offset: O = pos - 400 * U - 240 * V
    let o = [
        tx - PIVOT_X * u[0] - PIVOT_Y * v[0],
        ty - PIVOT_X * u[1] - PIVOT_Y * v[1],
        tz - PIVOT_X * u[2] - PIVOT_Y * v[2],
    ];

    let inv_half_w = 1.0 / PIVOT_X; // 2.0 / 800.0
    let inv_half_h = 1.0 / PIVOT_Y; // 2.0 / 480.0
    let inv_d = 1.0 / PERSPECTIVE_PX;
    let depth_z_scale = -DEPTH_A * inv_d;

    // Column-major layout: [col0, col1, col2, col3]
    [
        // Column 0 (multiplies aPos.x)
        u[0] * inv_half_w,
        -u[1] * inv_half_h,
        u[2] * depth_z_scale,
        -u[2] * inv_d,
        // Column 1 (multiplies aPos.y)
        v[0] * inv_half_w,
        -v[1] * inv_half_h,
        v[2] * depth_z_scale,
        -v[2] * inv_d,
        // Column 2 (multiplies aPos.z)
        n[0] * inv_half_w,
        -n[1] * inv_half_h,
        n[2] * depth_z_scale,
        -n[2] * inv_d,
        // Column 3 (multiplies 1.0)
        o[0] * inv_half_w,
        -o[1] * inv_half_h,
        (DEPTH_A + DEPTH_B) + o[2] * depth_z_scale,
        1.0 - o[2] * inv_d,
    ]
}

/// Projects a 2D plane pixel `(u, v)` through `Pose3D::to_mvp_800x480()` into 800x480 screen pixels.
/// Returns `None` if behind the perspective near cutoff (`w <= 0.05`).
pub fn project_plane_point_800x480(pose: &Pose3D, u: f32, v: f32) -> Option<[f32; 2]> {
    let m = pose.to_mvp_800x480();
    let x_c = m[0] * u + m[4] * v + m[12];
    let y_c = m[1] * u + m[5] * v + m[13];
    let w_c = m[3] * u + m[7] * v + m[15];
    if w_c <= 0.05 {
        return None;
    }
    let ndc_x = x_c / w_c;
    let ndc_y = y_c / w_c;
    Some([(ndc_x + 1.0) * PIVOT_X, (1.0 - ndc_y) * PIVOT_Y])
}

/// Exact Rust port of GLSL `projPlane3D(p, pos, rot)` from `index.html` lines 952–969.
/// Maps screen pixel `p = [x, y]` onto plane-local 2D coordinates `(u, v)`.
pub fn proj_plane_3d(p: [f32; 2], pos: [f32; 3], rot: [f32; 3]) -> Option<[f32; 2]> {
    let (sx, cx) = rot[0].sin_cos();
    let (sy, cy) = rot[1].sin_cos();
    let (sz, cz) = rot[2].sin_cos();

    let u = [cz * cy, sz * cy, -sy];
    let v = [cz * sy * sx - sz * cx, sz * sy * sx + cz * cx, cy * sx];
    let n = [cz * sy * cx + sz * sx, sz * sy * cx - cz * sx, cy * cx];

    let ro = [0.0f32, 0.0, PERSPECTIVE_PX];
    let rd = [p[0] - PIVOT_X, p[1] - PIVOT_Y, -PERSPECTIVE_PX];
    let denom = dot3(rd, n);
    if denom.abs() < 0.001 {
        return None;
    }
    let pos_minus_ro = [pos[0] - ro[0], pos[1] - ro[1], pos[2] - ro[2]];
    let t = dot3(pos_minus_ro, n) / denom;
    if t <= 0.05 {
        return None;
    }
    let hit = [ro[0] + rd[0] * t, ro[1] + rd[1] * t, ro[2] + rd[2] * t];
    let rel = [hit[0] - pos[0], hit[1] - pos[1], hit[2] - pos[2]];
    Some([dot3(rel, u) + PIVOT_X, dot3(rel, v) + PIVOT_Y])
}

#[inline]
fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Exact rigid-body 3D hinge around horizontal line `y = hinge_y`
/// (pinned 1:1 in both `Pose3D::to_mvp_800x480` and GLSL `projPlane3D`).
pub fn hinge_pose_x(hinge_y: f32, tx: f32, ty: f32, tz: f32, rx: f32, ry: f32, rz: f32) -> Pose3D {
    let dy = hinge_y - PIVOT_Y;
    let (sy, cy) = ry.sin_cos();
    let (sx, cx) = rx.sin_cos();
    Pose3D {
        pos: [tx - dy * sx * sy, ty + dy * (1.0 - cx), tz - dy * sx * cy],
        rot: [rx, ry, rz],
    }
}

/// All 8 plane poses + camera targets and motion energy computed from current spring states.
#[derive(Debug, Clone, Copy, Default)]
pub struct ComputedPoses {
    pub cp: Pose3D,
    pub home: Pose3D,
    pub set_rail: Pose3D,
    pub set_pane: Pose3D,
    pub fm: Pose3D,
    pub maps: Pose3D,
    pub vehicle: Pose3D,
    pub standby: Pose3D,
    pub cam_target_roll: f32,
    pub cam_target_yaw: f32,
    pub cam_target_pitch: f32,
    pub motion: f32,
}

/// Unified "Driving Past the Horizon" 3D spatial choreography (`index.html` lines 1726–1801).
pub fn compute_3d_poses(springs: &KodoSprings) -> ComputedPoses {
    compute_3d_poses_with_recede(springs, 0.0)
}

/// Same unified 3D spatial choreography with optional Issue #58 ACC-OFF subtle `-3%` Z-recede
/// (`recede` in `0.0..=1.0`, `tz = -28.0 * recede` at `perspective = 900 px` -> `0.97x` scale).
pub fn compute_3d_poses_with_recede(springs: &KodoSprings, recede: f32) -> ComputedPoses {
    compute_3d_poses_with_entry(springs, recede, None, 0.0)
}

/// Unified 3D spatial choreography with ACC-OFF recede AND unified `Greenlight -> CarPlay` entry
/// recede (`-130 px` Z-recede, `+10 px` Y drift, `+0.14 rad` horizon tilt on whichever outgoing
/// native plane `cp_enter_from` is simultaneously dissolving into CarPlay).
pub fn compute_3d_poses_with_entry(
    springs: &KodoSprings,
    recede: f32,
    cp_enter_from: Option<Screen>,
    cp_enter_p: f32,
) -> ComputedPoses {
    compute_3d_poses_with_transitions(springs, recede, cp_enter_from, cp_enter_p, None)
}

/// Unified 3D spatial choreography supporting symmetric `-130 px / +0.14 rad <-> 0` glides in
/// BOTH directions across all native planes (`Home`, `Settings`, `FM`, `Maps`, `CarPlayStandby`).
pub fn compute_3d_poses_with_transitions(
    springs: &KodoSprings,
    recede: f32,
    cp_enter_from: Option<Screen>,
    cp_enter_p: f32,
    cp_exit_to: Option<Screen>,
) -> ComputedPoses {
    let z_recede = -28.0 * recede.clamp(0.0, 1.0);
    let ep = cp_enter_p.clamp(0.0, 1.0);
    let home_w = springs.home_w.v.clamp(0.0, 1.0);
    let set_w = springs.set_w.v.clamp(0.0, 1.0);
    let fm_w = springs.fm_w.v.clamp(0.0, 1.0);
    let maps_w = springs.maps_w.v.clamp(0.0, 1.0);
    let vehicle_w = springs.vehicle_w.v.clamp(0.0, 1.0);
    let standby_w = springs.standby_w.v.clamp(0.0, 1.0);
    let cp_w = springs.cp_w.v.clamp(0.0, 1.0);
    let scroll_vel = springs.home_scroll.vel;

    // CarPlay Primary (Z=0) <-> Blurred Zoomed Ambient Backdrop on Home CarPlay Stop (Z=1)
    let cp_zoom = 1.0 - cp_w;
    let cp = Pose3D {
        pos: [0.0, 0.0, cp_zoom * 140.0 + z_recede],
        rot: [0.0, 0.0, 0.0],
    };

    // Home Horizon Crest (Z=1, hinged right on Home's horizon y=266)
    let home_dive = (set_w + fm_w + maps_w + vehicle_w + standby_w).min(1.0);
    let bank = (-scroll_vel * 0.022).clamp(-0.06, 0.06);
    let home_cp = if cp_enter_from == Some(Screen::Home) {
        ep
    } else if cp_exit_to.is_none() || cp_exit_to == Some(Screen::Home) {
        cp_w
    } else {
        0.0
    };
    let home = hinge_pose_x(
        266.0,
        0.0,
        home_cp * 10.0 - home_dive * 10.0,
        -home_cp * 130.0 + home_dive * 110.0 + z_recede,
        home_cp * 0.14 - home_dive * 0.26,
        bank,
        0.0,
    );

    // Settings Beyond the Horizon (Z=2) — 3D hinge around Horizon Ridge (y=126)
    let set_dist = (1.0 - set_w).max(0.0);
    let in_rail = springs.rail_act.v.clamp(0.0, 1.0);
    let in_pane = 1.0 - in_rail;
    let cat_bank = (-springs.cat_x.vel * 0.00011).clamp(-0.045, 0.045) * set_w;
    let set_ep = if cp_enter_from == Some(Screen::Settings) {
        ep
    } else if cp_exit_to == Some(Screen::Settings) {
        cp_w
    } else {
        0.0
    };

    let set_rail = hinge_pose_x(
        126.0,
        0.0,
        -set_dist * 20.0 - in_pane * 4.0 + set_ep * 10.0,
        -set_dist * 260.0 - in_pane * 38.0 - set_ep * 130.0 + z_recede,
        set_dist * 0.31 + in_pane * 0.16 + set_ep * 0.14,
        0.0,
        0.0,
    );

    let set_pane = hinge_pose_x(
        126.0,
        0.0,
        -set_dist * 14.0 + in_rail * 6.0 + set_ep * 10.0,
        -set_dist * 280.0 - in_rail * 56.0 - set_ep * 130.0 + z_recede,
        set_dist * 0.34 + in_rail * 0.15 + set_ep * 0.14,
        cat_bank,
        0.0,
    );

    // FM / USB Audio Beyond the Horizon (Z=2, hinged on its woven silk horizon y=266)
    let fm_dist = (1.0 - fm_w).max(0.0);
    let fm_ep = if cp_enter_from == Some(Screen::Fm) {
        ep
    } else if cp_exit_to == Some(Screen::Fm) {
        cp_w
    } else {
        0.0
    };
    let fm = hinge_pose_x(
        266.0,
        0.0,
        -fm_dist * 20.0 + fm_ep * 10.0,
        -fm_dist * 260.0 - fm_ep * 130.0 + z_recede,
        fm_dist * 0.31 + fm_ep * 0.14,
        0.0,
        0.0,
    );

    // Offline Vector Maps Beyond the Horizon (Z=2, exact 18 deg / 0.31 rad unfold around y=266)
    let maps_dist = (1.0 - maps_w).max(0.0);
    let maps_ep = if cp_enter_from == Some(Screen::Maps) {
        ep
    } else if cp_exit_to == Some(Screen::Maps) {
        cp_w
    } else {
        0.0
    };
    let maps = hinge_pose_x(
        266.0,
        0.0,
        -maps_dist * 20.0 + maps_ep * 10.0,
        -maps_dist * 260.0 - maps_ep * 130.0 + z_recede,
        maps_dist * 0.31 + maps_ep * 0.14,
        0.0,
        0.0,
    );

    // Native 3-Tab Vehicle App Beyond the Horizon (Z=2, exact 18 deg / 0.31 rad unfold around y=266)
    let vehicle_dist = (1.0 - vehicle_w).max(0.0);
    let vehicle_ep = if cp_enter_from == Some(Screen::Vehicle) {
        ep
    } else if cp_exit_to == Some(Screen::Vehicle) {
        cp_w
    } else {
        0.0
    };
    let vehicle = hinge_pose_x(
        266.0,
        0.0,
        -vehicle_dist * 20.0 + vehicle_ep * 10.0,
        -vehicle_dist * 260.0 - vehicle_ep * 130.0 + z_recede,
        vehicle_dist * 0.31 + vehicle_ep * 0.14,
        0.0,
        0.0,
    );

    // CarPlay Standby / Pairing Beyond the Horizon (Z=2, exact 18 deg / 0.31 rad unfold around y=266)
    let standby_dist = (1.0 - standby_w).max(0.0);
    let standby_ep = if cp_enter_from == Some(Screen::CarPlayStandby) {
        ep
    } else if cp_exit_to == Some(Screen::CarPlayStandby) {
        cp_w
    } else {
        0.0
    };
    let standby = hinge_pose_x(
        266.0,
        0.0,
        -standby_dist * 20.0 + standby_ep * 10.0,
        -standby_dist * 260.0 - standby_ep * 130.0 + z_recede,
        standby_dist * 0.31 + standby_ep * 0.14,
        0.0,
        0.0,
    );

    let cam_target_roll = 0.0;
    let cam_target_yaw = bank * home_w + cat_bank * 0.45;
    let cam_target_pitch = (home_dive * 0.07 - cp_w * 0.06) + in_pane * set_w * 0.025;
    let motion = (springs.cam_z.vel.abs() * 0.32
        + scroll_vel.abs() * 0.06
        + springs.rail_act.vel.abs() * 0.08)
        .min(1.1);

    ComputedPoses {
        cp,
        home,
        set_rail,
        set_pane,
        fm,
        maps,
        vehicle,
        standby,
        cam_target_roll,
        cam_target_yaw,
        cam_target_pitch,
        motion,
    }
}
