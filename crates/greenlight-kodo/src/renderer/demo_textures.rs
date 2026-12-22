//! Procedural CarPlay and Reverse camera textures for desktop simulator and preview builds.

use std::f32::consts::PI;

use crate::{SCREEN_H, SCREEN_W};

/// Generate a crisp simulated Apple CarPlay map + music card + LHD dock 800x480 RGBA frame
/// for desktop simulator / visual preview verification.
pub fn fill_demo_carplay_rgba(dst: &mut [u8], is_day: bool) {
    let w = SCREEN_W as usize;
    let h = SCREEN_H as usize;
    let bg = if is_day {
        [236, 234, 226]
    } else {
        [21, 25, 33]
    };
    let park = if is_day {
        [205, 232, 196]
    } else {
        [21, 43, 35]
    };
    let ocean = if is_day {
        [169, 213, 245]
    } else {
        [18, 36, 58]
    };
    let road = if is_day {
        [255, 255, 255]
    } else {
        [37, 44, 58]
    };
    let dock = if is_day {
        [244, 245, 247]
    } else {
        [20, 22, 28]
    };
    let route = [10u8, 132, 255];
    let nav_card = [24u8, 128, 64];
    let mus_card = if is_day {
        [250, 250, 252]
    } else {
        [28, 32, 40]
    };

    for y in 0..h {
        for x in 0..w {
            let mut c = bg;
            if x < 84 {
                c = dock;
                if x == 83 {
                    c = if is_day {
                        [215, 218, 224]
                    } else {
                        [42, 46, 56]
                    };
                }
                // 3 dock app icons
                for &(ic, iy) in &[
                    ([34u8, 197, 94], 142i32),
                    ([10u8, 132, 255], 216),
                    ([250u8, 45, 72], 290),
                ] {
                    if (x as i32 - 42).abs() <= 22 && (y as i32 - iy).abs() <= 22 {
                        c = ic;
                    }
                }
            } else {
                // Coastal park left, ocean right
                if x < 280 - (y / 4) && y < 200 {
                    c = park;
                }
                if x > 640 + (y / 7) {
                    c = ocean;
                }
                // Arterial roads
                let rx1 = 120.0 + (480.0 - y as f32) * (310.0 / 480.0);
                if (x as f32 - rx1).abs() < 5.5 {
                    c = road;
                }
                if (x as f32 - (520.0 + y as f32 * 0.08)).abs() < 5.0 {
                    c = road;
                }
                // Blue active navigation route
                let route_x = if y >= 240 {
                    410.0 + (480.0 - y as f32) * (20.0 / 240.0)
                } else {
                    430.0 + (240.0 - y as f32) * (145.0 / 110.0)
                };
                if (x as f32 - route_x).abs() < 8.0 && y >= 120 {
                    c = route;
                }
                // GPS puck halo
                let d_puck = ((x as f32 - 423.0).powi(2) + (y as f32 - 316.0).powi(2)).sqrt();
                if d_puck < 15.0 {
                    c = [255, 255, 255];
                }
                if d_puck < 8.0 {
                    c = route;
                }
                // Green turn banner card (102..368, 16..110)
                if (102..368).contains(&x) && (16..110).contains(&y) {
                    c = nav_card;
                }
                // Music card (548..784, 16..134)
                if (548..784).contains(&x) && (16..134).contains(&y) {
                    c = mus_card;
                }
            }
            let idx = (y * w + x) * 4;
            dst[idx] = c[0];
            dst[idx + 1] = c[1];
            dst[idx + 2] = c[2];
            dst[idx + 3] = 255;
        }
    }
}

/// Generate a simulated ADV7180 wide-angle rear camera asphalt parking bay frame (800x480 RGBA).
pub fn fill_demo_reverse_rgba(dst: &mut [u8], is_day: bool) {
    let w = SCREEN_W as usize;
    let h = SCREEN_H as usize;
    for y in 0..h {
        let yf = y as f32;
        for x in 0..w {
            let xf = x as f32;
            let mut c = if y < 174 {
                let u = yf / 174.0;
                if is_day {
                    [
                        (44.0 + 27.0 * u) as u8,
                        (53.0 + 28.0 * u) as u8,
                        (66.0 + 31.0 * u) as u8,
                    ]
                } else {
                    [
                        (9.0 + 9.0 * u) as u8,
                        (11.0 + 11.0 * u) as u8,
                        (16.0 + 14.0 * u) as u8,
                    ]
                }
            } else {
                let u = (yf - 174.0) / 306.0;
                if is_day {
                    [
                        (53.0 - 22.0 * u) as u8,
                        (59.0 - 24.0 * u) as u8,
                        (69.0 - 27.0 * u) as u8,
                    ]
                } else {
                    [
                        (19.0 - 9.0 * u) as u8,
                        (22.0 - 10.0 * u) as u8,
                        (28.0 - 12.0 * u) as u8,
                    ]
                }
            };
            // Subtle fisheye parking bay painted lines
            if y >= 175 {
                let u = (yf - 175.0) / 305.0;
                let lx = 255.0 - 145.0 * u;
                let rx = 545.0 + 145.0 * u;
                if (xf - lx).abs() < 2.5 || (xf - rx).abs() < 2.5 {
                    c = [
                        c[0].saturating_add(36),
                        c[1].saturating_add(38),
                        c[2].saturating_add(42),
                    ];
                }
            }
            // Horizon curb
            if y == 174 {
                c = [
                    c[0].saturating_add(28),
                    c[1].saturating_add(28),
                    c[2].saturating_add(30),
                ];
            }
            // Rear bumper silhouette curve at very bottom
            let bumper_y = 480.0 - 17.0 * ((xf / 800.0) * PI).sin();
            if yf >= bumper_y {
                c = [5, 6, 8];
            }
            let idx = (y * w + x) * 4;
            dst[idx] = c[0];
            dst[idx + 1] = c[1];
            dst[idx + 2] = c[2];
            dst[idx + 3] = 255;
        }
    }
}
