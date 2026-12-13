<div align="center">
  <br />
  <a href="https://aeharding.github.io/greenlight/">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="docs/assets/greenlight-logo-dark.svg" />
      <source media="(prefers-color-scheme: light)" srcset="docs/assets/greenlight-logo-light.svg" />
      <img src="docs/assets/greenlight-logo-dark.svg" alt="Greenlight" width="84" height="84" />
    </picture>
  </a>

  <h1>Greenlight</h1>

  <p><strong>Instant wireless CarPlay for Mazda — zero retrofit hardware required.</strong></p>

  <p>
    A pure-Rust infotainment OS for 2014+ Mazda Connect Gen-1 — the flagship OS of <a href="https://github.com/aeharding/mzd-kit">mzd-kit</a>.
  </p>

  <p>
    <a href="https://aeharding.github.io/greenlight/"><strong>Explore Greenlight →</strong></a>
    &nbsp;&nbsp;·&nbsp;&nbsp;
    <a href="docs/quickstart.md">Quickstart</a>
    &nbsp;&nbsp;·&nbsp;&nbsp;
    <a href="ARCHITECTURE.md">Architecture</a>
    &nbsp;&nbsp;·&nbsp;&nbsp;
    <a href="docs/developing.md">Developing</a>
  </p>

  <p>
    <a href="https://github.com/aeharding/greenlight/actions/workflows/ci.yml"><img src="https://github.com/aeharding/greenlight/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI & Safety Gate" /></a>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPL--3.0--or--later-blue.svg" alt="License: GPL-3.0-or-later" /></a>
  </p>
  <br />
</div>

> [!WARNING]
> **Not ready for public testing:** Greenlight and `mzd-kit` are still under active development and unstable. Please give us a few weeks.

<br />

- **A ground-up rebuild** — mainline Linux and pure-Rust 60 fps GLES2 with zero factory webviews or legacy Mazda Connect code.
- **Instant wireless CarPlay, zero hardware mods** — runs on your stock factory unit with no USB hub retrofit or dongles via [`cprxd`](https://github.com/aeharding/cprxd).
- **Native cabin audio & controls** — FM/RDS radio, lossless USB audio (FLAC / MP3 / WAV), factory Bose DSP, and physical Commander knob.
- **Dual-boot & byte-perfect factory restore** — try from USB with zero internal writes, dual-boot alongside stock Mazda Connect, or restore a byte-for-byte exact factory system anytime via [`mzd-kit`](https://github.com/aeharding/mzd-kit).

<br />

### Documentation

| | |
|---|---|
| **[Website](https://aeharding.github.io/greenlight/)** | Feature showcase & downloads *(coming soon)* |
| **[Quickstart](docs/quickstart.md)** | Live USB, internal install & factory restore |
| **[Architecture](ARCHITECTURE.md)** | 3-repo architecture (`mzd-kit` · `greenlight` · `cprxd`) & repository map |
| **[Developing](docs/developing.md)** | Virtual CMU simulator (`mzd-vm`), ARMv7 cross-builds & bench tests |

<br />

<sub>
  <strong>Experimental Automotive Software — No Warranty.</strong>
  Licensed under <a href="LICENSE">GNU GPL-3.0-or-later</a> (Inter font <a href="NOTICE">SIL OFL-1.1</a>).
  No proprietary firmware blobs or unlicensed CarPlay binaries are included in this repository.
</sub>
