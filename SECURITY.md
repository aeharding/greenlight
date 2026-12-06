# Security & Safety Policy

## Experimental Automotive Software

Greenlight OS is experimental, community-developed software that runs on
automotive infotainment hardware. Bugs in infotainment or vehicle-bus software
can create safety hazards or distract the driver. Use strictly on bench
hardware or at your own risk in accordance with all applicable laws.

## Non-Negotiable Safety Invariants

All changes to Greenlight OS are held to the following core invariants (enforced
via `scripts/check-safety-invariants.sh --strict` and CI):

1. **Zero-Brick Hardware Partitioning:** Internal boot flash (`ecspi1` NOR),
   internal stock rootfs (`gpmi` NAND), internal eMMC (`usdhc3`), and eFuses
   (`ocotp`) MUST remain disabled in `board/mazda-gen1/imx6q-mazda-cmu.dts` and
   locked off in `board/mazda-gen1/kernel.fragment`. Greenlight OS runs from
   RAM + removable SD/USB storage only.
2. **FMVSS 111 Unconditional Rearview Preemption:** Hardware Reverse camera
   preemption MUST unconditionally override UI, projection, backlight dimming,
   and powerdown/sleep transitions.
3. **Bounded Embedded Inputs & Fail-Closed Interlocks:** IPC sockets, storage
   paths, OTA/boot manifests, and vehicle-bus parsers must enforce strict bounds,
   symlink/traversal rejection (`O_NOFOLLOW`), and fail-closed verification.

## Reporting a Vulnerability or Safety Defect

If you discover a security vulnerability, zero-brick invariant bypass, or
safety-critical defect:

- **Do not** open a public issue with an active exploit against vehicle systems.
- Report privately via **GitHub Security Advisories** ("Security" → "Report a
  vulnerability" on `aeharding/greenlight`).
- Include affected file/commit, reproduction steps (or deterministic host/sim
  test case), and safety impact.
