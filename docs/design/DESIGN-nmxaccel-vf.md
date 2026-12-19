# DESIGN - reviving NMXAccel on the VF (the WS-present path)

2026-12-19. Why: WindowServer does see our virtual panel (two AppleDisplay
instances) but only polls `kIOAccelSurfaceControl` on the accel shim - it never
presents. The old stack's own answer (WTLIntelGfx docs/status-archive/
virtual-panel-gl-status.md:89-91) is that the ACCELERATOR adopts the boot/virtual
framebuffer as **head 4** through the IOGraphicsAccelerator2 family, and WS
presents through that display machine. A bare IOAccelerator shim is not that
family, which is exactly the difference we observe.

## Current pieces

- IntelVirtualFB: a self-contained IOFramebuffer + accel shim (IOAccelerator)
  under its own nub. It enumerates as a display but is not adopted for presents.
- NMXAccel (nullmoth/kexts/NVRM/accel, built from this repo): an
  IOGraphicsAccelerator2 with the VM paths merged in on 2026-12-17 - head-4
  discovery for NMIntelFB/IONDRV, boot-aperture scanout description,
  system-memory VRAM, GPU VA, display-pipe transactions (vblank bulk copy, l10r
  narrowing, WTLFlipCount), scanout query, the XGDR DRM relay client, and the
  Metal plugin name gated by the WS gate.
- NMXAGDC: the AGDC plugin (the merged AGDC auto-arm accepts the head-4 panel).
- The Metal plugin in /Library/GPUBundles with the WS gate.

## What is missing on the VF

1. `nmxgpu-claimed` is only set by the non-VF `IntelXe::start`
   (IntelXe.cpp:1331). NMXAccel's personality requires it
   (IOPropertyMatch nmxgpu-claimed=true), so on the VF it never matches. The VF
   bring-up should set it when the device comes up (vfDeviceInit, `up = true`).
2. NMXAccel is not installed (the Dec 17 experiment ended in a full rollback
   after WindowServer aborts in CoreDisplay_CreateDisplayForCGXDisplayDevice).

## Proposed order (one boot per step, rollback ready)

1. Set `nmxgpu-claimed` on the VF when it comes up (one line; no behaviour
   change until NMXAccel exists). Rebuild IntelXe, stage, boot, confirm the
   property in ioreg.
2. Install NMXAccel with the WS gate CLOSED (`debug.nmxaccelfb` not set): it
   should match, start, adopt head 4 as a framebuffer resource and leave WS on
   the software path. Confirm no abort, no panic, and that IntelVirtualFB's shim
   and NMXAccel coexist (both accelerators under the same PCI device).
3. Open the gate for WS only after (2) is clean, one boot, watching for the
   CoreDisplay assert. If it aborts, the rollback is removing NMXAccel from L/E
   (its backups are in /Library/XeGfx/kexts-baks).

## Rules that apply

- Every kext must honor `-intelgpuoff` (AGENTS.md): NMXAccel's personality is
  on the PCI device, so add the check there if it is not inherited from
  IntelXe's claim (it matches only when IntelXe claimed the device - an inert
  IntelXe never claims).
- One bring-up per boot; never touch PF-only registers; the VF reset is
  one-shot.
- Keep IntelVirtualFB working: the display must survive every step.
