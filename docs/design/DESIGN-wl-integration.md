# WTL integration into this tree - plan and bring-up record

Started 2026-12-17. The goal, as directed: continue the driver from THIS tree (not from
WTLIntelGfx) and fold the WindowServer-integration work of the WTL stack into it, adopting
the kernel side too where it applies. This file is the working record; the live state is in
`~/devel/virt/logs/agent-state.md` on the development machine.

## Why this direction

This tree is a much later snapshot of the shared nullmoth lineage and has Metal 4 layer
support, descriptor buffers, sparse textures, tile pipelines and RT layout v5 - surface our
fork never grew. Our stack's strength is the VM/display integration (VF bring-up, AGDC,
virtual display, capture/present clients, WindowServer workarounds). Integrating on top of
this tree keeps its newer API surface and re-homes our integration work.

## Decisions (2026-12-17)

1. Integration branch: `wl-integration` off `main`, pushed to the user's Forgejo
   (`aco/WTLIntelGfx` repo, remote `forgejo`).
2. Kernel scope: adopt this tree's kexts as the base, folding our kernel-side work
   (VF, AGDC handshake, virtual-display framebuffer, present client) into them over time.
3. Deployment: install early and iterate on the live VM, with backups and rollback.
4. Reboots: autonomous but documented-rule bound (commit+push, resume token armed with
   kern.boottime, reboots >= 15 minutes apart in real time).

## Bring-up on the development VM (2026-12-17)

Environment facts needed to build the plugin here:

- Vulkan headers must be 1.4.363 (the tree uses `VK_KHR_device_address_commands`,
  `vkCmdBindVertexBuffers3KHR`). A `Vulkan-Headers` v1.4.363 checkout in `external/` works;
  `MESA_INCLUDE` points at its `include/`.
- `MACKERNELSDK` is taken from another checkout on the machine (no `external/MacKernelSDK` here yet).
- The air-runtime package URL in `nullmoth/build/build-intelxe.sh` now 404s (nullmoth
  v2.1.0 release gone). `air-runtime/libLLVM.dylib` + `libzstd.1.dylib` were instead taken
  from the already-installed WTL stack's `NVMTLDriver.bundle/Contents/MacOS/air-runtime`
  (the same reader family). Replace if the upstream package reappears.
- cargo/rustc 1.100 build the translator natively (the host is x86_64, the target is the host).
- Build command used: `MACKERNELSDK=... MESA_INCLUDE=... bash nullmoth/build/build-intelxe.sh plugin`.

## First probe: this plugin on the WTL kernel stack (2026-12-17)

`refprobe` (a small dlopen probe, the same trick as WTL `mtlprobe`'s `NM_TEST_PLUGIN`) dlopens
`build/nullmoth/NVMTLDriver.bundle/Contents/MacOS/NVMTLDriver`, gets the `NMXAccel` service
(the WTL accelerator uses the same service class name) and instantiates `NVMTLDevice`
with `initWithAcceleratorPort:`.

First result: device created, queue created, and a private-buffer GPU fill + copy-back
command buffer COMPLETED with correct contents. Vulkan through the WTL ANV came up with no
refusals in the log.

Widened the same probe across the Metal surface (each step verified by readback):

| step | result |
|---|---|
| buffer fill + copy back | PASS |
| texture upload + blit readback | PASS |
| render-pass clear + readback | PASS |
| runtime MSL compile (`newLibraryWithSource:`) | PASS |
| compute pipeline + dispatch | PASS |
| IOSurface-backed texture, render clear, CPU read | PASS |
| CAMetalLayer nextDrawable + presentDrawable | PASS |

So the plugin half of this tree runs the basic Metal surface INCLUDING the drawable
present path on the WTL kernel stack (10/10 steps); the Metal 4 layer is opt-in via `NVMTL_METAL4`.
The present path reaching the accelerator cleanly is what makes the kernel-side adoption
the remaining work rather than a plugin rewrite.

Bring-up gotcha worth keeping: the air-runtime needs its WHOLE sibling dylib set
(libffi, libedit, libz, libxml2, libiconv, the icu family), not just libLLVM + libzstd -
`@loader_path` references fail silently one library at a time otherwise.

## Next steps (rough order)

1. Exercise more of the Metal surface through `refprobe` (textures, render passes, draws) and
   note every kernel-interface call this tree makes that the WTL stack does not answer.
2. Map this tree's accelerator ABI (IOAccel user clients, surface/present calls) against the
   WTL XeGfxAccel surface-share escape and XGPR present client; design the bridge entries.
3. Bring up the kexts: build `NMXAccel`/`NMXAGDC` here, diff against XeGfxAccel/XeGfxAGDC's
   responsibilities, and plan where the VF and virtual-display code lives.
4. Port WTL's accumulated fixes from the audit (`ref-audit-2026-12-17.md`) as needed.

## Bring-up record (2026-12-17) - the VM runs the unified stack

The four steps above were carried out and the merged stack is what the VM boots now:

- **Adopted kexts**: `NMXAccel` and `NMXAGDC` (this tree) run the VM; `XeGfx` (the i915 port plus
  the IOKit shim) and `NMIntelFBVirtual` (the virtual panel) stay as the hardware-specific parts.
  `XeGfxAccel`/`XeGfxAGDC` are retired.
- **VM paths merged under `NMX_XEGFX`** (all in `nvrm-accel.cpp` unless noted): the VF personality
  (0x7d67 + nmxgpu-claimed), head-4 framebuffer discovery with the ancestor walk, boot-framebuffer
  scanout description, the system-memory "VRAM" allocator with the CPU-only panel fall-through,
  IORangeAllocator GPU VA with no-op commits, the vblank-synced copy transaction with l10r
  narrowing and WTLFlipCount, the 'XGDR' DRM ioctl relay (WindowServer cannot ioctl /dev nodes -
  without it ANV enumerates zero devices in WS), and in `NVRMAGDC`: generic IOFramebuffer
  targeting, the 0x980 pointer gate, 0x2001 acceptance and VM auto-arm.
- **Arming is in-kernel** now: NMXAGDC auto-arms on the head-4 panel (`nmx-agdc-up`), NMXAccel's
  auto-arm registers the pipe, and the plugin's WS gate reads the arm state. The old
  daemon-that-writes-sysctls-and-restarts-WindowServer is retired
  (`/Library/XeGfx/com.aco.xegfx-metalboot.plist.retired`).
- **Verified live**: WindowServer runs the Metal compositor with their plugin over this accel
  ("pdev 1 physical device(s)", "Metal compositor activated"), display-pipe transactions copy
  frames with zero failures.
- **Known open items**: WindowServer aborts silently after stretches (it self-recovers via
  launchd; needs an lldb capture), and a shutdown-only `pmap_recycle_page` panic
  (`logs/report-2026-12-17-pmap-recycle-panic.md` - the traces now in the build name the release
  step at the next shutdown).
- **Operational note**: on this VM the kernel loads the copies stashed in the AuxKC, so a kext
  change reaches the live system only after `kmutil load -z -p <kext>` and a reboot, and the
  running UUID must be checked against the installed binary before trusting a test result.
