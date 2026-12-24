# INTEL.md - turning the Intel GPU driver stack off (aco-dev-3)

Host: `novi-server` (Linux) runs the macOS VM `aco-dev-3`. This file is for the
host's `aco` home directory, so the stack can be disabled from the outside when
the VM misbehaves. Written 2026-12-19.

## TL;DR

| I want... | Boot-arg |
|---|---|
| **Everything of ours inert** (IntelXe, IntelVirtualFB, GpuProbe) | `-intelgpuoff` |
| IntelXe completely inert (the display stays up) | `-intelxe_off` |
| IntelVirtualFB completely inert | `-nmintelfboff` |
| IntelVirtualFB virtual panel reported as built-in Retina (old default) | `nmintelfb_builtin=1` |
| Limit IntelVirtualFB virtual panel modes exposed | `nmintelfb_modes=1..11` (default 11) |
| The VF bring-up impossible (the default) | no `intelxe_vf_relay` |
| The VF bring-up available for live work, nothing at boot | `intelxe_vf_relay=0` |
| Run a bring-up level at boot | `intelxe_vf_relay=1..6` |
| Expose the VF media GuC memirq knob (default off) | `intelxe_media_memirq=0` |
| Enable VF media GuC memirq KLVs (source 24/status 0x18f) | `intelxe_media_memirq=1` |

`-intelgpuoff` is checked in `probe()` (or the kmod entry) of every kext we build,
before any device, buffer or NVRAM access - it is the one argument to add when a
boot has to be guaranteed not to run our code.

Levels: 1 GuC MMIO + PF relay, 2 + self-config KLVs, 3 + runtime registers,
4 + CT relay, 5 + MSI-X, 6 + device init.

The old XeGfx/WTL stack is gone from this system. The only Intel kexts left are
`IntelXe` and `IntelVirtualFB` (plus `GpuProbe`).

## Where boot-args live - edit BOTH

1. **Guest NVRAM**: `sudo nvram boot-args="..."`
2. **OpenCore ESP** (`/dev/disk0s1`), `EFI/OC/config.plist` -> `NVRAM` -> `Add` ->
   `7C436110-AB2A-4BBB-A880-FE41995C9F82` -> `boot-args`. OpenCore rewrites
   NVRAM from this every boot, so a change made only in (1) is lost at the next boot.

In the guest:

```bash
sudo nvram boot-args="$(nvram boot-args | cut -f2-) -intelxe_off"   # append
sudo nvram boot-args="..."                                          # or set exactly
```

ESP edit (guest, careful - back up first):

```bash
sudo mkdir -p /tmp/esp && sudo mount -t msdos /dev/disk0s1 /tmp/esp
sudo cp /tmp/esp/EFI/OC/config.plist /tmp/esp/EFI/OC/config.plist.bak
python3 - <<'EOF'
import plistlib
p='/tmp/esp/EFI/OC/config.plist'
c=plistlib.load(open(p,'rb'))
k='7C436110-AB2A-4BBB-A880-FE41995C9F82'
c['NVRAM']['Add'][k]['boot-args'] += ' -intelxe_off'
plistlib.dump(c, open(p,'wb'), fmt=plistlib.FMT_XML)
EOF
sync && sudo umount /tmp/esp
```

From the host while the VM is down, the ESP can be reached through the VM disk
image (`qemu-nbd`) - see `HOST-AGENT-OPENCORE.md` in the project.

## What each switch does

- **`-intelgpuoff`** - the shared inert switch: IntelXe declines in `probe()`,
  IntelVirtualFB's loader/probe/attach/start all decline, GpuProbe neither maps
  BAR0 nor registers its sysctl.
- **`-intelxe_off`** - IntelXe declines in `probe()` (and `start()` returns
  false): no VF survey, no bring-up, no `debug.intelxe` sysctls. The display
  keeps working because `IntelVirtualFB` matches the Intel PCI device itself and
  publishes its own nub; it does not depend on IntelXe.
- **`-nmintelfboff`** - IntelVirtualFB's loader does not attach the panel nub and
  the framebuffer never starts (honored on every path since 0.2; before that it
  was only checked on the real-PCI path, so the virtual build attached anyway).
- **`nmintelfb_builtin=1`** (boot-arg, default 0; runtime `debug.nmintelfb_builtin`)
  - how the virtual panel reports `kConnectionFlags` to WindowServer. 0 =
  external display: macOS picks the 1x mode (1920x1080 points/pixels, normal UI
  size) and System Settings lists the driver's modes. 1 = built-in Retina: macOS
  applies 2x HiDPI to the current mode (1920x1080 -> UI looks like 960x540), the
  behavior before IntelVirtualFB 0.8.
- **`nmintelfb_modes=1..11`** (boot-arg, default 11; runtime `debug.nmintelfb_modes`)
  - how many of the virtual panel's modes are exposed: 1 1920x1080@60,
  2 +1280x720@60, 3 +1600x900@60, 4 +2560x1440@60, 5 +3840x2160@30,
  6 +1024x768@60, 7 +1366x768@60, 8 +1440x900@60, 9 +1680x1050@60,
  10 +1920x1200@60, 11 +2560x1600@60.
- **EDID/DDC** - IntelVirtualFB publishes a valid EDID 1.4 (`IODisplayEDID`
  before `IOFramebuffer::start`, `hasDDCConnect`/`getDDCBlock`,
  `kConnectionSupportsHLDDCSense`) for manufacturer WTL, product 0x7d67, 24"
  527x296 mm panel, native 1920x1080@60.
- **`intelxe_vf_relay`** - presence gates the VF bring-up sysctls (since 0.1.46).
  - absent (default): the VF is surveyed read-only; `debug.intelxe.vf_relay`
    and the A/B levers do not exist, so nothing can start the bring-up.
  - `=0`: the sysctls are registered for live work, nothing runs at boot.
  - `=1..6`: the sysctls are registered and that level runs once at boot.
- **`intelxe_ct_uc=0|1`** - how a VF maps its GuC CTB (descriptor + H2G/G2H rings). Default 1:
  CPU mapping `allocUC` (uncached) and GGTT PAT 2 (`XE_CACHE_NONE` on Xe_LPG), like the memirq
  page, because the CPU and GuC write different fields of the same 64-byte descriptor line
  (the WB/PAT3 path lost the media H2G tail under load in this VM). 0 = WB `alloc` + PAT 3
  for A/B. Boot-time choice; `debug.intelxe.ct_uc` reports it (and sets the value used at
  the next CT allocation).
- **`intelxe_media_wa=0|1`** (boot-arg, default 1; runtime `debug.intelxe.media_wa` used for new allocations) -
  Wa_22016122933 for media version 13.00: Media GT shared memory (media LRCs, mMisc, media CTB, and the media GuC's
  firmware/ADS/HuC/SLPC objects) is write-combined on the CPU side and PAT index 2 (uncached on Xe_LPG) on the GPU
  side; the primary GT's CTB/memirq pages keep their existing UC/PAT 2 setup. 0 = the old WB/PAT 3 path for A/B.
  Effective at the next bring-up/CT setup or new media LRC allocation.
- **`intelxe_media_memirq=0|1`** - presence of this boot-arg registers `debug.intelxe.media_memirq`
  and sets its initial value (absent: the knob does not exist and media memirq stays off). 1 programs the media
  GuC SELF_CFG memirq source/status KLVs (`INTR_MGUC`: source byte 24, status vector 24*16) before its CT is
  enabled; 0 leaves media memirq off. The runtime sysctl can enable it live through the media GuC MMIO channel;
  disabling stops programming it at the next media CT setup (already-programmed KLVs remain safe: the handler
  still clears source 24 and polls media as backstop).
- **`debug.intelxe.vf_relay=N`** (runtime, only when enabled) - runs a level on
  demand. One bring-up at a time (`EBUSY` otherwise), serialized with the device
  lock, and refused (`EBUSY`) once the device is up; there is no async cancel:
  the call runs to completion or panics; the way to stop it is to not start it.
- **`debug.intelxe.ct_clflush=0|1`** (runtime, all boot paths with the driver) -
  CTB descriptor/ring cache maintenance. 0 (default, Linux `xe_guc_ct.c`): plain
  write-back stores/loads with fences, no `clflush` of the shared descriptor
  lines (the CPU and GuC write different fields of the same 64-byte line, and a
  `clflush` write-back can carry stale sibling fields); 1 = the legacy
  `flushRange` clflush path for A/B.
- **`debug.intelxe.trace=0|1`** (runtime, default 0) - verbose diagnostics:
  per-schedule-enable PDP register dumps, the `IntelXeRegCtx` registry property
  per user queue, and one log line per relayed VF GGTT page. Off by default
  (the per-event register reads and per-queue/per-page logs are otherwise
  skipped); set 1 while debugging.

## Recovery if the VM will not boot

- **Safe mode**: add `-x` to boot-args. Third-party kexts are not loaded.
- **Remove the kexts**: mount the data volume, move `IntelXe.kext` /
  `IntelVirtualFB.kext` out of `/Library/Extensions`, `touch /Users/aco/.agent-stop`,
  then `kmutil rebuild` (a repair script for this is `e.sh` at the ESP root).
- **Panic loop rule**: max 3 retries per distinct panic signature, then stop and
  write a report. Panics are in `/Library/Logs/DiagnosticReports/Kernel-*.panic`;
  the backtrace names the kext.

## Host-side state (important)

The VF's GuC/FLR state belongs to the PF and **survives guest reboots**. A guest
reboot does not clear a wedged VF channel or a hung host engine; only a VM
shutdown + power-on (or a host i915 reload) does. Never reboot the guest
repeatedly within minutes - space reboots >= 5 minutes in real time (this VM's
clock steps; use sleeps, not epoch math).

## Logs

- `/Library/Logs/DiagnosticReports/` - `Kernel-*.panic`, `WindowServer-*.ips`,
  `shutdown_stall_*`
- ESP root - `opencore-*.txt` (file name is UTC; `Target=67` + `ApplePanic` are
  enabled in the OpenCore config), `panic-*.txt` if the bootloader captured one
- `sudo dmesg` (kernel message buffer), `log show --last 10m --predicate ...`
- Project state: `~/devel/virt/logs/agent-state.md`; analyses:
  `~/devel/virt/logs/report-*.md`

## Automation

`touch ~/.agent-stop` (or `~/devel/virt/.agent-stop`) stops the OpenCode
watchdog, autostart and resume agents. The 5/10-minute continuation automations
are paused. Removing the stop file re-enables them - **first clear
`~/devel/virt/.agent-resume-needed`**, which currently holds a stale boot token
and would otherwise fire a "continue and reboot" prompt immediately.
