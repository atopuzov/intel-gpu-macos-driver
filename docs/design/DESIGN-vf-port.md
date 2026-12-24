# DESIGN - SR-IOV VF support in IntelXe

Status: milestone A done (VF detected in IntelXe, 2026-12-18); this note scopes milestone B.

## The device

An SR-IOV VF of the VM's virtual Intel GPU (8086:7d67, ARL / Xe-LPG). The VF has
MMIO BARs and a PF-provisioned slice of resources; it has no display engine, no
LMEM of its own beyond what the PF provisions, and no PF-only registers.

## References (the oracle)

- `~/devel/virt/downloads/i915-sriov-dkms/drivers/gpu/drm/xe/` - the xe SR-IOV
  source: `xe_sriov.c` (mode probe), `xe_sriov_vf.c` (device-level VF init),
  `xe_gt_sriov_vf.c` (GT-level VF init, the bulk), `xe_pci_sriov.c`,
  `xe_ggtt.c` (VF GGTT notes).
- `~/devel/virt/downloads/i915-sriov-dkms/drivers/gpu/drm/i915/i915_sriov.c` -
  the i915 equivalent, matching the shim stack that already runs here.
- The WTL VF contract: `logs/archive/agent-state-reference-until-2026-12-17.md`
  (mailbox, forcewake, GuC preload, busyness, GGTT observations from the
  working bring-up), plus the working `XeGfx` implementation.

## The VF sequence in xe (what IntelXe must grow)

1. **Mode probe** - `xe_sriov_probe_early`: VF_CAP register read (DONE).
2. **Self-config query** - `xe_gt_sriov_vf_query_config`: read PF-provisioned
   values over MMIO (GGTT range under GGTT lock, LMEM store size, CTXs,
   doorbells). MMIO reads only; the values come from the PF.
3. **GMDID** - cached from the (VF-visible) register; the platform descriptor
   follows from it (ARL already in the ID table).
4. **GuC ABI** - `xe_gt_sriov_vf_bootstrap`: negotiate the VF ABI version with
   the GuC over the VF relay (the PF owns the actual GuC), then read the GuC
   version and query KV pairs (sched groups, paging engines, contexts,
   doorbells) through CT actions.
5. **LMEM** - `xe_tile_sriov_vf_lmem_store`: the VF's VRAM slice (here: system
   memory through GSM; no BAR2 on an integrated VF).
6. **Late init** - `xe_sriov_vf_init_late`.

## Mapping to IntelXe (this tree)

| xe reference | IntelXe today | plan |
|---|---|---|
| `xe_sriov_probe_early` | `gIsVf` from VF_CAP in `IntelXe::start` | DONE |
| `xe_gt_sriov_vf_query_config` | - | read via `rd()` after BAR0 map; log every value |
| GuC VF ABI/relay | `xe_core.cpp` GuC init (PF upload path) | VF branch: no firmware upload, use the preloaded GuC via the VF relay (see the contract log: `__vf_guc_init` in the oracle i915) |
| integrated memory path | `xe_vram.cpp` (LMEM/BAR2) | VF branch: GSM-only, no BAR2 (the exact item on ARL's missing list) |
| MOCS/PAT, LRC images | `IntelXe.cpp` workarounds | gate per VF; the oracle lists them as the ARL gaps too |
| GSC proxy for HuC | - | not needed for VF bring-up (HuC optional) |

## Milestone B order (REVISED 2026-12-18 after reading the oracle)

The correction: almost nothing about a VF's configuration is raw MMIO. Even
the GGTT start/size comes from GuC CT actions (guc_action_query_single_klv64)
over the VF->PF relay, so the GuC relay is the foundation, not a later step.
The LMEM query is DGFX-only (an integrated ARL VF skips it, as xe does).

B1. GuC VF bring-up: use the preloaded GuC (no firmware upload - the oracle
    i915 `__vf_guc_init` does CT+submission only), open the VF relay channel,
    run the VF2PF handshake (major/minor ABI), and read the GuC version.
    The oracle's VF GuC init in full (intel_guc.c __vf_guc_init): CT init,
    submission init, then SLPC supported/selected = false and GUCRC off -
    the PF owns power management. IntelXe equivalents: the GuC/CT setup in
    xe_core.cpp (find its CT rings and HXG send path for the branch).
B2. Self-config queries over the relay: GGTT start/size, contexts,
    doorbells, sched groups, paging engines - log every value.
B3. Integrated memory path for the VF: GSM-only setup, skipping VRAM/BAR2.
B4. Interrupts (MSI-X) and the first GGTT write through the mailbox.
B5. Hand the initialized VF to NMXAccel/NMXAGDC (IntelVirtualFB panel).

## B1 in IntelXe - the concrete surface (found 2026-12-18)

- `IntelXe::ctSetup(gt)` (IntelXe.cpp): allocates the CT blocks, `ggttMap`s them,
  writes the CTB descriptor KLVs with HOST2GUC_SELF_CFG, then enables CTB.
  VF branch: the GGTT slot must come from the VF's PF-provisioned range
  (queried via the relay in B2 - chicken-and-egg the oracle also has: the VF
  writes its CTB registers itself, the GGTT range comes from KLVs later).
- `IntelXe::ctSend(action, len, gt, request)`: unchanged on a VF - the relay
  handshake is an HXG request with GUC_RELAY_ACTION_VF2PF_HANDSHAKE.
- `IntelXe::mmioSend`: the MMIO HXG path; on a VF the same registers are used,
  but no forcewake (the VF has none - the oracle's uncore VF fixes).
- `ggttMap`: must use the VF-provisioned GGTT window.
- Preloaded GuC: skip the firmware fetch/upload; bring up CT + submission
  only, SLPC and GUCRC off (the B1 spec above).

## B1 protocol - the VF2PF handshake (from xe, abi/guc_relay_actions_abi.h)

Sent as an HXG REQUEST over the CT (IntelXe::ctSend(action, len, gt, request=true)):

- msg[0]: ORIGIN=HOST, TYPE=REQUEST, ACTION = GUC_RELAY_ACTION_VF2PF_HANDSHAKE (0x0001)
- msg[1]: bits 31:16 MAJOR, bits 15:0 MINOR (MAJOR_ANY = 0 proposes any)
- response: 2 dwords; msg[0] must be MBZ, msg[1] = accepted MAJOR | MINOR
- the negotiated version is kept as the PF version and gates every later relay
  query (KLV reads) and the migration features

On this VF everything below the relay reads zero (survey 2026-12-18), so the
handshake is the first exchange that can return real configuration.

## GGTT on a VF (xe_ggtt.c, read 2026-12-18)

- A VF has NO aperture: the GGTT window is PF-provisioned, base/size queried over
  the relay (GGTT_START/GGTT_SIZE KLVs), valid only within [wopcm, GUC_GGTT_TOP].
- Ordering nuance from the oracle: the VF query runs during GuC init "when
  ggtt_size = 0" - the CT comes up before the GGTT is initialized, and the GGTT
  is fixed up afterwards (xe_ggtt_shift_nodes). So IntelXe's ctSetup VF branch
  must not depend on a fully initialized GGTT allocator.
- The PF reserves 2 MB at GGTT top for legacy i915 VFs; the VF just stays below.
- The WORKING i915 VF probe (gen12vf_ggtt_probe, our oracle) is simpler than xe's:
  no aperture (gmadr 0, mappable_end 0), GGTT total = roundup_pow2(GUC_GGTT_TOP)
  ("safe guess as native expects the same minimum"), PTE inserts and invalidate
  go through the VF2PF relay (Wa_22018453856). This is the model IntelXe's VF
  GGTT should start from: base 0, full range, relay for PTE writes/flush.

## PTE writes on a VF (IntelXe ggttMap, read 2026-12-18)

IntelXe writes PTEs directly into the GSM window at BAR0 + 0x800000
(ggttPteWrite) using a fixed set of GGTT offsets (IntelXe.h: fwG 0x800000,
adsG 0x900000, ctG 0x1400000, ... all below 16 MB). On a VF the direct PTE
write is the thing the oracle replaces with the VF2PF relay (Wa_22018453856,
ggtt_insert_page_vf_relay_wa + gen12vf_ggtt_invalidate): the PF validates
and applies the update. So the VF branch of ggttMap sends the PTE update as a
relay action and waits on the relay's invalidate, instead of calling
ggttPteWrite. The fixed offsets themselves remain valid: the VF GGTT model is
base 0 over the full GUC_GGTT_TOP range.

## The PTE relay message (i915 oracle: gt/iov/intel_iov_ggtt.c)

intel_iov_ggtt_vf_update_pte sends VF2PF_MMIO_UPDATE_GGTT over the relay:
- offset is the PTE index relative to the VF ggtt_base (offset >> PAGE_SHIFT - base >> PAGE_SHIFT)
- a batch of PTEs with a mode: DUPLICATE (same PTE repeated), REPLICATE (consecutive
  PTEs), or the _LAST variants; max PTEs is larger once the CT is enabled
- the PF validates the range against the VF provisioning, writes the PTEs and
  acknowledges; the VF then runs the invalidate.
So IntelXe's ggttMap VF branch = batch the PTE writes, send UPDATE_GGTT, wait for the
ack, then the normal invalidate. The ABI struct names are in i915_sriov_types.h.

## Safety rules

- Never touch PF-only registers; reads first, one write at a time.
- One boot attempt per change; >= 5 minutes between restarts (real-time sleep);
  a wedge is diagnosed from the previous boot's log, not by retrying.

## Confirmed on the VM (2026-12-18, IntelXe 0.1.18, live through debug.intelxe.vf_relay)

- GuC VF interface: **0.1.26.0** (the GuC accepts the 1.2 proposal and reports 1.26).
- VF/PF ABI: **1.0**, over the MMIO relay and over the CT relay.
- Self-config: **GGTT 0xb393d000 + 0x239fa000 (569 MB)**, **8192 contexts**,
  **36 doorbells**, tile mask 0, GMD ID 0x03118004 (graphics 12.70 rev 4), sched
  groups disabled. KLV 0x8a0a/0x8a0b/0x8a01/0x8a02/0x8a0c fail (optional
  tuning, not provisioned), 0x3003 fails (needs GuC 1.36).
- Runtime fuses (the PF answers all of i915's mtl_early_regs): RPM_CONFIG0
  0x80000014, FUSE4 0x231, MIRROR_FUSE3 0x1, PAVP_FUSE1 0x23800, EU_ENABLE 0xff
  (8 EU), GEOMETRY_DSS 0xf, COMPUTE_DSS 0xf, CTC_MODE 4, HUC_LOAD_INFO 0,
  GSC HECI1 FWSTS5 0xa0003. The VF is a small slice of the GPU.
- GGTT PTE relay accepted by the PF (opcode 0x02, one PTE per message).
- The CT comes up with relayed PTEs and the CT relay handshake round-trips.

## Implementation state (2026-12-18, IntelXe 0.1.18, kernel/IntelXe/xe_vf.cpp)

Implemented, every exchange logged (`intelxe_vf_relay=1..4`):

- L1: GuC MMIO channel (`vfGucMmio`, all four reply dwords), `VF2GUC_VF_RESET`
  (0x5507, 10 timeout retries), `VF2GUC_MATCH_VERSION` (0x5500, asks 1.2,
  falls back to ANY and reports), the VF/PF MMIO relay service (0x5005,
  magic-echo checked) with the 1.0 handshake (i915 `vf_handshake_with_pf_mmio`).
- L2: self-config KLVs - GGTT start/size, contexts, doorbells, begin ids,
  tile mask, exec quantum, preempt timeout, sched priority, GMD ID, sched
  groups, paging engines - each queried and logged on its own; then the GGTT
  plan (the fixed layout against the PF window) and the submission plan
  (context/doorbell ranges).
- L3: runtime registers over `GET_RUNTIME` (opcode 0x10) for GMD_ID, GSMBASE,
  DSMBASE, GUC_STATUS, WOPCM, PCODE_SCRATCH0, cached for later read32.
- L4: CT setup and the xe-style CT relay handshake (0x5103/0x5102) with a
  G2H reader that logs every message. `ggttMap`'s VF branch sends every PTE
  write through the PF relay (`UPDATE_GGTT`, opcode 0x02, VF-relative offset)
  and never writes the MMIO TLB invalidation register.

Not yet implemented (the next layer, in dependency order):

1. The VF start path: let `start()` register the service on a VF, with
   `bringUp()` branching to the VF sequence instead of the PF one. (The service
   is already registered on a VF, without a Metal claim; `bringUp()` branches to
   `vfDeviceInit()`.)
2. Integrated memory (B3): system-memory-only BOs, no BAR2/LMEM, no VRAM
   buddies - sized by DESIGN-lunar-lake.md at 2000-2500 lines; the VF shares it.
   (First piece landed: page tables come from DMA-mapped system slabs when
   BAR2 is not VRAM - `ptPageAlloc`/`vram64` in xe_core.cpp.)
3. Preloaded GuC: skip `loadGuc` entirely (no WOPCM, no firmware upload, no
   ADS); CT + submission init only, SLPC and GUCRC off (oracle `__vf_guc_init`).
4. Forcewake no-ops on a VF (the PF owns the power domains).
5. Submission with the PF's context/doorbell ranges, VF-gated LRC images and
   workarounds, MSI-X interrupts. (MSI-X is wired as bring-up level 5.)
6. The XGDR-equivalent user client against IntelXe (the directive's clean
   relay for sandboxed processes), then IntelVirtualFB on IntelXe.

Bring-up levels of `debug.intelxe.vf_relay` (xe_vf.cpp): 1 GuC MMIO + PF relay,
2 + self-config KLVs, 3 + runtime registers, 4 + CT relay, 5 + MSI-X,
6 + device init (`vfDeviceInit`: GGTT mappings through the relay, system-memory
page tables, golden contexts, interrupts).

## Where we stand (2026-12-18) and what to look at

Working on the VM, confirmed live: the GuC MMIO channel, the VF/PF MMIO relay
(handshake, runtime registers, GGTT PTE updates), the self-config KLVs, the CT
and the CT relay handshake, MSI-X, and system-memory page tables. The VF service
registers in the IORegistry (no Metal claim, no `IntelXeReady`).

The current state: at level 6 the VF executes real GPU work - `recordGolden`
records the render and copy golden contexts ("golden context class 0:
recorded"). The earlier `ETIME` there was the GGTT address model: layout
constants are VF-relative (the relay's OFFSET field is), but addresses
programmed into hardware (context ring start and descriptor, HWS_PGA, seqno
and scratch stores) must be absolute - they now add `gGgttBase`
(= the GGTT start KLV). The next layer is the user-facing submission
(contexts and doorbells from the PF's count, VM_BIND, `up`), then the
XGDR-equivalent relay, then IntelVirtualFB.

How to look:

- `sudo sysctl debug.intelxe.vf_relay=6` re-runs the whole sequence live; the
  value is the level, any level 1..6 can be re-run without a reboot.
- `sysctl -n debug.intelxe.state` is the step report (`say()` output - the
  golden-context stage and error are named there).
- `sudo /sbin/dmesg | grep IntelXe` is the kernel buffer: `LOG()` output only
  (the unified log does not carry post-boot IOLog from this kext).
- `ioreg -l -w0 -r -n IntelXe` shows `IntelXeVfBringup` (the summary line) and
  `IntelXeVfDetected`.
- A changed kext needs `kmutil load -z` + one reboot; `kextunload` works live
  but a changed binary is refused by kernelmanagerd.

## Correction 2026-12-24 - zero PDP reads on a VF prove nothing (review 7.5)

The 2026-12-19 section below inferred from RING_PDP0-3 reading zero while a context was held that the
engine had no page-table root loaded. On a VF those engine registers read as zero through the VF MMIO
gate regardless of the real state (xe_gt_sriov_vf_read32), so the zero samples cannot support that
conclusion. The later PPGTT/context work (Batch A/B, pdp_raw/pdp_mode/ctx_mode/force_restore, the
fixed PPGTT walk/PTE writes, CTB UC/PAT2, Batch B Wa_22016122933) established working PPGTT
submissions (vtencq/glbench/kxtest/vfppgtt all pass; kxtest now exits 0 with the coherent PAT fix).
Keep the section below as historical notes only.

## Update 2026-12-19 - the page-table root never reaches the engine (superseded; see correction above)

The PPGTT question is no longer "is the walk wrong": with a batch held on the
engine (`MI_SEMAPHORE_WAIT` on a misc dword, released by the CPU after 200 ms)
the driver sampled `RING_PDP0-3` 20,913 times over the hold and saw zero every
time, on a boot where the context demonstrably ran (seqno start moved). The
engine executes our context with no page-table root loaded, i.e. in GGTT mode -
which explains every earlier observation (markers read only GGTT content, the
first PPGTT batch CATs, no stores).

Supporting facts:

- The page tables are correct: a full software walk L4..L0 resolves the batch
  VA to the BO's device address with the submitted contents.
- Every documented context convention has been A/B'd with no effect: PDP0 raw
  vs flags, ASID, CONTEXT_CONTROL inhibit/enable, FORCE_RESTORE, addressing
  mode, root level, PAT, AE, golden-initialised LRC, 14-page render LRC.
- The earlier marker instruments were unreliable: the marker and PTBP
  readbacks sat inside the batch's own code, and `MI_STORE_REGISTER_MEM` /
  `MI_STORE_DATA_IMM` to GGTT addresses are dropped by the engine.
- The BCS golden context is flaky (never scheduled on some boots); rapid guest
  reboots wedge the VF's GuC on the host (HOST-AGENT-OPENCORE.md), after which
  no context is scheduled at all and nothing in the guest clears it.

Next experiment on a clean host: `ctx_restore=1` + the held sampler. Nonzero
PDP -> the restore-inhibit bit was the cause; still zero -> the PDP is dropped
by the GuC restore path or VF-side gating, and the comparison should move to
the GuC's restored context state and the context-registration KLVs.
`logs/report-2026-12-19-ppgtt-state.md` has the full list.
