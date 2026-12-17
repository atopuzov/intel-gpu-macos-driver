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

## Milestone B order (proposed)

B1. VF self-config read-back: map BAR0, read the VF config values (GGTT
    range, LMEM size, CTXs, DBs) and log them - no MMIO writes.
B2. Integrated memory path for the VF: GSM-only memory setup, skipping
    VRAM/BAR2 (the platform's "integrated memory path" gap).
B3. GuC VF relay: bootstrap the ABI against the preloaded GuC.
B4. Interrupts (MSI-X) and the first GGTT write through the mailbox.
B5. Hand the initialized VF to NMXAccel/NMXAGDC (IntelVirtualFB panel).

## Safety rules

- Never touch PF-only registers; reads first, one write at a time.
- One boot attempt per change; >= 5 minutes between restarts (real-time sleep);
  a wedge is diagnosed from the previous boot's log, not by retrying.
