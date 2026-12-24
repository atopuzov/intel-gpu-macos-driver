#!/bin/bash
# vf-matrix.sh: one clean VF test matrix per boot. The VF's GuC scheduling degrades after several hung contexts in
# one boot, so the order matters: the most informative test runs first, on the freshest device. Knobs are live
# (AGENTS.md, live-first development); this script only sets them and runs the user-space tests.
#   sudo ./vf-matrix.sh          (root: it writes debug.intelxe sysctls)
set -u
REPO=$(cd "$(dirname "$0")/../../.." && pwd)
OUT=/private/tmp/opencode
LOG=$(cd "$REPO/.." && pwd)/logs/vf-matrix-$(date +%H%M%S).log
mkdir -p "$OUT"
exec > >(tee -a "$LOG") 2>&1
echo "boot: $(sysctl -n kern.boottime)"
echo "kext: $(kmutil showloaded --list-only 2>/dev/null | grep 'IntelXe (')"
cat_err() { sysctl -n debug.intelxe.stats 2>/dev/null | tr ';' '\n' | grep -oE 'CAT errors [0-9]+' | head -1; }
say() { echo; echo "== $*"; }
set_k() { sysctl -w "$@" >/dev/null 2>&1 || echo "   (sysctl failed: $*)"; }
# A hung context can block vfppgtt in the kernel for good; cap every test run so the matrix always moves on.
run_t() {
	local cap=${RUN_CAP:-120} p w rc
	"$@" & p=$!
	( sleep $cap; kill -9 $p 2>/dev/null && echo "   (killed after ${cap}s: hung)" ) & w=$!
	wait $p; rc=$?
	kill $w 2>/dev/null; wait $w 2>/dev/null
	return $rc
}

# tools (rebuilt every boot: /private/tmp does not survive)
clang -arch x86_64 -O1 -I "$REPO/kernel/IntelXe/uapi" -o "$OUT/vfppgtt" "$REPO/user/tests/kernel/vfppgtt.c" -framework IOKit -framework CoreFoundation || exit 1
clang -arch x86_64 -O1 -I "$REPO/kernel/IntelXe/uapi" -o "$OUT/kxtest-bin" "$REPO/user/tests/kernel/kxtest.c" -framework IOKit -framework CoreFoundation || exit 1

# 0. bring the VF up with the held PPGTT batch (vf_ggtt_batch=2): its context is held on the engine by a
#    semaphore poll while the driver samples RING_PDP0-3 for 200 ms - the decisive datum (nonzero during the
#    hold = the page-table root IS loaded and the walk/tables are wrong; all zero = the engine runs the
#    context without a root). It runs BEFORE the golden loop, so the BCS scheduling flake does not hide it.
say "baseline: VF bring-up with the held PPGTT batch"
set_k debug.intelxe.vf_ggtt_batch=2
set_k debug.intelxe.vf_relay=0
set_k debug.intelxe.vf_relay=6
sleep 1
say "held PPGTT sample (decisive)"
sysctl -n debug.intelxe.state | grep -aE 'PDP sampled|PPGTT batch in the kernel VM|PTBP' | head -4
sysctl -n debug.intelxe.state | tail -8
if ! sysctl -n debug.intelxe.state | grep -q 'device up'; then echo "   device not up: the matrix stops (power cycle needed)"; exit 0; fi

# 1. the golden-initialised context: i915's user contexts start from the golden LRC (restore enabled), the closest
#    reproduction of the working driver's context. The render golden must exist (the baseline recorded it).
say "test 1: default_lrc=1 (a render context from the golden image)"
set_k debug.intelxe.default_lrc=1
out=$(run_t "$OUT/vfppgtt" 0x100000 2>&1 | tail -1); echo "$out"
if echo "$out" | grep -q 'PPGTT IS HONORED'; then echo "   FIX: the golden-initialised context"; exit 0; fi
set_k debug.intelxe.default_lrc=0

# 1b. PDP registers as ENTRIES with the addressing mode i915 uses for that model.
say "test 1b: pdp_mode=1 ctx_mode=1"
set_k debug.intelxe.pdp_mode=1 debug.intelxe.ctx_mode=1
out=$(run_t "$OUT/vfppgtt" 0x100000 2>&1 | tail -1); echo "$out"
if echo "$out" | grep -q 'PPGTT IS HONORED'; then echo "   FIX: PDP entries"; exit 0; fi
set_k debug.intelxe.pdp_mode=0 debug.intelxe.ctx_mode=3

# 2. FORCE_RESTORE: i915 hands the GuC lrc_descriptor(ce) | CTX_DESC_FORCE_RESTORE on EVERY submission (lrc_update_regs),
#    which makes the engine restore the context (the PDP included) whatever CONTEXT_CONTROL says. We never set it.
say "test 2: force_restore=1"
set_k debug.intelxe.force_restore=1
out=$(run_t "$OUT/vfppgtt" 2>&1 | tail -1); echo "$out"
if echo "$out" | grep -q 'PPGTT IS HONORED'; then echo "   FIX: FORCE_RESTORE"; exit 0; fi

# 2. the full i915 convention: FORCE_RESTORE + the 4-level PML4 root + the raw PDP0 address.
say "test 2: force_restore=1 pt_root_level=3 pdp_raw=1"
set_k debug.intelxe.pt_root_level=3 debug.intelxe.pdp_raw=1
out=$(run_t "$OUT/vfppgtt" 2>&1 | tail -1); echo "$out"
if echo "$out" | grep -q 'PPGTT IS HONORED'; then echo "   FIX: the i915 context convention"; exit 0; fi

# 3. plus the context restore enabled (the earlier hang test).
say "test 3: + ctx_restore=1"
set_k debug.intelxe.ctx_restore=1
out=$(run_t "$OUT/vfppgtt" 2>&1 | tail -1); echo "$out"
if echo "$out" | grep -q 'PPGTT IS HONORED'; then echo "   FIX: FORCE_RESTORE with restore enabled"; exit 0; fi
set_k debug.intelxe.force_restore=1 debug.intelxe.pt_root_level=0 debug.intelxe.pdp_raw=1 debug.intelxe.ctx_restore=0 debug.intelxe.pdp_mode=0 debug.intelxe.ctx_mode=3

# 4. the identity-GGTT instruction: with batch_ggtt every batch start is GGTT; at 0xb4e3e000 the GGTT maps the misc
#    page, so a clean completion (no CAT, no stores) proves the instruction mode is honored - the lever the
#    identity design needs.
say "test 4: batch_ggtt=1 at the GGTT-window VA"
set_k debug.intelxe.batch_ggtt=1
run_t "$OUT/vfppgtt" 0xb4e3e000 | tail -1
set_k debug.intelxe.batch_ggtt=0

# 5. the control matrix with everything at its default (a bypassed PPGTT completes through the GGTT content).
say "test 5: defaults (control)"
run_t "$OUT/vfppgtt" | tail -1

echo
echo "done; log: $LOG"
echo "stats: $(sysctl -n debug.intelxe.stats | tr ';' '\n' | grep -iE 'CAT errors' | head -1)"
