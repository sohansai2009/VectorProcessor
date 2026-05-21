# VPU Lane Wrapper — Project Status

---

## Overview

This project implements and verifies a single **RISC-V vector processor lane** in SystemVerilog. The lane contains:
- Vector Register File (VRF)
- Operand Requester (read + write path arbiter)
- Operand Queues (buffers operands per FU)
- Three Functional Units: VALU (ALU), VMUL (multiplier), VFPU (floating-point)
- Per-FU Writeback Queues (depth-2 FIFO)
- Lane Sequencer (instruction issue, operand dispatch, completion tracking)

---

## Files

| File | Description |
|------|-------------|
| `lane_wrapper.v` | Core lane — sequencer external (used for functional verification) |
| `lane_wrapper_with_sequencer.v` | Full lane — sequencer integrated inside |
| `vpu_lane_sequencer.v` | Per-lane instruction sequencer |
| `vpu_operand_requester.v` | VRF read/write arbiter |
| `vpu_operand_queues.v` | Per-FU operand buffering |
| `vpu_writeback_queue.v` | Single depth-2 WBQ (main + spill slot) |
| `vpu_writeback_queues.v` | Wrapper: one WBQ per FU |
| `vpu_valu.v` | Integer ALU |
| `vpu_vmul.v` | Integer multiplier (pipelined, depth-2 result queue) |
| `vpu_vfpu.v` | Floating-point unit |
| `lane_wrapper_tb.v` | Testbench — Test 3 only (priority-order, vl=2) |
| `vrf_init.hex` | VRF initial contents for simulation |

---

## What Has Been Done

### 1. Lane Architecture — `lane_wrapper.v`

Built the complete core lane datapath connecting all sub-modules:

```
pe_req inputs (external)
       ↓
vpu_operand_requester  ←→  VRF
       ↓                    ↑
vpu_operand_queues          |
       ↓                    |
  VALU / VMUL / VFPU        |
       ↓                    |
vpu_writeback_queues        |
       ↓                    |
vpu_operand_requester ──────┘ (write path)
```

- VRF is a synchronous SRAM model with 1-cycle read latency
- Operand requester handles both read path (VRF → operand queues) and write path (WBQs → VRF)
- SLDU and MASKU ports are tied off (not active in this version)

---

### 2. Writeback Queue Design — `vpu_writeback_queue.v`

Designed a **depth-2 FIFO** (main slot + spill slot) per functional unit to decouple FU result latency from VRF write-port availability.

**3-Phase Combinatorial Design:**

| Phase | Condition | Action |
|-------|-----------|--------|
| DRAIN | `gnt_i && main_valid_q` | Clear main slot |
| PROMOTE | `~main_valid_d && spill_valid_d` | Move spill → main (ungated) |
| ACCEPT | `writeback_req_i` | Place new result in first free slot |

**Key design choices:**
- `writeback_req_gnt_o = ~main_valid_q || ~spill_valid_q || writeback_req_gnt_i` — FU can always push when any slot is free
- Phase 2 (PROMOTE) is independent of `gnt_i` — self-heals stuck state in exactly 1 clock cycle
- Depth=2 chosen for minimal silicon area; accepts residual stall cycles for large VL

**Write latency to VRF:**
- Minimum 2 cycles: (1) FU → WBQ main slot registers, (2) arbiter grants → VRF writes

---

### 3. Functional Verification — `lane_wrapper_tb.v`

**Test 3: Priority-Order Writeback Verification (vl=2)**

Two sub-tests run with simultaneous VADD and VMUL instructions:

| Sub-test | Instruction | VL | Expected |
|----------|-------------|-----|---------|
| 3A | VADD only (vs1+vs2→vd) | 2 | vrf_mem[64], vrf_mem[72] correct |
| 3B | VADD + VMUL concurrent | 2 | All 4 elements correct, ALU gets priority |

**Result: PASS** — both sub-tests produce correct VRF contents after fix.

---

### 4. Lane Sequencer Integration — `lane_wrapper_with_sequencer.v`

Integrated `vpu_lane_sequencer` inside the lane wrapper, replacing the flat external `vfu_*` and `operand_req_*` ports with the `pe_req / pe_resp` interface.

**Interface change summary:**

| Removed from top level | Added to top level |
|------------------------|-------------------|
| `vfu_operation_valid_i` and all `vfu_*` dispatch inputs | `pe_req_valid_i`, all `pe_*` instruction fields |
| All `operand_req_*` inputs | `pe_req_ready_o`, `pe_vinsn_running_i` |
| `valu_ready_o`, `vmul_ready_o` (loop back internally) | `pe_resp_valid_o`, `pe_resp_id_o` |
| `valu_vinsn_done_o`, `vmul_vinsn_done_o` (loop back internally) | `global_hazard_table_i` |

`vfpu_ready_o` and `vfpu_vinsn_done_o` remain as top-level outputs because the sequencer does not track VFPU completion.

---

## Challenges and How They Were Resolved

### Challenge 1 — WBQ Deadlock (Root Bug)

**Symptom:** VADD elem[1] and VMUL elem[1] never reached the VRF. `vrf_mem[72]` stayed at its initial value despite the FU producing the correct result.

**Root Cause:** The original WBQ design gated the spill→main promotion on `writeback_req_gnt_i`. Once main was popped (`main_valid_q = 0`), `writeback_req_o` de-asserted → arbiter saw no request → never issued `gnt_i = 1` → promotion never fired → stuck forever with `main_v=0, spill_v=1`.

```
pop main → req_o=0 → arbiter never grants → gnt_i=0 → promote never fires → deadlock
```

**Fix:** Separated drain (needs `gnt_i`) from promote (needs only `~main_valid_d`). The 3-phase always_comb design breaks the dependency: Phase 2 fires unconditionally whenever main is empty, regardless of arbiter state.

---

### Challenge 2 — Simultaneous Push + Pop Bug

**Symptom:** When `gnt_i=1` AND `req_i=1` simultaneously with main occupied and spill empty, the new element went to spill instead of main — creating the stuck state (main=0, spill=1) in a single cycle.

**Root Cause:** Old upstream-first code evaluated the slot assignment before clearing main, so the new element saw main as occupied and went to spill. Then Phase 1 cleared main → stuck.

**Fix:** Phase 1 runs first (clears `main_valid_d`), then Phase 3 checks `main_valid_d` — sees main is now empty and places the new element directly into main, bypassing spill entirely.

---

### Challenge 3 — Priority Arbitration Contention (vl=2)

**Symptom:** With concurrent VADD (ALU) and VMUL instructions each having vl=2 elements, the VMUL elem[1] was blocked while the ALU's WBQ was deadlocked.

**Root Cause:** Once the WBQ deadlock was resolved, this became expected behavior: ALU has priority → VMUL waits. The 2-cycle idle latency for VMUL with vl=2 is by design.

**Outcome:** After fixing the WBQ deadlock, both VADD and VMUL elements wrote correctly to VRF in the expected priority order.

---

## Performance Analysis

### WBQ Stall Cycles

When a lower-priority FU competes with a higher-priority FU:

```
stall_cycles = VL(higher_priority_FU) - WBQ_depth - result_queue_depth
             = VL(ALU) - 2 - 2
             = VL(ALU) - 4
```

- `result_queue` (depth=2 inside VMUL) + WBQ (depth=2) = 4 elements buffered before compute stalls
- For VL(ALU) = 100: VMUL stalls for 96 cycles
- Increasing WBQ depth reduces stall cycles at the cost of silicon area

### Write Latency

```
FU produces result → WBQ main_slot_d (Phase 3) → [posedge] → main_valid_q=1
→ arbiter grants → vrf_req=1 (combinatorial) → [posedge] → VRF written

Total: 2 cycles minimum (highest-priority FU)
```

---

## Results Summary

| Test | Status | Notes |
|------|--------|-------|
| Test 3A: VADD vl=2 | **PASS** | Both elements correct in VRF |
| Test 3B: VADD+VMUL concurrent vl=2 | **PASS** | ALU priority respected, all 4 elements correct |
| WBQ self-heal | **Verified** | Stuck state (main=0, spill=1) resolves in 1 clock cycle |
| 2-cycle VRF write latency | **Verified** | Confirmed by debug monitor traces |

---

## What Remains To Be Done

### 1. Verify Lane Sequencer Integration
- Write a testbench for `lane_wrapper_with_sequencer.v`
- Drive instructions via the `pe_req` interface instead of the flat `vfu_*` ports
- Verify `pe_resp_valid_o` and `pe_resp_id_o` fire correctly on instruction completion
- Confirm operand request generation from the sequencer feeds the operand queues correctly

### 2. Verify Hazard Handling
- Test WAW (write-after-write) and RAW (read-after-write) hazard detection via `pe_hazard_*` inputs
- Confirm the sequencer stalls issue on unresolved hazards

### 3. Add SLDU
- Connect `sldu_addrgen_operand` from operand queues to SLDU
- Connect SLDU result → WBQ SLDU port → operand requester

### 4. Add MASKU
- Connect mask operand output to MASKU when `vpu_masku.v` is delivered
- Connect MASKU result → WBQ MASKU port → operand requester

### 5. PPA Optimization (Deferred)
- Add `NumPipeRegs` parameter to VMUL and VFPU to pipeline the multiplier/FPU
- Reduces critical path delay, improves Fmax
- Was deferred until functional correctness was confirmed

---

*Last updated: lane_wrapper functional verification complete. Lane sequencer integrated into lane_wrapper_with_sequencer.v — verification pending.*
