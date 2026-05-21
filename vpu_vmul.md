# vpu_vmul — Vector Integer Multiply Unit

## Overview

`vpu_vmul` is the Vector Integer Multiply Unit of the RISC-V Vector Processor. It executes integer vector multiply and multiply-accumulate (MAC) instructions element-by-element across 8 parallel lanes, using the same three-phase pipelined execution model as `vpu_valu`. The key difference from the ALU is support for **3-operand instructions** (VMACC, VNMSAC, VMADD, VNMSUB) which require an accumulator operand (vd) in addition to vs1 and vs2.

---

## Design Hierarchy

```
vpu_vmul
├── Instruction Queue (vinsn_queue)     — depth-4 FIFO, holds in-flight instructions
│   ├── accept_pnt                      — write pointer (new instruction slot)
│   ├── issue_pnt                       — read pointer for MUL execution
│   └── commit_pnt                      — read pointer for VRF writeback
│
├── MUL Lanes (gen_mul_lanes)           — 8 combinatorial lanes, compute in parallel
│   ├── Element extraction (SEW-aware)  — 8/16/32/64-bit element slicing per lane
│   └── 3-operand handling              — elem_acc extracted from operand2 when use_3op=1
│
├── Result Queue (result_queue)         — depth-2 FIFO between Issue and Commit
│   ├── result_queue_write_pnt          — written by Issue phase
│   └── result_queue_read_pnt           — read by Commit phase
│
└── Three-Phase Control (always_comb)
    ├── Phase 1: ACCEPT                 — capture instruction + all 3 operands into queue
    ├── Phase 2: ISSUE                  — MUL executes, pushes result into result_queue
    └── Phase 3: COMMIT                 — drain result_queue to VRF (req/gnt handshake)
```

---

## Three-Phase Execution Model

### Phase 1 — Accept
- Fires when `vfu_operation_valid_i = 1` and the instruction queue is not full.
- All instruction state (op_code, vl, sew, vd, vm, mask, operand0, operand1, operand2) captured into `vinsn_queue[accept_pnt]`.
- `use_3op` flag captured to indicate whether operand2 (accumulator) is valid.
- `accept_pnt` advances; `issue_cnt` and `commit_cnt` increment.

### Phase 2 — Issue
- Fires when `issue_cnt > 0` and the result queue is not full.
- All 8 MUL lanes compute simultaneously from the instruction at `issue_pnt`.
- `issue_elem_cnt` selects which lane's result is written into `result_queue` this cycle.
- When `issue_elem_cnt == vl - 1`, `issue_pnt` advances and `issue_cnt` decrements.

### Phase 3 — Commit
- Fires when the result queue has a valid entry and `vmul_result_gnt_i = 1`.
- One result committed per cycle. When the entry with `is_last = 1` commits, `vinsn_done` pulses on the corresponding `op_id` and `commit_pnt` advances.

### Pipeline Overlap
Identical to `vpu_valu` — Issue and Commit run on different instructions simultaneously.

```
Cycle:      1       2       3       4       5
Instr N:   ISSUE   COMMIT  —       —       —
Instr N+1: ACCEPT  ISSUE   COMMIT  —       —
Instr N+2: —       ACCEPT  ISSUE   COMMIT  —
```

---

## Key Difference from vpu_valu: 3-Operand Instructions

The MUL unit supports MAC-type instructions that need a third operand (accumulator from vd):

| Class | Instructions | Operand usage |
|-------|-------------|---------------|
| 2-operand | VMUL, VMULH, VSMUL | operand0 × operand1 |
| 3-operand | VMACC, VNMSAC | acc + (op0 × op1), acc − (op0 × op1) |
| 3-operand | VMADD, VNMSUB | op0 + (op1 × acc), op0 − (op1 × acc) |

`vmul_operand_i` is 3×64-bit wide (vs. 2×64-bit for the ALU). `vmul_operand_ready_o` is 3-bit. For 2-operand instructions, `vmul_operand_valid_i = 3'b011`; for 3-operand, `3'b111`.

---

## Key Internal Structures

| Structure | Type | Depth | Purpose |
|-----------|------|-------|---------|
| `vinsn_queue` | `vinsn_t` struct | 4 | Holds in-flight instructions across all three phases |
| `result_queue` | `result_t` struct | 2 | Decouples Issue from Commit |
| `issue_elem_cnt` | counter | — | Tracks which element of the current instruction is being issued |
| `vinsn_done` | pulse register | NrVInsn bits | One-cycle pulse per op_id when instruction fully commits |

**`vinsn_t` fields:** `op_id`, `op_code`, `vl`, `sew`, `vd`, `vm`, `mask`, `operand0`, `operand1`, `operand2`, `use_3op`

**`result_t` fields:** `id` (op_id), `addr` (VRF write address), `wdata` (result), `be` (byte enable), `is_last`

---

## Supported Operations

| Opcode | Operation | Operands |
|--------|-----------|---------|
| VMUL   | `a × b` (low half) | 2 |
| VMULH  | `(a × b) >> SEW` (high half) | 2 |
| VMACC  | `acc + (a × b)` | 3 |
| VNMSAC | `acc − (a × b)` | 3 |
| VMADD  | `a + (b × acc)` | 3 |
| VNMSUB | `a − (b × acc)` | 3 |
| VSMUL  | `a × b` (simplified fixed-point) | 2 |

---

## Interface Summary

| Port | Direction | Description |
|------|-----------|-------------|
| `vfu_operation_valid_i` | in | New instruction available from dispatcher |
| `vmul_ready_o` | out | Queue not full; ready to accept new instruction |
| `vmul_operand_i[3×64]` | in | Three source operands packed (op0, op1, op2/acc) |
| `vmul_operand_ready_o[3]` | out | Per-operand ready (all tied to queue-not-full) |
| `vmul_result_req_o` | out | Result available for VRF writeback |
| `vmul_result_gnt_i` | in | VRF accepts the result this cycle |
| `vmul_result_id_o` | out | op_id of the result being committed |
| `vmul_vinsn_done_o[16]` | out | One-cycle pulse per op_id when instruction completes |
| `mask_i / mask_valid_i` | in | Runtime mask (applied as byte-enable gating) |

---

## Verification

Testbench: `vpu_vmul_tb.v`

### Strategy
Pipeline overlap tests only — sequential correctness was already validated on `vpu_valu` (identical control structure). Multiple instructions issued back-to-back into different slots; results matched back to their slot via `vmul_result_id_o`.

### Pipeline Overlap Tests (4 groups, 9 total checks)

| Group | Instructions | Expected |
|-------|-------------|----------|
| P1 | VMUL slot0 (5×3) \|\| VMUL slot1 (7×6) | 15, 42 |
| P2 | VMACC slot0 (10+(4×5)=30) \|\| VNMSAC slot1 (20−(3×4)=8) | 30, 8 |
| P3 | VMADD slot0 (2+(3×4)=14) \|\| VNMSUB slot1 (10−(2×3)=4) | 14, 4 |
| P4 | VMUL slot0 (8×9=72) \|\| VMULH slot1 (high(100×200)=0) \|\| VSMUL slot2 (6×7=42) | 72, 0, 42 |

### What Was Verified
- Correct results for all 7 operations including 3-operand MAC variants
- `vmul_result_id_o` correctly identifies which instruction each result belongs to
- Pipeline overlap: 2 and 3 back-to-back instructions issue and commit concurrently
- `vmul_ready_o` correctly gates when the instruction queue is full
- 3-operand operand packing/unpacking: `use_3op` flag correctly routes operand2 as accumulator
