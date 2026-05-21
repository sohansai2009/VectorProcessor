# vpu_valu — Vector Integer ALU

## Overview

`vpu_valu` is the Vector Integer Arithmetic and Logic Unit (ALU) of the RISC-V Vector Processor. It executes integer vector instructions (VADD, VSUB, VAND, VOR, VXOR, shift, min, max) element-by-element across 8 parallel lanes, using a three-phase pipelined execution model.

---

## Design Hierarchy

```
vpu_valu
├── Instruction Queue (vinsn_queue)     — depth-4 FIFO, holds in-flight instructions
│   ├── accept_pnt                      — write pointer (new instruction slot)
│   ├── issue_pnt                       — read pointer for ALU execution
│   └── commit_pnt                      — read pointer for VRF writeback
│
├── ALU Lanes (gen_alu_lanes)           — 8 combinatorial lanes, compute in parallel
│   └── Element extraction (SEW-aware)  — 8/16/32/64-bit element slicing per lane
│
├── Result Queue (result_queue)         — depth-2 FIFO between Issue and Commit
│   ├── result_queue_write_pnt          — written by Issue phase
│   └── result_queue_read_pnt           — read by Commit phase
│
└── Three-Phase Control (always_comb)
    ├── Phase 1: ACCEPT                 — capture instruction + operands into queue
    ├── Phase 2: ISSUE                  — ALU executes, pushes result into result_queue
    └── Phase 3: COMMIT                 — drain result_queue to VRF (req/gnt handshake)
```

---

## Three-Phase Execution Model

### Phase 1 — Accept
- Fires when `vfu_operation_valid_i = 1` and the instruction queue is not full.
- The entire instruction state (op_code, vl, sew, vd, vm, mask, operand0, operand1) is captured into `vinsn_queue[accept_pnt]` in a single cycle.
- All downstream phases read exclusively from the queue — no live port reads after this point.
- `accept_pnt` advances; `issue_cnt` and `commit_cnt` increment.

### Phase 2 — Issue
- Fires when `issue_cnt > 0` and the result queue is not full.
- The 8-lane ALU computes results for all lanes simultaneously from the instruction at `issue_pnt`.
- `issue_elem_cnt` selects which lane's result is pushed into `result_queue` this cycle.
- When `issue_elem_cnt == vl - 1` (last element), `issue_pnt` advances and `issue_cnt` decrements.

### Phase 3 — Commit
- Fires when the result queue has a valid entry and `valu_result_gnt_i = 1` (VRF grants the write).
- One result is committed per cycle. When the entry marked `is_last` commits, `vinsn_done` pulses on the corresponding `op_id` bit and `commit_pnt` advances.

### Pipeline Overlap
Issue and Commit operate on **different instructions simultaneously**. Once Instruction N finishes its issue phase (all elements in result_queue), Instruction N+1 immediately begins issuing. N's results are still draining to VRF while N+1 executes — this is pipelined execution, not parallel.

```
Cycle:      1       2       3       4       5
Instr N:   ISSUE   COMMIT  —       —       —
Instr N+1: ACCEPT  ISSUE   COMMIT  —       —
Instr N+2: —       ACCEPT  ISSUE   COMMIT  —
```

---

## Key Internal Structures

| Structure | Type | Depth | Purpose |
|-----------|------|-------|---------|
| `vinsn_queue` | `vinsn_t` struct | 4 | Holds in-flight instructions across all three phases |
| `result_queue` | `result_t` struct | 2 | Decouples Issue from Commit; carries computed results |
| `issue_elem_cnt` | counter | — | Tracks which element of current instruction is being issued |
| `vinsn_done` | pulse register | NrVInsn bits | One-cycle pulse per op_id when instruction fully commits |

**`vinsn_t` fields:** `op_id`, `op_code`, `vl`, `sew`, `vd`, `vm`, `mask`, `operand0`, `operand1`, `is_red`, `is_slide`

**`result_t` fields:** `id` (op_id), `addr` (VRF write address), `wdata` (result), `be` (byte enable), `is_last`

---

## Supported Operations

| Opcode | Operation |
|--------|-----------|
| VADD | `a + b` |
| VSUB | `a - b` |
| VAND | `a & b` |
| VOR  | `a \| b` |
| VXOR | `a ^ b` |
| VSLL | `a << b` |
| VSRL | `a >> b` (logical) |
| VSRA | `a >>> b` (arithmetic) |
| VMIN | `min(a, b)` signed |
| VMAX | `max(a, b)` signed |

---

## Interface Summary

| Port | Direction | Description |
|------|-----------|-------------|
| `vfu_operation_valid_i` | in | New instruction available from dispatcher |
| `valu_ready_o` | out | Queue not full; ready to accept new instruction |
| `valu_operand_i[2×64]` | in | Two source operands (VS2, VS1) packed |
| `valu_operand_ready_o[2]` | out | Per-operand ready (both tied to queue-not-full) |
| `valu_result_req_o` | out | Result available for VRF writeback |
| `valu_result_gnt_i` | in | VRF accepts the result this cycle |
| `valu_result_id_o` | out | op_id of the result being committed |
| `valu_vinsn_done_o[16]` | out | One-cycle pulse per op_id when instruction completes |
| `mask_i / mask_valid_i` | in | Runtime mask (applied as byte-enable gating) |

---

## Verification

Testbench: `vpu_valu_tb.v`

### Strategy
Two-phase verification: sequential correctness first, then pipeline overlap.

### Phase 1 — Sequential Tests (15 tests)
Each test issues one instruction, waits for the result, and compares against a known expected value. Tests cover all 10 supported operations plus edge cases.

| # | Operation | Operands | Expected |
|---|-----------|----------|----------|
| 1 | VADD | 5 + 3 | 8 |
| 2 | VSUB | 10 - 4 | 6 |
| 3 | VAND | 0xFF & 0x0F | 0x0F |
| 4 | VOR  | 0xF0 \| 0x0F | 0xFF |
| 5 | VXOR | 0xFF ^ 0xAA | 0x55 |
| 6 | VSLL | 1 << 3 | 8 |
| 7 | VSRL | 16 >> 2 | 4 |
| 8 | VSRA | -8 >>> 2 | -2 |
| 9 | VMIN | min(5, 10) | 5 |
| 10 | VMAX | max(5, 10) | 10 |
| 11 | VADD | 0 + 0 | 0 |
| 12 | VSUB | 5 - 5 | 0 |
| 13 | VADD | max_int + 1 | overflow |
| 14 | VMIN | min(-1, 0) | -1 |
| 15 | VSRA | -16 >>> 2 | -4 |

### Phase 2 — Pipeline Overlap Tests (4 groups, additional checks)
Multiple instructions issued back-to-back into different slots. Results collected in arrival order and matched back to their slot via `valu_result_id_o`.

| Group | Instructions |
|-------|-------------|
| P1 | VADD slot0 (5+3=8) \|\| VSUB slot1 (20-7=13) |
| P2 | VOR  slot0 (0xF0\|0x0F=0xFF) \|\| VAND slot1 (0xFF&0x0F=0x0F) |
| P3 | VSLL slot0 (1<<3=8) \|\| VSRA slot1 (-16>>>2=-4) |
| P4 | VADD slot0 \|\| VXOR slot1 \|\| VMAX slot2 (3 back-to-back) |

### What Was Verified
- Correct arithmetic result for all 10 operations
- `valu_result_id_o` correctly identifies which instruction each result belongs to
- Pipeline overlap: issue and commit overlap for different instructions simultaneously
- `valu_ready_o` correctly gates when the instruction queue is full
