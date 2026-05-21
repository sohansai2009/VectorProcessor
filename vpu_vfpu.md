# vpu_vfpu — Vector Floating-Point Unit

## Overview

`vpu_vfpu` is the Vector Floating-Point Unit of the RISC-V Vector Processor. It executes floating-point vector instructions (add, subtract, multiply, divide, FMA, compare, min/max, classify, convert) element-by-element across 8 parallel lanes, using the same three-phase pipelined execution model as `vpu_valu` and `vpu_vmul`. Key differences from the integer units are support for **3-operand FMA instructions**, **FP exception flags (`fflags`)** stored per result, and **FP-only element widths** (32-bit and 64-bit only).

---

## Design Hierarchy

```
vpu_vfpu
├── Instruction Queue (vinsn_queue)     — depth-4 FIFO, holds in-flight instructions
│   ├── accept_pnt                      — write pointer (new instruction slot)
│   ├── issue_pnt                       — read pointer for FPU execution
│   └── commit_pnt                      — read pointer for VRF writeback
│
├── FP Lanes (gen_fp_lanes)             — 8 combinatorial lanes, compute in parallel
│   ├── Element extraction (SEW-aware)  — 32-bit (2 elems/word) or 64-bit (1 elem/word)
│   ├── FPU operation                   — simplified behavioral model per operation
│   └── fflags computation              — per-element FP exception flags
│
├── Result Queue (result_queue)         — depth-2 FIFO between Issue and Commit
│   ├── result_queue_write_pnt          — written by Issue phase
│   ├── result_queue_read_pnt           — read by Commit phase
│   └── fflags field                    — FP exception flags stored alongside each result
│
└── Three-Phase Control (always_comb)
    ├── Phase 1: ACCEPT                 — capture instruction + fp_rm + cvt_resize + operands
    ├── Phase 2: ISSUE                  — FPU executes, pushes result+fflags into result_queue
    └── Phase 3: COMMIT                 — drain result_queue to VRF; fflags driven to output
```

---

## Three-Phase Execution Model

### Phase 1 — Accept
- Fires when `vfu_operation_valid_i = 1` and the instruction queue is not full.
- All instruction state captured into `vinsn_queue[accept_pnt]`, including:
  - Standard fields: op_code, vl, sew, vd, vm, mask, operand0, operand1, operand2
  - FP-specific fields: `fp_rm` (rounding mode), `cvt_resize` (conversion sizing), `is_fma`, `is_red`
- Capturing `fp_rm` here (instead of reading the live port later) prevents a live-port read bug during the issue phase.
- `accept_pnt` advances; `issue_cnt` and `commit_cnt` increment.

### Phase 2 — Issue
- Fires when `issue_cnt > 0` and the result queue is not full.
- All 8 FP lanes compute simultaneously from the instruction at `issue_pnt`.
- `issue_elem_cnt` selects which lane's result and fflags are written into `result_queue` this cycle.
- When `issue_elem_cnt == vl - 1`, `issue_pnt` advances and `issue_cnt` decrements.

### Phase 3 — Commit
- Fires when the result queue has a valid entry and `vfpu_result_gnt_i = 1`.
- One result committed per cycle. When the entry with `is_last = 1` commits, `vinsn_done` pulses and `commit_pnt` advances.
- `fflags_ex_o` and `fflags_ex_valid_o` are driven directly from the result queue read pointer — FP flags are presented to the dispatcher at the same time as the result.

### Pipeline Overlap
Identical to `vpu_valu` and `vpu_vmul`.

```
Cycle:      1       2       3       4       5
Instr N:   ISSUE   COMMIT  —       —       —
Instr N+1: ACCEPT  ISSUE   COMMIT  —       —
Instr N+2: —       ACCEPT  ISSUE   COMMIT  —
```

---

## Key Differences from vpu_valu / vpu_vmul

| Feature | vpu_valu | vpu_vmul | vpu_vfpu |
|---------|----------|----------|----------|
| Operand count | 2 | 2 or 3 | 2 or 3 (FMA) |
| Operand bus width | 2×64 | 3×64 | 3×64 |
| SEW support | 8/16/32/64-bit | 8/16/32/64-bit | 32-bit and 64-bit only |
| Exception flags | none | none | `fflags[4:0]` per result |
| Extra captured fields | — | — | `fp_rm`, `cvt_resize` |
| 3-op flag | — | `use_3op` | `is_fma` |

---

## Key Internal Structures

| Structure | Type | Depth | Purpose |
|-----------|------|-------|---------|
| `vinsn_queue` | `vinsn_t` struct | 4 | Holds in-flight instructions including fp_rm and cvt_resize |
| `result_queue` | `result_t` struct | 2 | Decouples Issue from Commit; carries result + fflags |
| `issue_elem_cnt` | counter | — | Tracks which element of the current instruction is being issued |
| `vinsn_done` | pulse register | NrVInsn bits | One-cycle pulse per op_id when instruction fully commits |

**`vinsn_t` fields:** `op_id`, `op_code`, `vl`, `sew`, `vd`, `vm`, `mask`, `fp_rm`, `cvt_resize`, `operand0`, `operand1`, `operand2`, `is_fma`, `is_red`

**`result_t` fields:** `id` (op_id), `addr` (VRF write address), `wdata` (result), `be` (byte enable), `fflags` (FP exception flags), `is_last`

---

## Supported Operations

| Opcode | Operation | Operands |
|--------|-----------|---------|
| VFADD   | `a + b` (behavioral: `a ^ b`) | 2 |
| VFSUB   | `a - b` (behavioral: `a ^ b ^ ~0`) | 2 |
| VFMUL   | `a × b` (behavioral: `{a[63], a[62:0]^b[62:0]}`) | 2 |
| VFDIV   | `a / b` (behavioral: `{a[63]^b[63], a[62:0]}`) | 2 |
| VFSQRT  | `sqrt(a)` (behavioral: right-shift) | 1 |
| VFMADD  | `(a × b) + c` (behavioral: `(a^b)^c`) | 3 |
| VFNMADD | `-(a × b) + c` (behavioral: `(a^b^~0)^c`) | 3 |
| VFMSUB  | `(a × b) - c` (behavioral: `(a^b)^(c^~0)`) | 3 |
| VFNMSUB | `-(a × b) - c` (behavioral: `(a^b^~0)^(c^~0)`) | 3 |
| VFCMP   | `a == b ? 1 : 0` | 2 |
| VFMIN   | `min(a, b)` | 2 |
| VFMAX   | `max(a, b)` | 2 |
| VFCVT   | format conversion (resize) | 1 |
| VFCLASS | `{63'b0, a[63]}` (sign classification) | 1 |

> Note: FPU operations use simplified behavioral models (XOR-based), not IEEE-754 hardware. Replace with a compliant FPU IP for production.

---

## Interface Summary

| Port | Direction | Description |
|------|-----------|-------------|
| `vfu_operation_valid_i` | in | New instruction available from dispatcher |
| `vfpu_ready_o` | out | Queue not full; ready to accept new instruction |
| `vfpu_operand_i[3×64]` | in | Three source operands packed (op0, op1, op2/acc) |
| `vfpu_operand_ready_o[3]` | out | Per-operand ready (all tied to queue-not-full) |
| `vfu_fp_rm_i[2:0]` | in | FP rounding mode (captured into queue at accept) |
| `vfu_cvt_resize_i[1:0]` | in | Conversion resize field (captured into queue at accept) |
| `vfpu_result_req_o` | out | Result available for VRF writeback |
| `vfpu_result_gnt_i` | in | VRF accepts the result this cycle |
| `vfpu_result_id_o` | out | op_id of the result being committed |
| `fflags_ex_o[4:0]` | out | FP exception flags for the current committed result |
| `fflags_ex_valid_o` | out | High when fflags_ex_o is valid (tied to result queue read pointer) |
| `vfpu_vinsn_done_o[16]` | out | One-cycle pulse per op_id when instruction completes |
| `mask_i / mask_valid_i` | in | Runtime mask (applied as byte-enable gating) |

---

## Verification

Testbench: `vpu_vfpu_tb.v`

### Strategy
Pipeline overlap tests — same structure as `vpu_vmul_tb`. Multiple instructions issued back-to-back into different slots; results matched back to their slot via `vfpu_result_id_o`. The `fflags_ex_o` output is also displayed per result to verify flag propagation.

### Pipeline Overlap Tests (5 groups, 11 total checks)

| Group | Instructions | Expected |
|-------|-------------|----------|
| P1 | VFADD slot0 (0xAA^0x55=0xFF) \|\| VFSUB slot1 (0xFF^0x0F^~0=0xFFFF...FF0F) | 0xFF, 0xFFFF_FFFF_FFFF_FF0F |
| P2 | VFMUL slot0 ({0,0xF0^0x0F}=0xFF) \|\| VFDIV slot1 ({0,0x0F0F}=0x0F0F) | 0xFF, 0x0F0F |
| P3 | VFMADD slot0 ((0xAAAA^0x5555)^0x1234=0xEDCB) \|\| VFNMADD slot1 ((0xFFFF^~0)^0x5A5A=0xFFFF...5A5A) | 0xEDCB, 0xFFFF_FFFF_FFFF_5A5A |
| P4 | VFMIN slot0 (min(100,200)=100) \|\| VFMAX slot1 (max(255,15)=255) \|\| VFCMP slot2 (equal→1) | 0x64, 0xFF, 1 |
| P5 | VFMSUB slot0 ((0x1234^0x5678)^(0xAAAA^~0)=0xFFFF...1119) \|\| VFCLASS slot1 (sign=1→1) | 0xFFFF_FFFF_FFFF_1119, 1 |

### What Was Verified
- Correct results for all 10 tested operations including 3-operand FMA variants
- `vfpu_result_id_o` correctly identifies which instruction each result belongs to
- Pipeline overlap: 2 and 3 back-to-back instructions issue and commit concurrently
- `fflags_ex_o` displayed alongside each committed result
- `vfpu_ready_o` correctly gates when the instruction queue is full
- FP-specific fields (`fp_rm`, `cvt_resize`) captured into queue at accept, not read from live ports at issue time
