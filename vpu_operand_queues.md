# vpu_operand_queues — Operand Queue Stage

## Overview

`vpu_operand_queues` is the operand buffering and routing stage of the RISC-V Vector Processor. It sits between the Vector Register File (VRF) and the Execution Block (ALU, MFPU, VFPU, STU, SLDU, MASKU). Its job is to:

1. **Buffer** register data read from the VRF into per-operand FIFOs
2. **Tag** each entry with the instruction metadata (target FU, eew, vl, conversion type)
3. **Convert** operand width (sign-extend, zero-extend, narrow) as needed
4. **Route** buffered operands to the correct FU only when that FU is ready to accept them

---

## Design Hierarchy

```
vpu_operand_queues
├── 4 Independent FIFOs (gen_fifo_logic)
│   ├── Q0: VS2  → ALU[0], MFPU[0], VFPU[0], MASK[0]
│   ├── Q1: VS1  → ALU[1], MFPU[1], VFPU[1]
│   ├── Q2: VD   → MFPU[2], VFPU[2]           (accumulator for FMA)
│   └── Q3: MISC → STU, SLDU, MASK[1]
│
├── CMD Pipeline Registers (1-cycle VRF latency alignment)
│   └── Registered: operand_issued, target_fu, eew, vl, conv, ntr_red, is_reduct
│
├── Data Conversion Logic (gen_conv_logic)
│   ├── CONV_NONE   — pass through
│   ├── CONV_ZEXT   — zero-extend (widening: 8→16, 16→32, 32→64)
│   ├── CONV_SEXT   — sign-extend (widening)
│   └── CONV_NARROW — slice lower bits (narrowing)
│
├── Output Routing (Section 5)
│   └── target_fu field gates valid signal per FU — data bus is broadcast,
│       only one FU sees valid=1 at any time
│
└── Dequeue Gating (Section 6)
    └── FIFO pops only when target FU valid AND FU operand_ready_i
```

---

## Interaction with Other Modules

### 1. Operand Requester → Operand Queue (Read Setup, Cycle N)

The Operand Requester tells the operand queue two things in the same cycle:

| Signal | Description |
|--------|-------------|
| `operand_issued_i[q]` | "I have just sent a VRF read for queue q" |
| `opqueue_cmd_target_fu_i` | Which FU should receive this operand |
| `opqueue_cmd_eew_i` | Element width (for conversion) |
| `opqueue_cmd_elem_count_i` | Vector length (vl) |
| `opqueue_cmd_conv_i` | Conversion type (ZEXT / SEXT / NARROW / NONE) |
| `opqueue_cmd_is_reduct_i` | Reduction flag (neutral element insertion) |

These signals arrive on **cycle N** alongside the VRF address being driven. They are immediately **registered** into pipeline registers (`cmd_target_fu_q`, `cmd_eew_q`, etc.) so they are still valid on cycle N+1 when the VRF data arrives.

```
Cycle N:   operand_issued_i=1, cmd fields valid  →  registered into *_q
           VRF address asserted                  →  VRF starts 1-cycle read
Cycle N+1: operand_issued_q=1, cmd_*_q valid
           vrf_valid=1, vrf_data = register data →  enqueue fires ✓
```

**Why register?** Without the pipeline register, by cycle N+1 the requester may have moved on to the next instruction's cmd fields. The registered version holds the correct metadata until the VRF data is ready.

### 2. VRF → Operand Queue (Data, Cycle N+1)

The VRF has 1-cycle read latency (production silicon model). On cycle N+1:
- `operand_i[q*ELEM_W +: ELEM_W]` — actual register data for queue q
- `operand_valid_i[q]` — data is valid this cycle

The enqueue condition:
```verilog
wire enqueue = operand_issued_q && !fifo_full[q] && vrf_valid;
```

All three must be true simultaneously. When enqueue fires, both the VRF data and the registered metadata are written together into the FIFO slot — the entry is always complete and consistent.

### 3. Operand Queue → Execution Block (Downstream)

Each FIFO's head entry is continuously driven to all FU output ports. The `target_fu` field in each entry gates the `valid` signal:

```verilog
wire alu_valid_0 = fifo_valid[fifo_rdptr[0]][0] &&
                   (fifo_q[0][fifo_rdptr[0]].target_fu == TARGET_FU_ALU);
```

The data bus (`alu_operand_o`, `mfpu_operand_o`, etc.) is **broadcast** — all FUs see the same data. But only the FU whose tag matches sees `valid=1`. All others see `valid=0` and ignore the data.

---

## The Dequeue Gate: Why `operand_ready_i` is Critical

The dequeue signal determines when a FIFO entry is popped. It is gated by **both** the opqueue valid AND the FU's `operand_ready_i`:

```verilog
wire alu_dequeue = alu_operand_valid_o[0] && alu_operand_ready_i[0] &&
                   alu_operand_valid_o[1] && alu_operand_ready_i[1];
```

### Where does `operand_ready_i` come from?

It comes **directly from the FU** — not from the operand requester. Each FU drives its ready signal based on whether its instruction queue has space:

```
ALU: valu_ready_o  ──────────────────► alu_operand_ready_i  [Opqueue]
VFPU: vfpu_ready_o ──────────────────► vfpu_operand_ready_i [Opqueue]
```

### Why is this gate necessary?

**Scenario without the gate:**

```
Cycle N:   Q0 has data for ALU. ALU instruction queue is FULL.
           Without gate: enqueue=0 condition on empty is false → FIFO pops anyway
           ALU receives operand but has no slot to store it → operand is LOST
```

**Scenario with the gate:**

```
Cycle N:   Q0 has data for ALU. ALU full → alu_operand_ready_i=0
           dequeue=0 → FIFO does NOT pop → data held safely in FIFO head

Cycle N+1: ALU commits a result → instruction queue has space → alu_ready_o=1
           dequeue=1 → FIFO pops → ALU receives operand correctly ✓
```

The gate essentially implements a **valid/ready handshake**: the opqueue asserts valid, the FU asserts ready, and the transfer (dequeue) only happens when both are true simultaneously.

### Multi-operand atomicity (MFPU/VFPU)

For 3-operand FUs, **all three queues** must have valid data AND the FU must be ready before any queue dequeues:

```verilog
wire vfpu_dequeue = vfpu_operand_valid_o[0] && vfpu_operand_ready_i[0] &&
                    vfpu_operand_valid_o[1] && vfpu_operand_ready_i[1] &&
                    vfpu_operand_valid_o[2] && vfpu_operand_ready_i[2];
```

This ensures the FU always receives a **complete, consistent operand set** (vs2, vs1, vd) for the same instruction in the same cycle. If Q0 is ready but Q2 is still waiting on the VRF, no queue pops — they all wait together.

---

## FIFO Entry Structure (`operand_fifo_entry_t`)

| Field | Width | Description |
|-------|-------|-------------|
| `data` | 64-bit | Register element value from VRF |
| `cmd_id` | 4-bit | Instruction op_id |
| `eew` | 3-bit | Element width encoding |
| `elem_count` | LOG_VL | Vector length |
| `conv` | 2-bit | Conversion type (NONE/ZEXT/SEXT/NARROW) |
| `ntr_red` | 2-bit | Neutral element for reductions |
| `is_reduct` | 1-bit | Reduction instruction flag |
| `target_fu` | 3-bit | Destination FU (ALU/MFPU/VFPU/STU/SLDU/MASK) |
| `first_beat` | 1-bit | First element of a reduction (insert neutral element) |

---

## Queue-to-FU Routing Table

| Queue | Operand Source | Can serve |
|-------|---------------|-----------|
| Q0 | VS2 | ALU[0], MFPU[0], VFPU[0], MASK[0] |
| Q1 | VS1 | ALU[1], MFPU[1], VFPU[1] |
| Q2 | VD (accumulator) | MFPU[2], VFPU[2] |
| Q3 | MISC (mask/store) | STU, SLDU, MASK[1] |

Routing is purely tag-based: the `target_fu` field in each entry determines which FU's valid line is asserted. The physical data bus is shared.

---

## Interface Summary

| Port | Direction | Description |
|------|-----------|-------------|
| `operand_i[4×64]` | in | VRF read data, one 64-bit word per queue |
| `operand_valid_i[4]` | in | VRF data valid per queue (cycle N+1) |
| `operand_issued_i[4]` | in | Requester issued a VRF read for queue q (cycle N) |
| `operand_queue_ready_o[4]` | out | FIFO not full; requester can issue next read |
| `opqueue_cmd_*` | in | Metadata from requester (target_fu, eew, vl, conv...) |
| `alu_operand_o[2×64]` | out | ALU operands (vs2, vs1) |
| `alu_operand_valid_o[2]` | out | ALU operand valid (gated by target_fu tag) |
| `alu_operand_ready_i[2]` | in | ALU ready to accept (from ALU, not requester) |
| `mfpu/vfpu_operand_*` | out/in | Same pattern, 3 operands |
| `stu/sldu/mask_operand_*` | out/in | Same pattern, 1-2 operands |
| `lsu_ex_flush_i` | in | Kill all in-flight FIFO entries |

---

## Verification

Testbench: `vpu_operand_queues_tb.v`

### Tests (8 total)

| Test | Scenario | Verifies |
|------|----------|---------|
| T1 | Q0+Q1 tagged ALU → `alu_operand_o` valid; all other FU valid=0 | Correct routing by target_fu tag |
| T2 | ALU operand with `alu_operand_ready_i=0` for 3 cycles, then release | Dequeue stalls until FU ready; no data loss |
| T3 | Q0/Q1/Q2 tagged MFPU → 3-operand output | MFPU routing and 3-operand atomic dequeue |
| T4 | Q0/Q1/Q2 tagged VFPU → 3-operand output | VFPU routing |
| T5 | Q3 tagged STU → `stu_operand_o` | STU/MISC queue routing |
| T6 | Q3 tagged SLDU → `sldu_addrgen_operand_o` + target_fu tag forwarded | SLDU routing with tag passthrough |
| T7 | Q0+Q3 tagged MASK → `mask_operand_o` | Mask unit 2-operand routing |
| T8 | ALU entry then VFPU entry sequentially in Q0 | FIFO order preserved; no cross-contamination |

### Key Properties Verified
- Only one FU sees `valid=1` at any time for a given queue entry
- Dequeue does not fire when `operand_ready_i=0` (backpressure held correctly)
- Multi-operand FUs wait until all queues have valid data before dequeuing
- FIFO order is preserved across consecutive instructions
- `lsu_ex_flush_i` clears all valid bits without corrupting pointers
