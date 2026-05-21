# vpu_operand_requester — Operand Requester

## Overview

`vpu_operand_requester` is the sole traffic controller for the Vector Register File (VRF). It manages two completely independent paths:

- **Read path** — receives operand fetch requests from the Lane Sequencer, arbitrates the single VRF read port across 4 queues, checks WAW hazards, and dispatches metadata commands to the operand queue stage.
- **Write path** — receives writeback results from 6 functional units (ALU, VFPU, MASKU), priority-muxes them onto the single VRF write port, and issues grants back to the winning FU.

No other module touches the VRF directly — all reads and writes flow through this module.

---

## Design Hierarchy

```
vpu_operand_requester
│
├── READ PATH
│   ├── Round-Robin Arbiter          — selects one of 4 requesting queues per cycle
│   │   ├── req_doubled              — doubled request vector eliminates wrap logic
│   │   ├── req_rotated              — window starting at read_rr_pointer
│   │   └── selected_queue_index     — rotated winner mapped back to real queue index
│   │
│   ├── WAW Hazard Check             — blocks issue if destination register in-flight
│   │   └── waw_hazard_detected = |(global_hazard_table_i & operand_req_hazard_selected)
│   │
│   ├── VRF Address Generation       — vrf_addr = VS_reg << 3 (byte address)
│   │
│   └── Opqueue Command Dispatch     — forwards target_fu, eew, vl, conv to opqueue
│       └── operand_issued_o[q]      — pulses when VRF read is issued for queue q
│
└── WRITE PATH
    ├── Priority Mux                 — ALU > MFPU > VFPU > MASKU > SLDU > LDU
    ├── VRF Write Mux                — selects addr/data/be from winning FU
    ├── Grant Signals                — one-cycle pulse back to winning FU
    └── Final Grant (delayed)        — one-cycle delayed grant for MASKU/SLDU/LDU
```

---

## Read Path — Detailed Flow

### Step 1: Lane Sequencer sends request (Cycle N)

The lane sequencer asserts `operand_request_valid_i[q]` for each queue it needs filled, along with the full command (which register to read, target FU, eew, vl, etc.).

### Step 2: Round-Robin Arbitration

Only one queue is served per cycle (single VRF read port). The arbiter uses a rotation-based approach:

```verilog
// Double the request vector to avoid wrap-around logic
wire [2*NrOperandQueues-1:0] req_doubled = {operand_request_valid_i,
                                             operand_request_valid_i};
// Extract window starting at current rr_pointer
wire [NrOperandQueues-1:0] req_rotated = req_doubled[read_rr_pointer +: NrOperandQueues];

// Priority-encode the rotated window (bit 0 = highest priority)
wire [2:0] rotated_sel = req_rotated[0] ? 3'd0 : req_rotated[1] ? 3'd1 : ...

// Translate back to real queue index
wire [2:0] selected_queue_index = (rotated_sel + read_rr_pointer) % NrOperandQueues;
```

After each served request, `read_rr_pointer <= (selected_queue_index + 1) % NrOperandQueues` — ensuring no queue is starved.

**Example:**
```
rr_pointer=2, requests=4'b1010  (Q1 and Q3 valid)
req_rotated = 4'b1010  (window from bit 2)
rotated_sel = 1  (first set bit in rotated view)
selected = (1+2) % 4 = 3  → Q3 served
next rr_pointer = 0
```

### Step 3: WAW Hazard Check

Before issuing, the requester checks whether the instruction's destination register is already in-flight:

```verilog
wire waw_hazard_detected = |(global_hazard_table_i & operand_req_hazard_selected);
wire operand_can_issue = operand_any_request && !waw_hazard_detected;
```

If a hazard is detected, `operand_can_issue=0` — the VRF read is suppressed and `operand_request_ready_o` is deasserted, stalling the lane sequencer.

### Step 4: VRF Read + Opqueue Command Dispatch

When `operand_can_issue=1` and the target opqueue is ready:

| Signal | Value |
|--------|-------|
| `vrf_req_o` | 1 |
| `vrf_wen_o` | 0 (READ) |
| `vrf_addr_o` | `VS_reg << 3` (byte address) |
| `operand_issued_o[q]` | 1 (pulses for selected queue) |
| `opqueue_cmd_target_fu_o` | forwarded to opqueue |
| `opqueue_cmd_valid_o[q]` | 1 |

The opqueue then registers the cmd and waits for VRF data to arrive on cycle N+1.

---

## Write Path — Detailed Flow

### Priority Mux

All 6 FUs can simultaneously assert `result_req`. The requester picks the highest-priority one:

```
Priority:  ALU(0) > MFPU(1) > VFPU(2) > MASKU(3) > SLDU(4) > LDU(5)
```

Only one FU gets the VRF write port per cycle. The others must wait and re-assert their request next cycle.

### VRF Write Mux

The winning FU's `result_addr`, `result_wdata`, `result_be` are driven to the VRF:

```verilog
vrf_req_o   = write_valid
vrf_wen_o   = 1
vrf_addr_o  = winning_fu_addr
vrf_wdata_o = winning_fu_data
vrf_be_o    = winning_fu_be
```

### Grant Signals

The winning FU receives `result_gnt_o=1` in the same cycle. All other FUs receive `result_gnt_o=0` and must hold their request.

### Final Grant (delayed by 1 cycle)

MASKU, SLDU, and LDU receive an additional `result_final_gnt_o` signal, which is the grant delayed by one cycle. This allows these units to track when the VRF write has actually completed (not just when the bus was allocated).

---

## Read vs Write Conflict

Both paths share the same VRF address/data bus. The output mux resolves this:

```verilog
assign vrf_addr_o = vrf_write_en ? vrf_write_addr : vrf_read_addr;
```

**Write takes priority over read.** If a writeback arrives simultaneously with a read request, the write wins and the read is deferred to the next cycle.

---

## Interface Summary

### Read Path

| Port | Direction | Description |
|------|-----------|-------------|
| `operand_request_valid_i[4]` | in | Lane sequencer requests, one per queue |
| `operand_request_ready_o[4]` | out | Requester can serve this queue (no hazard, opqueue ready) |
| `operand_req_vs_i[4×5]` | in | Source register number per queue |
| `operand_req_target_fu_i[4×3]` | in | Target FU per queue (from lane sequencer) |
| `operand_req_hazard_i[4×16]` | in | Hazard mask per queue |
| `global_hazard_table_i[16]` | in | In-flight instruction register mask |
| `operand_issued_o[4]` | out | VRF read issued for queue q this cycle |
| `operand_queue_ready_i[4]` | in | Opqueue has space (from operand queue stage) |
| `opqueue_cmd_target_fu_o[4×3]` | out | target_fu forwarded to opqueue |
| `opqueue_cmd_elem_count_o` | out | vl forwarded to opqueue |

### Write Path

| Port | Direction | Description |
|------|-----------|-------------|
| `alu_result_req_i` | in | ALU has a result to write back |
| `alu_result_addr_i[8]` | in | VRF write address |
| `alu_result_wdata_i[64]` | in | Result data |
| `alu_result_be_i[8]` | in | Byte enable |
| `alu_result_gnt_o` | out | ALU grant (VRF write port allocated this cycle) |
| *(same pattern for MFPU, VFPU, MASKU, SLDU, LDU)* | | |
| `masku_result_final_gnt_o` | out | Delayed grant (1 cycle after bus allocation) |

### VRF Interface

| Port | Direction | Description |
|------|-----------|-------------|
| `vrf_req_o` | out | VRF access request (read or write) |
| `vrf_addr_o[8]` | out | Address (read: VS<<3, write: FU result addr) |
| `vrf_wen_o` | out | 1=write, 0=read |
| `vrf_wdata_o[64]` | out | Write data (from winning FU) |
| `vrf_be_o[8]` | out | Byte enable for write |

---

## Verification

Testbench: `vpu_operand_requester_tb.v`

### Tests (11 total)

| Test | Path | What is verified |
|------|------|-----------------|
| T1 | Read | Single Q0 request → `vrf_addr = VS<<3`, correct `target_fu`/`vl` forwarded |
| T2 | Read | Q0+Q1 simultaneous → Q0 served cycle 1, Q1 served cycle 2 (rr advances) |
| T3 | Read | WAW hazard set → request stalled; cleared immediately when hazard removed |
| T4 | Read | Opqueue `ready=0` → `operand_issued_o=0`, `request_ready_o=0` stalls sequencer |
| T5 | Read | All 4 queues simultaneous → all served within 4 cycles |
| T6 | Write | ALU writeback → `vrf_wen_o=1`, correct addr/data, `alu_result_gnt_o=1` |
| T7 | Write | MFPU writeback → correct addr/data, `mfpu_result_gnt_o=1` |
| T8 | Write | VFPU writeback → correct addr/data, `vfpu_result_gnt_o=1` |
| T9 | Write | ALU+MFPU simultaneous → ALU wins cycle 1, MFPU gets cycle 2 |
| T10 | Write | All 6 FUs simultaneous → granted one per cycle in strict priority order |
| T11 | Flush | `lsu_ex_flush_i` forwarded combinatorially to `lsu_ex_flush_o` |
