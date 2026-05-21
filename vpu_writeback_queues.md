# vpu_writeback_queues — Writeback Queue Stage

## Overview

`vpu_writeback_queues` is a wrapper that instantiates one `vpu_writeback_queue` (depth-2 FIFO) per functional unit. It sits between the FUs and the operand requester, decoupling each FU's result output from VRF write-port availability.

The key idea: a FU should never stall waiting for the VRF port to be free. The writeback queue absorbs the result immediately (as long as it has space) and holds it until the operand requester's arbiter grants the VRF write port.

---

## Design Hierarchy

```
vpu_writeback_queues
├── WBQ0: ALU   (ID_W=4)  — depth-2 FIFO
├── WBQ1: MFPU  (ID_W=4)  — depth-2 FIFO
├── WBQ2: VFPU  (ID_W=4)  — depth-2 FIFO
├── WBQ3: MASKU (ID_W=5)  — depth-2 FIFO
├── WBQ4: SLDU  (ID_W=5)  — depth-2 FIFO
└── WBQ5: LDU   (ID_W=4)  — depth-2 FIFO
```

Each queue is an instance of `vpu_writeback_queue` with two independently addressable slots:
- **Main slot** — output-facing; always driven to the operand requester
- **Spill slot** — overflow; invisible to the arbiter until main empties

---

## Single Queue Internal Structure

```
FU side                                        Arbiter side
────────                                       ────────────
result_req_i ──►┌──────────────────────────┐
result_id_i  ──►│  main_slot  (output port)│──► wb_req_o
result_addr_i──►│  spill_slot (overflow)   │──► wb_id_o
result_wdata ──►│                          │──► wb_addr_o
result_be_i  ──►│                          │──► wb_wdata_o
                │                          │──► wb_be_o
result_gnt_o ◄──│  (queue has space)       │◄── wb_gnt_i
                └──────────────────────────┘
```

---

## Main Slot vs Spill Slot

| | Main Slot | Spill Slot |
|---|-----------|------------|
| Visible to arbiter? | Yes — `wb_req_o = main_valid_q` | No — waits silently |
| Written to VRF when? | When arbiter asserts `wb_gnt_i=1` | Never directly — promotes to main first |
| Promotes when? | — | When main is popped (granted) |

### Entry flow

```
FU result arrives → main empty?
    YES → stored in main directly → wb_req_o=1 → arbiter can see it
    NO  → spill empty?
          YES → stored in spill → waits silently
          NO  → gnt_o=0 → FU must stall

Arbiter grants → main popped → VRF written
               → spill (if valid) promotes to main → wb_req_o=1 again
```

---

## Interaction with the Operand Requester

The operand requester is the **only module with direct VRF access**. All 6 queues simultaneously drive their `wb_req_o` to it. The requester runs a fixed-priority arbiter:

```
Priority:  ALU(0) > MFPU(1) > VFPU(2) > MASKU(3) > SLDU(4) > LDU(5)
```

Only one queue is granted per cycle. The winning queue receives `wb_gnt_i=1` and pops its main slot. All others keep asserting `wb_req_o=1` — their entries are held safely in the FIFO.

### Blocking Example

```
State:  ALU queue  = main=A1, spill=A2  (both full) → req=1
        VFPU queue = main=V1            (one full)  → req=1

Cycle N:   ALU wins → A1 written to VRF, A2 promotes to main
           VFPU: still waiting

Cycle N+1: ALU wins → A2 written to VRF, ALU queue empty → req=0
           VFPU: still waiting

Cycle N+2: VFPU wins (only requester) → V1 written to VRF ✓
```

**Rule:** A lower-priority FU is blocked for exactly as many cycles as the higher-priority FU has entries across both slots.

| Higher-priority FU state | Cycles lower FU is blocked |
|--------------------------|---------------------------|
| main only (1 entry) | 1 cycle |
| main + spill (2 entries) | 2 cycles |
| empty | 0 cycles |

---

## FU Perspective — What the FU Knows and Doesn't Know

The FU only observes one signal — `result_gnt_o` from its writeback queue:

| Signal | Meaning |
|--------|---------|
| `result_gnt_o=1` | Result safely stored in queue — FU can move on |
| `result_gnt_o=0` | Queue full (both slots occupied) — FU must hold request |

The FU **never knows**:
- Whether its result is in main or spill
- How many cycles until the VRF is written
- What other FUs are competing for the write port

This isolation is intentional — it keeps the FU's control logic simple and prevents it from being stalled by VRF contention.

---

## Grant Signal Path

```
FU → WBQ (result_gnt_o)   — "your result is buffered, you can proceed"
WBQ → Requester (wb_req_o) — "I have a pending result, please grant VRF access"
Requester → WBQ (wb_gnt_i) — "VRF port granted, pop your entry"
Requester → VRF            — drives addr/data/be/wen
```

These are two independent handshakes:
1. **FU ↔ Queue** — decouples FU from VRF timing
2. **Queue ↔ Requester** — decouples queue drain from FU production rate

---

## Interface Summary

Per FU (shown for ALU; same pattern for all 6):

| Port | Direction | Description |
|------|-----------|-------------|
| `alu_result_req_i` | in | ALU has a result to write |
| `alu_result_id_i[4]` | in | Instruction op_id |
| `alu_result_addr_i[8]` | in | VRF byte address |
| `alu_result_wdata_i[64]` | in | Result data |
| `alu_result_be_i[8]` | in | Byte enable |
| `alu_result_gnt_o` | out | Queue accepted result (not full) |
| `alu_wb_req_o` | out | To requester: pending result waiting |
| `alu_wb_addr_o[8]` | out | To requester: address |
| `alu_wb_wdata_o[64]` | out | To requester: data |
| `alu_wb_gnt_i` | in | From requester: VRF port granted |

MASKU and SLDU use `ID_W=5` (5-bit instruction IDs); all others use `ID_W=4`.
