// =============================================================================
// VPU_VMUL.v
// Module: vpu_vmul
//
// NOTE: This module is for a SINGLE LANE only.
//       Each lane in the system gets its own instance of vpu_vmul.
//       All data ports (operand_i, result_wdata_o) are sized for one
//       element (ELEM_W bits), not the full vector.
//
// What this module does:
//   Handles vector multiply and multiply-accumulate instructions:
//   VMUL, VMULH, VMACC, VNMSAC, VMADD, VNMSUB, VSMUL
//
//   It takes up to 3 operands per element:
//     operand0 = VS2  (first source)
//     operand1 = VS1  (second source, or scalar)
//     operand2 = VD   (accumulator, only for MAC instructions like VMACC)
//   The 3 operands are NOT why it takes multiple cycles.
//   The multiply itself is combinatorial (done in the same clock cycle).
//   The multiple cycles come from the pipeline stages described below.
//
// Cycle-by-cycle operation (example: VMUL, vl=1 element):
//
//   Cycle 1 — ACCEPT:
//     The instruction arrives (vfu_operation_valid_i=1).
//     Operands and instruction info are saved into an internal queue slot.
//     Nothing is computed yet.
//
//   Cycle 2 — ISSUE:
//     The multiply is done combinatorially (elem_a * elem_b).
//     The result is placed into the result_queue (a small 2-entry FIFO).
//     vmul_result_req_o goes HIGH in the next cycle.
//
//   Cycle 3 — COMMIT starts:
//     vmul_result_req_o=1, the writeback queue (WBQ) sees the result.
//     When WBQ asserts vmul_result_gnt_i, the result moves into the
//     WBQ main slot.
//
//   Cycle 4 — WBQ → operand_requester:
//     The operand_requester sees wb_req from the WBQ and drives the
//     VRF write signals (vrf_req=1, vrf_wen=1, vrf_addr, vrf_wdata).
//
//   Cycle 5 — VRF:
//     VRF latches the result on the rising edge. Done.
//
//   For vl=N elements, the ISSUE phase runs for N cycles (one element
//   per cycle). COMMIT overlaps with the next instruction's ISSUE phase.
//
// =============================================================================

`timescale 1ns/1ps

module vpu_vmul #(
  parameter NrLanes      = 8,
  parameter NrVInsn      = 16,
  parameter ELEM_W       = 64,
  parameter LOG_VL       = 6,
  parameter REG_W        = 5,
  parameter ADDR_W       = 12
)(
  // Clock / Reset
  input  wire                           clk_i,
  input  wire                           rst_ni,

  // Lane ID
  input  wire [2:0]                     lane_id_i,

  // VFU Operation Dispatch
  input  wire                           vfu_operation_valid_i,
  input  wire [3:0]                     vfu_op_id_i,
  input  wire [7:0]                     vfu_op_i,
  input  wire                           vfu_vm_i,
  input  wire                           vfu_use_vs1_i,
  input  wire                           vfu_use_vs2_i,
  input  wire                           vfu_use_vd_op_i,
  input  wire [ELEM_W-1:0]              vfu_scalar_op_i,
  input  wire                           vfu_use_scalar_op_i,
  input  wire [REG_W-1:0]               vfu_vd_i,
  input  wire                           vfu_use_vd_i,
  input  wire                           vfu_swap_vs2_vd_op_i,
  input  wire [1:0]                     vfu_cvt_resize_i,
  input  wire [LOG_VL-1:0]              vfu_vl_i,
  input  wire [LOG_VL-1:0]              vfu_vstart_i,
  input  wire [8:0]                     vfu_vtype_i,

  // Issue readiness / completion
  output wire                           vmul_ready_o,
  output wire [NrVInsn-1:0]             vmul_vinsn_done_o,

  // Operands Input (up to 3 per lane)
  input  wire [3*ELEM_W-1:0]            vmul_operand_i,
  input  wire [2:0]                     vmul_operand_valid_i,
  output wire [2:0]                     vmul_operand_ready_o,

  // Result Writeback
  output wire                           vmul_result_req_o,
  output wire [3:0]                     vmul_result_id_o,
  output wire [ADDR_W-1:0]              vmul_result_addr_o,
  output wire [ELEM_W-1:0]              vmul_result_wdata_o,
  output wire [ELEM_W/8-1:0]            vmul_result_be_o,
  input  wire                           vmul_result_gnt_i,

  // Runtime Mask Input
  input  wire [ELEM_W/8-1:0]            mask_i,
  input  wire                           mask_valid_i,
  output wire                           mask_ready_o
);

  // =========================================================================
  // 1. OPERATION DECODE
  // =========================================================================
  localparam OP_VMUL   = 8'h00;  // vs1 × vs2
  localparam OP_VMULH  = 8'h01;  // (vs1 × vs2) >> SEW  (high half)
  localparam OP_VMACC  = 8'h02;  // vd  + (vs1 × vs2)
  localparam OP_VNMSAC = 8'h03;  // vd  - (vs1 × vs2)
  localparam OP_VMADD  = 8'h04;  // vs1 + (vs2 × vd)
  localparam OP_VNMSUB = 8'h05;  // vs1 - (vs2 × vd)
  localparam OP_VSMUL  = 8'h06;  // Fixed-point multiply (simplified)

  // 3-operand instructions need an accumulator (vd)
  wire is_3op = (vfu_op_i == OP_VMACC)  || (vfu_op_i == OP_VNMSAC) ||
                (vfu_op_i == OP_VMADD)  || (vfu_op_i == OP_VNMSUB);

  // =========================================================================
  // 2. INSTRUCTION QUEUE
  //
  //   Depth-4 FIFO. Three independent pointers:
  //     accept_pnt : where the next incoming instruction is written
  //     issue_pnt  : instruction currently executing in the MUL unit
  //     commit_pnt : instruction whose results are being written to VRF
  //
  //   issue_cnt  = instructions accepted but not yet fully issued
  //   commit_cnt = total in-flight instructions (queue full when == depth)
  // =========================================================================
  localparam VInsnQueueDepth = 4;
  localparam IDX_W           = $clog2(VInsnQueueDepth);  // 2

  typedef struct packed {
    logic [3:0]          op_id;
    logic [7:0]          op_code;
    logic [LOG_VL-1:0]   vl;
    logic [1:0]          sew;        // 00=8b 01=16b 10=32b 11=64b
    logic [REG_W-1:0]    vd;
    logic                vm;
    logic [ELEM_W/8-1:0] mask;       // captured at accept; all-1s if unmasked
    logic [ELEM_W-1:0]   operand0;   // vs1 (or vs2 for VMADD/VNMSUB)
    logic [ELEM_W-1:0]   operand1;   // vs2 (or vd  for VMADD/VNMSUB)
    logic [ELEM_W-1:0]   operand2;   // vd accumulator (3-op only)
    logic                use_3op;    // 1 = 3-operand instruction
  } vinsn_t;

  vinsn_t [VInsnQueueDepth-1:0] vinsn_queue_d, vinsn_queue_q;

  logic [IDX_W-1:0] accept_pnt_d, accept_pnt_q;
  logic [IDX_W-1:0] issue_pnt_d,  issue_pnt_q;
  logic [IDX_W-1:0] commit_pnt_d, commit_pnt_q;

  logic [IDX_W:0] issue_cnt_d,  issue_cnt_q;
  logic [IDX_W:0] commit_cnt_d, commit_cnt_q;

  wire vinsn_queue_full = (commit_cnt_q == VInsnQueueDepth[IDX_W:0]);

  assign vmul_ready_o         = !vinsn_queue_full;
  assign vmul_operand_ready_o = !vinsn_queue_full ? 3'b111 : 3'b000;
  assign mask_ready_o         = !vinsn_queue_full;

  // Element counter within the current issue instruction
  logic [LOG_VL-1:0] issue_elem_cnt_d, issue_elem_cnt_q;

  // =========================================================================
  // 3. RESULT QUEUE (depth-2 between Issue and Commit)
  // =========================================================================
  localparam ResultQueueDepth = 2;

  typedef struct packed {
    logic [3:0]          id;
    logic [ADDR_W-1:0]   addr;
    logic [ELEM_W-1:0]   wdata;
    logic [ELEM_W/8-1:0] be;
    logic                is_last;
  } result_t;

  result_t [ResultQueueDepth-1:0] result_queue_d, result_queue_q;
  logic [ResultQueueDepth-1:0]    result_queue_valid_d, result_queue_valid_q;
  logic                           result_queue_write_pnt_d, result_queue_write_pnt_q;
  logic                           result_queue_read_pnt_d,  result_queue_read_pnt_q;
  logic [1:0]                     result_queue_cnt_d, result_queue_cnt_q;

  wire result_queue_full = (result_queue_cnt_q == 2'(ResultQueueDepth));

  // =========================================================================
  // 4. INSTRUCTION DONE TRACKING
  // =========================================================================
  logic [NrVInsn-1:0] vinsn_done_d, vinsn_done_q;
  assign vmul_vinsn_done_o = vinsn_done_q;

  // =========================================================================
  // 5. MUL UNIT — Combinatorial, NrLanes in parallel
  //
  //   All lanes compute simultaneously from the instruction at issue_pnt.
  //   issue_elem_cnt selects which lane's result enters the result queue.
  //
  //   For SEW=8 : mul_result[n] operates on byte-element n
  //   For SEW=16: operates on halfword-element n
  //   For SEW=32: operates on word-element n
  //   For SEW=64: mul_result[0] only (full 64-bit, lanes 1-7 unused)
  // =========================================================================
  wire [ELEM_W-1:0] mul_result [NrLanes-1:0];
  wire is_bc_op;
  assign is_bc_op = (vinsn_queue_q[issue_pnt_q].op_code==OP_VMADD) || (vinsn_queue_q[issue_pnt_q].op_code==OP_VNMSUB);  // ops where vs1 is not a pure multiplicand

  generate
    for (genvar lane = 0; lane < NrLanes; lane++) begin : gen_mul_lanes
      logic [ELEM_W-1:0] elem_a, elem_b, elem_acc;
      logic [7:0]        sew_bits;
      logic [ELEM_W-1:0] result_temp;
      logic [ELEM_W-1:0] mul_a,mul_b;
      logic [ELEM_W-1:0] mul_result;

      always_comb begin
        elem_a      = vinsn_queue_q[issue_pnt_q].operand0;
        elem_b      = vinsn_queue_q[issue_pnt_q].operand1;
        elem_acc    = vinsn_queue_q[issue_pnt_q].operand2;
        sew_bits    = 8'd64;
        result_temp = '0;

        case (vinsn_queue_q[issue_pnt_q].sew)
          2'b00: begin  // 8-bit
            elem_a   = {{(ELEM_W-8){1'b0}}, vinsn_queue_q[issue_pnt_q].operand0[8*lane +: 8]};
            elem_b   = {{(ELEM_W-8){1'b0}}, vinsn_queue_q[issue_pnt_q].operand1[8*lane +: 8]};
            elem_acc = {{(ELEM_W-8){1'b0}}, vinsn_queue_q[issue_pnt_q].operand2[8*lane +: 8]};
            sew_bits = 8'd8;
          end
          2'b01: begin  // 16-bit
            elem_a   = {{(ELEM_W-16){1'b0}}, vinsn_queue_q[issue_pnt_q].operand0[16*lane +: 16]};
            elem_b   = {{(ELEM_W-16){1'b0}}, vinsn_queue_q[issue_pnt_q].operand1[16*lane +: 16]};
            elem_acc = {{(ELEM_W-16){1'b0}}, vinsn_queue_q[issue_pnt_q].operand2[16*lane +: 16]};
            sew_bits = 8'd16;
          end
          2'b10: begin  // 32-bit
            elem_a   = {{(ELEM_W-32){1'b0}}, vinsn_queue_q[issue_pnt_q].operand0[32*lane +: 32]};
            elem_b   = {{(ELEM_W-32){1'b0}}, vinsn_queue_q[issue_pnt_q].operand1[32*lane +: 32]};
            elem_acc = {{(ELEM_W-32){1'b0}}, vinsn_queue_q[issue_pnt_q].operand2[32*lane +: 32]};
            sew_bits = 8'd32;
          end
          2'b11: begin  // 64-bit — lane 0 only
            if (lane == 0) begin
              elem_a   = vinsn_queue_q[issue_pnt_q].operand0;
              elem_b   = vinsn_queue_q[issue_pnt_q].operand1;
              elem_acc = vinsn_queue_q[issue_pnt_q].operand2;
            end
            sew_bits = 8'd64;
          end
          default: ;
        endcase

         mul_a = (is_bc_op) ? elem_b : elem_a;
         mul_b = (is_bc_op) ? elem_acc : elem_b;
         mul_result = mul_a * mul_b;

        if (issue_cnt_q > 0) begin
          case (vinsn_queue_q[issue_pnt_q].op_code)
            OP_VMUL:   result_temp = mul_result;
            OP_VMULH:  result_temp = (mul_result) >> sew_bits;
            OP_VMACC:  result_temp = elem_acc + (mul_result);
            OP_VNMSAC: result_temp = elem_acc - (mul_result);
            OP_VMADD:  result_temp = elem_a   + (mul_result);
            OP_VNMSUB: result_temp = elem_a   - (mul_result);
            OP_VSMUL:  result_temp = mul_result;  // simplified fixed-point
            default:   result_temp = '0;
          endcase
        end
      end

      assign mul_result[lane] = result_temp;
    end
  endgenerate

  // =========================================================================
  // 6. ADDRESS & BYTE-ENABLE COMPUTATION (Issue phase → result_queue)
  // =========================================================================
  wire [ADDR_W-1:0] issue_base_addr = {{(ADDR_W-REG_W-3){1'b0}},
                                        vinsn_queue_q[issue_pnt_q].vd, 3'b0};

  logic [ADDR_W-1:0] issue_elem_offset;
  always_comb begin
    case (vinsn_queue_q[issue_pnt_q].sew)
      2'b00:   issue_elem_offset = {{(ADDR_W-LOG_VL){1'b0}}, issue_elem_cnt_q};
      2'b01:   issue_elem_offset = {{(ADDR_W-LOG_VL){1'b0}}, issue_elem_cnt_q} << 1;
      2'b10:   issue_elem_offset = {{(ADDR_W-LOG_VL){1'b0}}, issue_elem_cnt_q} << 2;
      2'b11:   issue_elem_offset = {{(ADDR_W-LOG_VL){1'b0}}, issue_elem_cnt_q} << 3;
      default: issue_elem_offset = '0;
    endcase
  end

  logic [ELEM_W/8-1:0] issue_sew_be;
  always_comb begin
    case (vinsn_queue_q[issue_pnt_q].sew)
      2'b00:   issue_sew_be = 8'b0000_0001;
      2'b01:   issue_sew_be = 8'b0000_0011;
      2'b10:   issue_sew_be = 8'b0000_1111;
      2'b11:   issue_sew_be = 8'b1111_1111;
      default: issue_sew_be = 8'b1111_1111;
    endcase
  end

  wire issue_masked_out = vinsn_queue_q[issue_pnt_q].vm &&
                         !vinsn_queue_q[issue_pnt_q].mask[issue_elem_cnt_q];
  wire [ELEM_W/8-1:0] issue_masked_be = issue_masked_out ? '0 : issue_sew_be;

  // =========================================================================
  // 7. THREE-PHASE CONTROL — Combinatorial next-state logic
  // =========================================================================
  wire do_accept = vfu_operation_valid_i && !vinsn_queue_full;
  wire do_issue  = (issue_cnt_q > '0) && !result_queue_full;
  wire do_commit = result_queue_valid_q[result_queue_read_pnt_q] && vmul_result_gnt_i;

  wire issue_last_elem  = do_issue  &&
                          (issue_elem_cnt_q == (vinsn_queue_q[issue_pnt_q].vl - 1'b1));
  wire commit_last_elem = do_commit &&
                          result_queue_q[result_queue_read_pnt_q].is_last;

  always_comb begin
    // Defaults: hold all state
    vinsn_queue_d            = vinsn_queue_q;
    accept_pnt_d             = accept_pnt_q;
    issue_pnt_d              = issue_pnt_q;
    commit_pnt_d             = commit_pnt_q;
    issue_cnt_d              = issue_cnt_q;
    commit_cnt_d             = commit_cnt_q;
    issue_elem_cnt_d         = issue_elem_cnt_q;
    result_queue_d           = result_queue_q;
    result_queue_valid_d     = result_queue_valid_q;
    result_queue_write_pnt_d = result_queue_write_pnt_q;
    result_queue_read_pnt_d  = result_queue_read_pnt_q;
    result_queue_cnt_d       = result_queue_cnt_q;
    vinsn_done_d             = '0;  // pulse: cleared every cycle

    // -------------------------------------------------------------------
    // PHASE 1: ACCEPT
    //   Capture the full instruction (operands, metadata, mask) into the
    //   queue slot at accept_pnt. All downstream phases read from the
    //   queue — no live port reads after this point.
    // -------------------------------------------------------------------
    if (do_accept) begin
      vinsn_queue_d[accept_pnt_q].op_id    = vfu_op_id_i;
      vinsn_queue_d[accept_pnt_q].op_code  = vfu_op_i;
      vinsn_queue_d[accept_pnt_q].vl       = vfu_vl_i;
      vinsn_queue_d[accept_pnt_q].sew      = vfu_vtype_i[1:0];
      vinsn_queue_d[accept_pnt_q].vd       = vfu_vd_i;
      vinsn_queue_d[accept_pnt_q].vm       = vfu_vm_i;
      vinsn_queue_d[accept_pnt_q].mask     = mask_valid_i ? mask_i : {(ELEM_W/8){1'b1}};
      vinsn_queue_d[accept_pnt_q].operand0 = vmul_operand_i[ELEM_W-1:0];
      vinsn_queue_d[accept_pnt_q].operand1 = vmul_operand_i[2*ELEM_W-1:ELEM_W];
      vinsn_queue_d[accept_pnt_q].operand2 = vmul_operand_i[3*ELEM_W-1:2*ELEM_W];
      vinsn_queue_d[accept_pnt_q].use_3op  = is_3op;

      accept_pnt_d = accept_pnt_q + 1'b1;
      issue_cnt_d  = issue_cnt_d  + 1'b1;
      commit_cnt_d = commit_cnt_d + 1'b1;
    end

    // -------------------------------------------------------------------
    // PHASE 2: ISSUE
    //   Execute the MUL for element issue_elem_cnt_q of the instruction
    //   at issue_pnt_q. Push result into result_queue.
    //   When the last element is issued, advance issue_pnt.
    // -------------------------------------------------------------------
    if (do_issue) begin
      result_queue_d[result_queue_write_pnt_q].id      = vinsn_queue_q[issue_pnt_q].op_id;
      result_queue_d[result_queue_write_pnt_q].addr    = issue_base_addr + issue_elem_offset;
      result_queue_d[result_queue_write_pnt_q].wdata   = mul_result[issue_elem_cnt_q];
      result_queue_d[result_queue_write_pnt_q].be      = issue_masked_be;
      result_queue_d[result_queue_write_pnt_q].is_last = issue_last_elem;

      result_queue_valid_d[result_queue_write_pnt_q] = 1'b1;
      result_queue_write_pnt_d = result_queue_write_pnt_q ^ 1'b1;
      result_queue_cnt_d = result_queue_cnt_d + 1'b1;

      if (issue_last_elem) begin
        issue_elem_cnt_d = '0;
        issue_pnt_d      = issue_pnt_q + 1'b1;
        issue_cnt_d      = issue_cnt_d - 1'b1;
      end else begin
        issue_elem_cnt_d = issue_elem_cnt_q + 1'b1;
      end
    end

    // -------------------------------------------------------------------
    // PHASE 3: COMMIT
    //   Drain result_queue → VRF. One result committed per grant cycle.
    //   Issue of Instr N+1 overlaps with commit of Instr N here.
    // -------------------------------------------------------------------
    if (do_commit) begin
      result_queue_valid_d[result_queue_read_pnt_q] = 1'b0;
      result_queue_read_pnt_d = result_queue_read_pnt_q ^ 1'b1;
      result_queue_cnt_d      = result_queue_cnt_d - 1'b1;

      if (commit_last_elem) begin
        vinsn_done_d[result_queue_q[result_queue_read_pnt_q].id] = 1'b1;
        commit_pnt_d = commit_pnt_q + 1'b1;
        commit_cnt_d = commit_cnt_d - 1'b1;
      end
    end
  end

  // =========================================================================
  // 8. SEQUENTIAL STATE REGISTERS
  // =========================================================================
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vinsn_queue_q            <= '0;
      accept_pnt_q             <= '0;
      issue_pnt_q              <= '0;
      commit_pnt_q             <= '0;
      issue_cnt_q              <= '0;
      commit_cnt_q             <= '0;
      issue_elem_cnt_q         <= '0;
      result_queue_q           <= '0;
      result_queue_valid_q     <= '0;
      result_queue_write_pnt_q <= '0;
      result_queue_read_pnt_q  <= '0;
      result_queue_cnt_q       <= '0;
      vinsn_done_q             <= '0;
    end else begin
      vinsn_queue_q            <= vinsn_queue_d;
      accept_pnt_q             <= accept_pnt_d;
      issue_pnt_q              <= issue_pnt_d;
      commit_pnt_q             <= commit_pnt_d;
      issue_cnt_q              <= issue_cnt_d;
      commit_cnt_q             <= commit_cnt_d;
      issue_elem_cnt_q         <= issue_elem_cnt_d;
      result_queue_q           <= result_queue_d;
      result_queue_valid_q     <= result_queue_valid_d;
      result_queue_write_pnt_q <= result_queue_write_pnt_d;
      result_queue_read_pnt_q  <= result_queue_read_pnt_d;
      result_queue_cnt_q       <= result_queue_cnt_d;
      vinsn_done_q             <= vinsn_done_d;
    end
  end

  // =========================================================================
  // 8.5 DEBUG MONITORS (simulation only)
  // =========================================================================
  always_ff @(posedge clk_i) begin
    if (do_accept)
      $display("[VMUL][ACCEPT] opcode=0x%02h  vl=%0d  vd=v%0d  operand0=0x%016h  operand1=0x%016h",
               vfu_op_i, vfu_vl_i, vfu_vd_i,
               vmul_operand_i[ELEM_W-1:0],
               vmul_operand_i[2*ELEM_W-1:ELEM_W]);
    if (do_issue)
      $display("[VMUL][ISSUE]  elem=%0d  a=0x%016h  b=0x%016h  result=0x%016h  wr_addr=0x%0h",
               issue_elem_cnt_q,
               vinsn_queue_q[issue_pnt_q].operand0,
               vinsn_queue_q[issue_pnt_q].operand1,
               mul_result[issue_elem_cnt_q],
               issue_base_addr + issue_elem_offset);
    if (do_commit)
      $display("[VMUL][COMMIT] wdata=0x%016h  addr=0x%0h  is_last=%0b",
               result_queue_q[result_queue_read_pnt_q].wdata,
               result_queue_q[result_queue_read_pnt_q].addr,
               result_queue_q[result_queue_read_pnt_q].is_last);
  end

  // =========================================================================
  // 9. OUTPUT ASSIGNMENTS
  // =========================================================================
  assign vmul_result_req_o   = result_queue_valid_q[result_queue_read_pnt_q];
  assign vmul_result_id_o    = result_queue_q[result_queue_read_pnt_q].id;
  assign vmul_result_addr_o  = result_queue_q[result_queue_read_pnt_q].addr;
  assign vmul_result_wdata_o = result_queue_q[result_queue_read_pnt_q].wdata;
  assign vmul_result_be_o    = result_queue_q[result_queue_read_pnt_q].be;

endmodule
