// =============================================================================
// VPU_VALU.v
// Module: vpu_valu
//
// Description:
//   Vector Integer ALU — Integer Arithmetic & Logic Unit
//
//   Three-phase pipelined execution (inspired by ARA PULP):
//
//     Phase 1 - ACCEPT : Incoming instruction stored into the instruction
//                        queue (vinsn_queue). All per-instruction state
//                        (op, vl, sew, vd, mask, operands) is captured here.
//                        Ready when queue is not full.
//
//     Phase 2 - ISSUE  : The instruction at issue_pnt is actively executed.
//                        Each cycle, the 8-lane ALU computes one element's
//                        result (selected by issue_elem_cnt). Results are
//                        pushed into a small result_queue. When all vl
//                        elements are issued, issue_pnt advances.
//
//     Phase 3 - COMMIT : Results are drained from result_queue and written
//                        to the VRF via the result request/grant interface.
//                        When the last element of an instruction commits,
//                        vinsn_done is pulsed and commit_pnt advances.
//
//   Pipeline overlap: once Instr N finishes its issue phase (all elements
//   pushed into result_queue), Instr N+1 immediately begins issuing. While
//   N+1 is executing, Instr N's results are being committed to the VRF.
//   Issue and Commit overlap for consecutive instructions.
//
// =============================================================================

`timescale 1ns/1ps

module vpu_valu #(
  parameter NrLanes      = 8,
  parameter NrVInsn      = 16,
  parameter ELEM_W       = 64,
  parameter LOG_VL       = 6,   //vadd va+vb
  parameter REG_W        = 5,
  parameter ADDR_W       = 12
)(
  // Clock / Reset
  input  wire                           clk_i,
  input  wire                           rst_ni,

  // Lane ID
  input  wire [2:0]                     lane_id_i,

  // Dispatcher Status
  output wire                           vxsat_flag_o,
  input  wire [3:0]                     alu_vxrm_i,

  // VFU Operation Dispatch
  input  wire                           vfu_operation_valid_i,
  input  wire [3:0]                     vfu_op_id_i,
  input  wire [7:0]                     vfu_op_i,
  input  wire                           vfu_vm_i,
  input  wire                           vfu_use_vs1_i,
  input  wire                           vfu_use_vs2_i ,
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
  output wire                           valu_ready_o,
  output wire [NrVInsn-1:0]             valu_vinsn_done_o,

  // Operands Input (2 per lane)
  input  wire [2*ELEM_W-1:0]            valu_operand_i,
  input  wire [1:0]                     valu_operand_valid_i,
  output wire [1:0]                     valu_operand_ready_o,

  // Result Writeback --> to the writeback queue (vpu_writeback_queue)
  output wire                           valu_result_req_o,
  output wire [3:0]                     valu_result_id_o,
  output wire [ADDR_W-1:0]              valu_result_addr_o,
  output wire [ELEM_W-1:0]              valu_result_wdata_o,
  output wire [ELEM_W/8-1:0]            valu_result_be_o,
  input  wire                           valu_result_gnt_i,

  // Reduction (stub — interface preserved)
  output wire                           valu_red_complete_o,
  output wire                           valu_red_req_valid_o,
  input  wire                           valu_red_valid_i,
  output wire                           valu_red_ready_o,
  input  wire                           valu_red_gnt_i,
  input  wire [ELEM_W-1:0]              valu_red_operand_i,

  // Runtime Mask Input
  input  wire [ELEM_W/8-1:0]            mask_i,
  input  wire                           mask_valid_i,
  output wire                           mask_ready_o
);

  // =========================================================================
  // 1. OPERATION DECODE
  // =========================================================================
  localparam OP_VADD      = 8'h00;
  localparam OP_VSUB      = 8'h01;
  localparam OP_VAND      = 8'h02;
  localparam OP_VOR       = 8'h03;
  localparam OP_VXOR      = 8'h04;
  localparam OP_VSLL      = 8'h05;
  localparam OP_VSRL      = 8'h06;
  localparam OP_VSRA      = 8'h07;
  localparam OP_VMIN      = 8'h08;
  localparam OP_VMAX      = 8'h09;
  localparam OP_VSLIDEUP  = 8'h0A;
  localparam OP_VSLIDEDN  = 8'h0B;
  localparam OP_VREDSUM   = 8'h0C;
  localparam OP_VREDMAX   = 8'h0D;
  localparam OP_VREDMIN   = 8'h0E;

  // =========================================================================
  // 2. INSTRUCTION QUEUE
  //
  //   Depth-4 FIFO. Three pointers index independent pipeline stages:
  //     accept_pnt : where the next incoming instruction will be written
  //     issue_pnt  : instruction currently being executed by the ALU
  //     commit_pnt : instruction whose results are being written to VRF
  //
  //   issue_cnt  = number of instructions accepted but not yet fully issued
  //   commit_cnt = number of instructions accepted but not yet committed
  //                (= total in-flight count; queue full when == depth)
  // =========================================================================
  localparam VInsnQueueDepth = 4;
  localparam IDX_W           = $clog2(VInsnQueueDepth);  // 2

  typedef struct packed {
    logic [3:0]          op_id;     // external slot ID (reported in result_id)
    logic [7:0]          op_code;
    logic [LOG_VL-1:0]   vl;        // vector length in elements
    logic [1:0]          sew;       // element width: 00=8b 01=16b 10=32b 11=64b
    logic [REG_W-1:0]    vd;        // destination register number
    logic                vm;        // 1 = mask enabled
    logic [ELEM_W/8-1:0] mask;      // captured mask bytes (all-1s if unmasked)
    logic [ELEM_W-1:0]   operand0;  // source operand A
    logic [ELEM_W-1:0]   operand1;  // source operand B
    logic                is_red;
    logic                is_slide;
  } vinsn_t;

  vinsn_t [VInsnQueueDepth-1:0] vinsn_queue_d, vinsn_queue_q;

  logic [IDX_W-1:0] accept_pnt_d, accept_pnt_q;
  logic [IDX_W-1:0] issue_pnt_d,  issue_pnt_q;
  logic [IDX_W-1:0] commit_pnt_d, commit_pnt_q;

  logic [IDX_W:0] issue_cnt_d,  issue_cnt_q;   // 0..VInsnQueueDepth
  logic [IDX_W:0] commit_cnt_d, commit_cnt_q;

  // Queue full when all depth slots are occupied
  wire vinsn_queue_full = (commit_cnt_q == VInsnQueueDepth[IDX_W:0]);

  // Ready to accept when queue has room; operands accepted at same time
  assign valu_ready_o        = !vinsn_queue_full;
  // Dequeue operands only when the LAST element of an instruction issues.
  // For all intermediate elements, keep ready=0 so the queue data stays valid
  // and the VALU can re-use the same VRF word across all issue cycles.
  // issue_last_elem is a wire declared below; concurrent assignment is fine.
  assign valu_operand_ready_o = issue_last_elem ? 2'b11 : 2'b00;
  assign mask_ready_o        = !vinsn_queue_full;

  // Issue element counter — which element of the current instruction is being
  // executed this cycle (0 .. vl-1)
  logic [LOG_VL-1:0] issue_elem_cnt_d, issue_elem_cnt_q;

  // =========================================================================
  // 3. RESULT QUEUE
  //
  //   Depth-2 FIFO between Issue and Commit.
  //   Issue writes here; Commit reads from here.
  //   Allows Issue of Instr N+1 to overlap with Commit of Instr N.
  // =========================================================================
  localparam ResultQueueDepth = 2;

  typedef struct packed {
    logic [3:0]          id;      // op_id of the instruction this result belongs to
    logic [ADDR_W-1:0]   addr;    // VRF write address
    logic [ELEM_W-1:0]   wdata;   // computed result
    logic [ELEM_W/8-1:0] be;      // byte enable (mask already applied)
    logic                is_last; // 1 = last element of this instruction
  } result_t;

  result_t [ResultQueueDepth-1:0] result_queue_d, result_queue_q;
  logic [ResultQueueDepth-1:0]    result_queue_valid_d, result_queue_valid_q;
  logic                           result_queue_write_pnt_d, result_queue_write_pnt_q;
  logic                           result_queue_read_pnt_d,  result_queue_read_pnt_q;
  logic [1:0]                     result_queue_cnt_d, result_queue_cnt_q;

  wire result_queue_full = (result_queue_cnt_q == 2'(ResultQueueDepth));

  // =========================================================================
  // 4. INSTRUCTION DONE TRACKING
  //   vinsn_done pulses for one cycle on the op_id bit when an instruction
  //   fully commits (last element granted by VRF).
  // =========================================================================
  logic [NrVInsn-1:0] vinsn_done_d, vinsn_done_q;
  assign valu_vinsn_done_o = vinsn_done_q;

  // =========================================================================
  // 5. ALU — Combinatorial, 8 lanes in parallel
  //
  //   All NrLanes results are computed simultaneously from the instruction
  //   at issue_pnt. issue_elem_cnt selects which lane's result enters the
  //   result queue this cycle.
  //
  //   For SEW=8 : alu_result[n] = byte-element n of the operand word
  //   For SEW=16: alu_result[n] = halfword-element n
  //   For SEW=32: alu_result[n] = word-element n
  //   For SEW=64: alu_result[0] = full 64-bit element (lanes 1-7 unused)
  // =========================================================================
  wire [ELEM_W-1:0] alu_result [NrLanes-1:0];

  generate
    for (genvar lane = 0; lane < NrLanes; lane++) begin : gen_alu_lanes
      logic [ELEM_W-1:0] elem_a, elem_b, result_temp;

      always_comb begin
        // valu_operand_i is a flat 2*ELEM_W vector:
        //   [ELEM_W-1:0]       = operand A (vs2)
        //   [2*ELEM_W-1:ELEM_W] = operand B (vs1)
        // Index directly with the correct base offset to avoid chained indexing.
        elem_a      = valu_operand_i[ELEM_W-1:0];
        elem_b      = valu_operand_i[2*ELEM_W-1:ELEM_W];
        result_temp = '0;

        // Extract the element for this lane based on SEW
        case (vinsn_queue_q[issue_pnt_q].sew)
          2'b00: begin  // 8-bit
            elem_a = {{(ELEM_W-8){1'b0}},  valu_operand_i[8*lane           +: 8]};
            elem_b = {{(ELEM_W-8){1'b0}},  valu_operand_i[ELEM_W + 8*lane  +: 8]};
          end
          2'b01: begin  // 16-bit
            elem_a = {{(ELEM_W-16){1'b0}}, valu_operand_i[16*lane          +: 16]};
            elem_b = {{(ELEM_W-16){1'b0}}, valu_operand_i[ELEM_W + 16*lane +: 16]};
          end
          2'b10: begin  // 32-bit
            elem_a = {{(ELEM_W-32){1'b0}}, valu_operand_i[32*lane          +: 32]};
            elem_b = {{(ELEM_W-32){1'b0}}, valu_operand_i[ELEM_W + 32*lane +: 32]};
          end
          2'b11: begin  // 64-bit — only lane 0 is valid
            if (lane == 0) begin
              elem_a = valu_operand_i[ELEM_W-1:0];
              elem_b = valu_operand_i[2*ELEM_W-1:ELEM_W];
            end
          end
          default: ;
        endcase

        // ALU operation (only when there is an instruction to issue)
        if (issue_cnt_q > 0) begin
          case (vinsn_queue_q[issue_pnt_q].op_code)
            OP_VADD: result_temp = elem_a + elem_b;
            OP_VSUB: result_temp = elem_a - elem_b;
            OP_VAND: result_temp = elem_a & elem_b;
            OP_VOR:  result_temp = elem_a | elem_b;
            OP_VXOR: result_temp = elem_a ^ elem_b;
            OP_VSLL: result_temp = elem_a << elem_b;
            OP_VSRL: result_temp = elem_a >> elem_b;
            OP_VSRA: result_temp = $signed(elem_a) >>> elem_b;
            OP_VMIN: result_temp = ($signed(elem_a) < $signed(elem_b)) ? elem_a : elem_b;
            OP_VMAX: result_temp = ($signed(elem_a) > $signed(elem_b)) ? elem_a : elem_b;
            default: result_temp = '0;
          endcase
        end
      end

      assign alu_result[lane] = result_temp;
    end
  endgenerate

  // =========================================================================
  // 6. ADDRESS & BYTE-ENABLE COMPUTATION (Issue phase → result_queue)
  //
  //   Address and byte-enable are computed during issue and stored in the
  //   result_queue so Commit does not need to re-read the instruction queue.
  // =========================================================================

  // VRF base address: {vd_register, 3'b0}
  wire [ADDR_W-1:0] issue_base_addr = {{(ADDR_W-REG_W-3){1'b0}},
                                        vinsn_queue_q[issue_pnt_q].vd, 3'b0};

  // Element byte offset within the destination register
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

  // Byte enable based on SEW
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

  // Mask application: if vm=1 and the mask bit for this element is 0, zero the BE
  wire issue_masked_out = vinsn_queue_q[issue_pnt_q].vm &&
                         !vinsn_queue_q[issue_pnt_q].mask[issue_elem_cnt_q];
  wire [ELEM_W/8-1:0] issue_masked_be = issue_masked_out ? '0 : issue_sew_be;

  // =========================================================================
  // 7. THREE-PHASE CONTROL — Combinatorial next-state logic
  // =========================================================================

  // Phase enable signals (based on current registered state)
  wire do_accept = vfu_operation_valid_i && !vinsn_queue_full;
  // Issue only when: instruction is pending, result queue has room, AND both
  // operand queues are supplying valid data for the current element.
  wire do_issue  = (issue_cnt_q > '0) && !result_queue_full && (&valu_operand_valid_i);
  wire do_commit = result_queue_valid_q[result_queue_read_pnt_q] && valu_result_gnt_i;  //you enter into the commit phase only when alu_wbq has granted access to the alu

  // Last-element detection
  wire issue_last_elem  = do_issue  &&
                          (issue_elem_cnt_q == (vinsn_queue_q[issue_pnt_q].vl - 1'b1));
  wire commit_last_elem = do_commit &&
                          result_queue_q[result_queue_read_pnt_q].is_last;

  always_comb begin
    // -----------------------------------------------------------------------
    // Defaults: hold all state
    // -----------------------------------------------------------------------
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
    vinsn_done_d             = '0;  // pulse: clear every cycle, set only on commit

    // -----------------------------------------------------------------------
    // PHASE 1: ACCEPT
    //   Store the incoming instruction (and its operands/mask) into the queue.
    //   All per-instruction metadata is captured here so downstream phases
    //   do not need to read live input ports.
    // -----------------------------------------------------------------------
    if (do_accept) begin
      vinsn_queue_d[accept_pnt_q].op_id    = vfu_op_id_i;
      vinsn_queue_d[accept_pnt_q].op_code  = vfu_op_i;
      vinsn_queue_d[accept_pnt_q].vl       = vfu_vl_i;
      vinsn_queue_d[accept_pnt_q].sew      = vfu_vtype_i[1:0];
      vinsn_queue_d[accept_pnt_q].vd       = vfu_vd_i;
      vinsn_queue_d[accept_pnt_q].vm       = vfu_vm_i;
      // Capture mask if present; default to all-ones (unmasked)
      vinsn_queue_d[accept_pnt_q].mask     = mask_valid_i ? mask_i : {(ELEM_W/8){1'b1}};
      vinsn_queue_d[accept_pnt_q].operand0 = valu_operand_i[ELEM_W-1:0];
      vinsn_queue_d[accept_pnt_q].operand1 = valu_operand_i[2*ELEM_W-1:ELEM_W];
      vinsn_queue_d[accept_pnt_q].is_red   = (vfu_op_i == OP_VREDSUM) ||
                                              (vfu_op_i == OP_VREDMAX) ||
                                              (vfu_op_i == OP_VREDMIN);
      vinsn_queue_d[accept_pnt_q].is_slide = (vfu_op_i == OP_VSLIDEUP) ||
                                              (vfu_op_i == OP_VSLIDEDN);

      accept_pnt_d = accept_pnt_q + 1'b1;  // wraps: IDX_W bits
      issue_cnt_d  = issue_cnt_d  + 1'b1;  // use _d to capture same-cycle decrements --> implies there are instructions which are to be issued
      commit_cnt_d = commit_cnt_d + 1'b1;
    end

    // -----------------------------------------------------------------------
    // PHASE 2: ISSUE
    //   Execute the ALU for element issue_elem_cnt_q of the instruction at
    //   issue_pnt_q. Push the result into the result_queue.
    //   When the last element is issued, advance issue_pnt.
    //
    //   Note: Issue and Commit run concurrently on different instructions.
    //   issue_cnt_d/-commit_cnt_d track this correctly within this comb block.
    // -----------------------------------------------------------------------
    if (do_issue) begin
      result_queue_d[result_queue_write_pnt_q].id      = vinsn_queue_q[issue_pnt_q].op_id;
      result_queue_d[result_queue_write_pnt_q].addr    = issue_base_addr + issue_elem_offset;
      result_queue_d[result_queue_write_pnt_q].wdata   = alu_result[issue_elem_cnt_q];
      result_queue_d[result_queue_write_pnt_q].be      = issue_masked_be;
      result_queue_d[result_queue_write_pnt_q].is_last = issue_last_elem;

      result_queue_valid_d[result_queue_write_pnt_q] = 1'b1;
      result_queue_write_pnt_d = result_queue_write_pnt_q ^ 1'b1;  // toggle (depth=2)
      result_queue_cnt_d = result_queue_cnt_d + 1'b1;

      if (issue_last_elem) begin
        // All elements of this instruction issued → move to next instruction
        issue_elem_cnt_d = '0;
        issue_pnt_d      = issue_pnt_q + 1'b1;
        issue_cnt_d      = issue_cnt_d - 1'b1;
      end else begin
        issue_elem_cnt_d = issue_elem_cnt_q + 1'b1;
      end
    end

    // -----------------------------------------------------------------------
    // PHASE 3: COMMIT
    //   Drain result_queue → VRF. Each cycle one result is committed when
    //   the VRF grants (valu_result_gnt_i). When the entry marked is_last
    //   commits, pulse vinsn_done and advance commit_pnt.
    //
    //   Issue and Commit overlap: while Instr N+1 is being issued (above),
    //   Instr N's results are being committed here simultaneously.
    // -----------------------------------------------------------------------
    if (do_commit) begin
      result_queue_valid_d[result_queue_read_pnt_q] = 1'b0;
      result_queue_read_pnt_d = result_queue_read_pnt_q ^ 1'b1;
      result_queue_cnt_d      = result_queue_cnt_d - 1'b1;

      if (commit_last_elem) begin
        // Signal to the dispatcher that this instruction is done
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
  // 9. SIMULATION DEBUG MONITOR
  //    Prints one line per pipeline event. Wrap in `ifdef SIMULATION so
  //    synthesis tools never see $display.
  // =========================================================================
  always_ff @(posedge clk_i) begin
    // Phase 1 — ACCEPT: instruction + operands captured into queue
    if (do_accept) begin
      $display("[VALU][ACCEPT] opcode=0x%02h  vl=%0d  vd=v%0d  operand0=0x%016h  operand1=0x%016h",
               vfu_op_i, vfu_vl_i, vfu_vd_i,
               valu_operand_i[ELEM_W-1:0],
               valu_operand_i[2*ELEM_W-1:ELEM_W]);
    end

    // Phase 2 — ISSUE: ALU computes one element, pushes to result_queue
    if (do_issue) begin
      $display("[VALU][ISSUE]  elem=%0d  a=0x%016h  b=0x%016h  wr_addr=0x%0h",
               issue_elem_cnt_q,
               valu_operand_i[ELEM_W-1:0],
               valu_operand_i[2*ELEM_W-1:ELEM_W],
               issue_base_addr + issue_elem_offset);
    end

    // Phase 3 — COMMIT: result drained from result_queue to WBQ
    if (do_commit) begin
      $display("[VALU][COMMIT] wdata=0x%016h  addr=0x%0h  is_last=%0b",
               result_queue_q[result_queue_read_pnt_q].wdata,
               result_queue_q[result_queue_read_pnt_q].addr,
               result_queue_q[result_queue_read_pnt_q].is_last);
    end
  end

  // =========================================================================
  // 10. OUTPUT ASSIGNMENTS
  // =========================================================================

  // Result writeback: driven directly from the result_queue read pointer.
  // valu_result_req_o stays high as long as the read slot is valid.
  // It is the VRF's responsibility to grant (valu_result_gnt_i) to advance.
  assign valu_result_req_o   = result_queue_valid_q[result_queue_read_pnt_q];
  assign valu_result_id_o    = result_queue_q[result_queue_read_pnt_q].id;
  assign valu_result_addr_o  = result_queue_q[result_queue_read_pnt_q].addr;
  assign valu_result_wdata_o = result_queue_q[result_queue_read_pnt_q].wdata;
  assign valu_result_be_o    = result_queue_q[result_queue_read_pnt_q].be;

  // Saturation flag (stub — no saturating ops implemented)
  assign vxsat_flag_o = 1'b0;

  // Reduction (stub — interface preserved for future use)
  assign valu_red_complete_o  = 1'b0;
  assign valu_red_req_valid_o = 1'b0;
  assign valu_red_ready_o     = 1'b0;

endmodule
