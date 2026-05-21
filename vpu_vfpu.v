// =============================================================================
// VPU_VFPU.v
// Module: vpu_vfpu
//
// Description:
//   Vector Floating-Point Unit — FP Arithmetic, Conversions, Comparisons
//   Operations: VFADD, VFSUB, VFMUL, VFDIV, VFSQRT, VFMADD, VFNMADD,
//               VFMSUB, VFNMSUB, VFCMP, VFMIN, VFMAX, VFCVT,
//               VFREDSUM, VFREDMAX, VFCLASS
//   Operands: up to 3 per lane (for FMA support)
//
//   Three-phase pipelined execution (same model as vpu_valu / vpu_vmul):
//
//     Phase 1 - ACCEPT : Incoming instruction stored into vinsn_queue[].
//                        All per-instruction state (op, vl, sew, vd, mask,
//                        operands, fp_rm) captured here. Ready when queue
//                        not full.
//
//     Phase 2 - ISSUE  : Instruction at issue_pnt actively executes.
//                        Each cycle, all NrLanes compute in parallel and the
//                        result for element issue_elem_cnt is pushed into
//                        result_queue. When all vl elements are issued,
//                        issue_pnt advances.
//
//     Phase 3 - COMMIT : Results drained from result_queue and written to
//                        the VRF via the result request/grant interface.
//                        When the last element commits, vinsn_done pulses
//                        and commit_pnt advances.
//
//   Pipeline overlap: once Instr N finishes its issue phase, Instr N+1
//   immediately begins issuing while Instr N's results are still being
//   committed to the VRF.
//
// =============================================================================

`timescale 1ns/1ps

module vpu_vfpu #(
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

  // FP Exception Flags
  output wire [4:0]                     fflags_ex_o,
  output wire                           fflags_ex_valid_o,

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
  input  wire [2:0]                     vfu_fp_rm_i,
  input  wire                           vfu_wide_fp_imm_i,
  input  wire [1:0]                     vfu_cvt_resize_i,
  input  wire [LOG_VL-1:0]              vfu_vl_i,
  input  wire [LOG_VL-1:0]              vfu_vstart_i,
  input  wire [8:0]                     vfu_vtype_i,

  // Issue readiness / completion
  output wire                           vfpu_ready_o,
  output wire [NrVInsn-1:0]             vfpu_vinsn_done_o,

  // Operands Input (up to 3 per lane)
  input  wire [3*ELEM_W-1:0]            vfpu_operand_i,
  input  wire [2:0]                     vfpu_operand_valid_i,
  output wire [2:0]                     vfpu_operand_ready_o,

  // Result Writeback
  output wire                           vfpu_result_req_o,
  output wire [3:0]                     vfpu_result_id_o,
  output wire [ADDR_W-1:0]              vfpu_result_addr_o,
  output wire [ELEM_W-1:0]              vfpu_result_wdata_o,
  output wire [ELEM_W/8-1:0]            vfpu_result_be_o,
  input  wire                           vfpu_result_gnt_i,

  // Reduction Output to SLDU (stub)
  output wire                           vfpu_red_complete_o,
  output wire                           vfpu_red_req_valid_o,
  input  wire                           vfpu_red_valid_i,
  output wire                           vfpu_red_ready_o,
  input  wire                           vfpu_red_gnt_i,
  input  wire [ELEM_W-1:0]              vfpu_red_operand_i,

  // Runtime Mask Input
  input  wire [ELEM_W/8-1:0]            mask_i,
  input  wire                           mask_valid_i,
  output wire                           mask_ready_o
);

  // =========================================================================
  // 1. OPERATION DECODE
  // =========================================================================
  localparam OP_VFADD    = 8'h00;
  localparam OP_VFSUB    = 8'h01;
  localparam OP_VFMUL    = 8'h02;
  localparam OP_VFDIV    = 8'h03;
  localparam OP_VFSQRT   = 8'h04;
  localparam OP_VFMADD   = 8'h05;  // a*b + c
  localparam OP_VFNMADD  = 8'h06;  // -(a*b) + c
  localparam OP_VFMSUB   = 8'h07;  // a*b - c
  localparam OP_VFNMSUB  = 8'h08;  // -(a*b) - c
  localparam OP_VFCMP    = 8'h09;
  localparam OP_VFMIN    = 8'h0A;
  localparam OP_VFMAX    = 8'h0B;
  localparam OP_VFCVT    = 8'h0C;
  localparam OP_VFREDSUM = 8'h0D;
  localparam OP_VFREDMAX = 8'h0E;
  localparam OP_VFCLASS  = 8'h0F;

  wire is_3op_fma    = (vfu_op_i == OP_VFMADD)  || (vfu_op_i == OP_VFNMADD) ||
                       (vfu_op_i == OP_VFMSUB)  || (vfu_op_i == OP_VFNMSUB);
  wire is_fp_red     = (vfu_op_i == OP_VFREDSUM) || (vfu_op_i == OP_VFREDMAX);

  // =========================================================================
  // 2. INSTRUCTION QUEUE
  //
  //   Depth-4 FIFO. Three independent pointers:
  //     accept_pnt : where the next incoming instruction is written
  //     issue_pnt  : instruction currently executing in the FPU
  //     commit_pnt : instruction whose results are being written to VRF
  //
  //   issue_cnt  = instructions accepted but not yet fully issued
  //   commit_cnt = total in-flight (queue full when == depth)
  // =========================================================================
  localparam VInsnQueueDepth = 4;
  localparam IDX_W           = $clog2(VInsnQueueDepth);  // 2

  typedef struct packed {
    logic [3:0]          op_id;
    logic [7:0]          op_code;
    logic [LOG_VL-1:0]   vl;
    logic [1:0]          sew;         // 10=32b FP, 11=64b FP
    logic [REG_W-1:0]    vd;
    logic                vm;
    logic [ELEM_W/8-1:0] mask;        // captured at accept; all-1s if unmasked
    logic [2:0]          fp_rm;       // floating-point rounding mode
    logic [1:0]          cvt_resize;  // conversion resize field
    logic [ELEM_W-1:0]   operand0;    // vs1 / src a
    logic [ELEM_W-1:0]   operand1;    // vs2 / src b
    logic [ELEM_W-1:0]   operand2;    // vd  / src c (FMA only)
    logic                is_fma;      // 1 = 3-operand FMA instruction
    logic                is_red;      // 1 = reduction instruction
  } vinsn_t;

  vinsn_t [VInsnQueueDepth-1:0] vinsn_queue_d, vinsn_queue_q;

  logic [IDX_W-1:0] accept_pnt_d, accept_pnt_q;
  logic [IDX_W-1:0] issue_pnt_d,  issue_pnt_q;
  logic [IDX_W-1:0] commit_pnt_d, commit_pnt_q;

  logic [IDX_W:0] issue_cnt_d,  issue_cnt_q;
  logic [IDX_W:0] commit_cnt_d, commit_cnt_q;

  wire vinsn_queue_full = (commit_cnt_q == VInsnQueueDepth[IDX_W:0]);

  assign vfpu_ready_o         = !vinsn_queue_full;
  assign vfpu_operand_ready_o = !vinsn_queue_full ? 3'b111 : 3'b000;
  assign mask_ready_o         = !vinsn_queue_full;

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
    logic [4:0]          fflags;   // FP exception flags for this element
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
  assign vfpu_vinsn_done_o = vinsn_done_q;

  // =========================================================================
  // 5. FPU — Combinatorial, NrLanes in parallel
  //
  //   All lanes compute simultaneously from the instruction at issue_pnt.
  //   issue_elem_cnt selects which lane's result enters the result queue.
  //
  //   FP supports only 32-bit and 64-bit element widths:
  //     SEW=10 (32-bit): up to 2 elements fit in a 64-bit word (lanes 0-1)
  //     SEW=11 (64-bit): one element per word (lane 0 only)
  //
  //   Note: FP operations here use simplified behavioral models (not IEEE-754
  //   hardware). Replace with a proper FPU macro/IP for production use.
  // =========================================================================
  wire [ELEM_W-1:0] fp_result [NrLanes-1:0];
  wire [4:0]        fp_flags  [NrLanes-1:0];

  generate
    for (genvar lane = 0; lane < NrLanes; lane++) begin : gen_fp_lanes
      logic [ELEM_W-1:0] elem_a, elem_b, elem_c;
      logic [ELEM_W-1:0] result_temp;
      logic [4:0]        flags_temp;

      always_comb begin
        elem_a      = vinsn_queue_q[issue_pnt_q].operand0;
        elem_b      = vinsn_queue_q[issue_pnt_q].operand1;
        elem_c      = vinsn_queue_q[issue_pnt_q].operand2;
        result_temp = '0;
        flags_temp  = 5'b00000;

        // Element extraction — FP only supports 32-bit and 64-bit
        case (vinsn_queue_q[issue_pnt_q].sew)
          2'b10: begin  // 32-bit FP: 2 elements per 64-bit word, lanes 0-1
            if (lane < 2) begin
              elem_a = {{(ELEM_W-32){1'b0}},
                        vinsn_queue_q[issue_pnt_q].operand0[32*(lane%2) +: 32]};
              elem_b = {{(ELEM_W-32){1'b0}},
                        vinsn_queue_q[issue_pnt_q].operand1[32*(lane%2) +: 32]};
              elem_c = {{(ELEM_W-32){1'b0}},
                        vinsn_queue_q[issue_pnt_q].operand2[32*(lane%2) +: 32]};
            end
          end
          2'b11: begin  // 64-bit FP: one element per word, lane 0 only
            if (lane == 0) begin
              elem_a = vinsn_queue_q[issue_pnt_q].operand0;
              elem_b = vinsn_queue_q[issue_pnt_q].operand1;
              elem_c = vinsn_queue_q[issue_pnt_q].operand2;
            end
          end
          default: begin  // default to 64-bit
            if (lane == 0) begin
              elem_a = vinsn_queue_q[issue_pnt_q].operand0;
              elem_b = vinsn_queue_q[issue_pnt_q].operand1;
              elem_c = vinsn_queue_q[issue_pnt_q].operand2;
            end
          end
        endcase

        // FPU computation (simplified behavioral models)
        // Replace with IEEE-754 compliant FPU for production.
        if (issue_cnt_q > 0) begin
          case (vinsn_queue_q[issue_pnt_q].op_code)
            OP_VFADD:   result_temp = elem_a ^ elem_b;
            OP_VFSUB:   result_temp = elem_a ^ elem_b ^ {ELEM_W{1'b1}};
            OP_VFMUL:   result_temp = {elem_a[ELEM_W-1],
                                       elem_a[ELEM_W-2:0] ^ elem_b[ELEM_W-2:0]};
            OP_VFDIV:   result_temp = {elem_a[ELEM_W-1] ^ elem_b[ELEM_W-1],
                                       elem_a[ELEM_W-2:0]};
            OP_VFSQRT:  result_temp = {elem_a[ELEM_W-1], elem_a[ELEM_W-2:1]};
            OP_VFMADD:  result_temp = (elem_a ^ elem_b) ^ elem_c;
            OP_VFNMADD: result_temp = (elem_a ^ elem_b ^ {ELEM_W{1'b1}}) ^ elem_c;
            OP_VFMSUB:  result_temp = (elem_a ^ elem_b) ^ (elem_c ^ {ELEM_W{1'b1}});
            OP_VFNMSUB: result_temp = (elem_a ^ elem_b ^ {ELEM_W{1'b1}}) ^
                                      (elem_c ^ {ELEM_W{1'b1}});
            OP_VFCMP:   result_temp = (elem_a == elem_b) ?
                                      {{(ELEM_W-1){1'b0}}, 1'b1} : '0;
            OP_VFMIN:   result_temp = (elem_a < elem_b) ? elem_a : elem_b;
            OP_VFMAX:   result_temp = (elem_a > elem_b) ? elem_a : elem_b;
            OP_VFCVT: begin
              result_temp = elem_a;
              if (vinsn_queue_q[issue_pnt_q].cvt_resize[0])
                result_temp = {elem_a[ELEM_W-1:32], 32'b0};
            end
            OP_VFCLASS: begin
              result_temp    = '0;
              result_temp[0] = elem_a[ELEM_W-1];  // sign bit as class indicator
            end
            default: result_temp = '0;
          endcase
        end
      end

      assign fp_result[lane] = result_temp;
      assign fp_flags[lane]  = flags_temp;
    end
  endgenerate

  // =========================================================================
  // 6. ADDRESS & BYTE-ENABLE COMPUTATION (Issue phase → result_queue)
  //    FP only supports 32-bit and 64-bit element widths.
  // =========================================================================
  wire [ADDR_W-1:0] issue_base_addr = {{(ADDR_W-REG_W-3){1'b0}},
                                        vinsn_queue_q[issue_pnt_q].vd, 3'b0};

  logic [ADDR_W-1:0] issue_elem_offset;
  always_comb begin
    case (vinsn_queue_q[issue_pnt_q].sew)
      2'b10:   issue_elem_offset = {{(ADDR_W-LOG_VL){1'b0}}, issue_elem_cnt_q} << 2;
      2'b11:   issue_elem_offset = {{(ADDR_W-LOG_VL){1'b0}}, issue_elem_cnt_q} << 3;
      default: issue_elem_offset = {{(ADDR_W-LOG_VL){1'b0}}, issue_elem_cnt_q} << 3;
    endcase
  end

  logic [ELEM_W/8-1:0] issue_sew_be;
  always_comb begin
    case (vinsn_queue_q[issue_pnt_q].sew)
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
  wire do_commit = result_queue_valid_q[result_queue_read_pnt_q] && vfpu_result_gnt_i;

  wire issue_last_elem  = do_issue &&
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
    //   Capture the full instruction into vinsn_queue at accept_pnt.
    //   All downstream phases read from the queue — no live port reads.
    // -------------------------------------------------------------------
    if (do_accept) begin
      vinsn_queue_d[accept_pnt_q].op_id      = vfu_op_id_i;
      vinsn_queue_d[accept_pnt_q].op_code    = vfu_op_i;
      vinsn_queue_d[accept_pnt_q].vl         = vfu_vl_i;
      vinsn_queue_d[accept_pnt_q].sew        = vfu_vtype_i[1:0];
      vinsn_queue_d[accept_pnt_q].vd         = vfu_vd_i;
      vinsn_queue_d[accept_pnt_q].vm         = vfu_vm_i;
      vinsn_queue_d[accept_pnt_q].mask       = mask_valid_i ? mask_i : {(ELEM_W/8){1'b1}};
      vinsn_queue_d[accept_pnt_q].fp_rm      = vfu_fp_rm_i;
      vinsn_queue_d[accept_pnt_q].cvt_resize = vfu_cvt_resize_i;
      vinsn_queue_d[accept_pnt_q].operand0   = vfpu_operand_i[ELEM_W-1:0];
      vinsn_queue_d[accept_pnt_q].operand1   = vfpu_operand_i[2*ELEM_W-1:ELEM_W];
      vinsn_queue_d[accept_pnt_q].operand2   = vfpu_operand_i[3*ELEM_W-1:2*ELEM_W];
      vinsn_queue_d[accept_pnt_q].is_fma     = is_3op_fma;
      vinsn_queue_d[accept_pnt_q].is_red     = is_fp_red;

      accept_pnt_d = accept_pnt_q + 1'b1;
      issue_cnt_d  = issue_cnt_d  + 1'b1;
      commit_cnt_d = commit_cnt_d + 1'b1;
    end

    // -------------------------------------------------------------------
    // PHASE 2: ISSUE
    //   Execute the FPU for element issue_elem_cnt_q of the instruction
    //   at issue_pnt_q. Push result into result_queue.
    //   When the last element is issued, advance issue_pnt.
    // -------------------------------------------------------------------
    if (do_issue) begin
      result_queue_d[result_queue_write_pnt_q].id      = vinsn_queue_q[issue_pnt_q].op_id;
      result_queue_d[result_queue_write_pnt_q].addr    = issue_base_addr + issue_elem_offset;
      result_queue_d[result_queue_write_pnt_q].wdata   = fp_result[issue_elem_cnt_q];
      result_queue_d[result_queue_write_pnt_q].be      = issue_masked_be;
      result_queue_d[result_queue_write_pnt_q].fflags  = fp_flags[issue_elem_cnt_q];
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
      $display("[VFPU][ACCEPT] opcode=0x%02h  vl=%0d  vd=v%0d  operand0=0x%016h  operand1=0x%016h",
               vfu_op_i, vfu_vl_i, vfu_vd_i,
               vfpu_operand_i[ELEM_W-1:0],
               vfpu_operand_i[2*ELEM_W-1:ELEM_W]);
    if (do_issue)
      $display("[VFPU][ISSUE]  elem=%0d  a=0x%016h  b=0x%016h  result=0x%016h  wr_addr=0x%0h",
               issue_elem_cnt_q,
               vinsn_queue_q[issue_pnt_q].operand0,
               vinsn_queue_q[issue_pnt_q].operand1,
               fp_result[issue_elem_cnt_q],
               issue_base_addr + issue_elem_offset);
    if (do_commit)
      $display("[VFPU][COMMIT] wdata=0x%016h  addr=0x%0h  is_last=%0b",
               result_queue_q[result_queue_read_pnt_q].wdata,
               result_queue_q[result_queue_read_pnt_q].addr,
               result_queue_q[result_queue_read_pnt_q].is_last);
  end

  // =========================================================================
  // 9. OUTPUT ASSIGNMENTS
  // =========================================================================
  assign vfpu_result_req_o   = result_queue_valid_q[result_queue_read_pnt_q];
  assign vfpu_result_id_o    = result_queue_q[result_queue_read_pnt_q].id;
  assign vfpu_result_addr_o  = result_queue_q[result_queue_read_pnt_q].addr;
  assign vfpu_result_wdata_o = result_queue_q[result_queue_read_pnt_q].wdata;
  assign vfpu_result_be_o    = result_queue_q[result_queue_read_pnt_q].be;

  // FP exception flags — presented alongside the committed result
  assign fflags_ex_o       = result_queue_q[result_queue_read_pnt_q].fflags;
  assign fflags_ex_valid_o = result_queue_valid_q[result_queue_read_pnt_q];

  // Reduction (stub — interface preserved for future implementation)
  assign vfpu_red_complete_o  = 1'b0;
  assign vfpu_red_req_valid_o = 1'b0;
  assign vfpu_red_ready_o     = 1'b0;

endmodule
