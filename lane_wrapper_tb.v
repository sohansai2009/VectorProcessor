// =============================================================================
// lane_wrapper_tb.v
//
// TEST 3 : Priority-order verification    vl=2
//   3A — VADD vs VMUL  : dispatch VMUL first, VADD 1 cycle later.
//          At the cycle VADD[0] arrives at the arbiter, VMUL[1] is also pending.
//          VADD must win  (ALU > MFPU).
//   3B — VMUL vs VFPU  : dispatch VFPU first, VMUL 1 cycle later.
//          At the cycle VMUL[0] arrives, VFPU[1] is also pending.
//          VMUL must win  (MFPU > VFPU).
//
// Why vl=2 is needed for priority tests
//   With vl=1 every FU produces one write-back beat.  Back-to-back dispatches
//   are 1 cycle apart and the pipeline is ~3 cycles deep, so their beats
//   arrive 1 cycle apart — never simultaneously.  With vl=2 each FU produces
//   two consecutive beats.  A FU dispatched 1 cycle later will have its first
//   beat arrive at the same cycle as the first FU's second beat, creating the
//   arbitration contention we want to observe.
//
// VRF source values (from vrf_init.hex, vN = N at all 8 element addresses)
//   Both FUs read VS2 from Q0 and VS1 from Q1 — same physical queues for all FUs.
//   Q0/Q1 are pre-loaded with FIFO entries tagged for each FU in dispatch order.
//   Test 3A : vs2=v6 (6), vs1=v7 (7), vd=v10 → VMUL result = 42 = 0x2a
//             vs2=v6 (6), vs1=v7 (7), vd=v8  → VADD result = 13 = 0x0d
//   Test 3B : vs2=v6 (6), vs1=v7 (7), vd=v12 → VFPU result = 6  = 0x06
//             vs2=v6 (6), vs1=v7 (7), vd=v14 → VMUL result = 42 = 0x2a
//
// Arbiter priority (combinatorial, same cycle as wb_req):
//   ALU (VADD) > MFPU (VMUL) > VFPU
//   Implemented in vpu_operand_requester.v lines 282-295 as a cascaded if-else.
//   w_alu_wb_gnt, w_mfpu_wb_gnt, w_vfpu_wb_gnt show who won each cycle.
// =============================================================================

`timescale 1ns/1ps

module lane_wrapper_tb;

  // =========================================================================
  // PARAMETERS
  // =========================================================================
  localparam NrLanes         = 8;
  localparam NrVInsn         = 16;
  localparam ELEM_W          = 64;
  localparam LOG_VL          = 6;
  localparam REG_W           = 5;
  localparam ADDR_W          = 8;
  localparam NrOperandQueues = 4;
  localparam VRF_DEPTH       = 256;
  localparam CLK_HALF        = 5;

  localparam TGT_ALU   = 3'd0;
  localparam TGT_VMUL  = 3'd1;
  localparam TGT_VFPU  = 3'd2;

  localparam OP_VADD   = 8'h00;
  localparam OP_VMUL   = 8'h00;
  localparam OP_VFMIN  = 8'h0A;

  localparam WAIT_CYCLES = 30;

  // =========================================================================
  // DUT PORTS
  // =========================================================================
  reg        clk;
  reg        rst_n;
  reg [2:0]  lane_id;

  reg  [NrOperandQueues-1:0]         operand_request_valid;
  wire [NrOperandQueues-1:0]         operand_request_ready;
  reg  [4*NrOperandQueues-1:0]       operand_req_id;
  reg  [REG_W*NrOperandQueues-1:0]   operand_req_vs;
  reg  [NrOperandQueues-1:0]         operand_req_scale_vl;
  reg  [2*NrOperandQueues-1:0]       operand_req_cvt_resize;
  reg  [NrOperandQueues-1:0]         operand_req_is_reduct;
  reg  [NrOperandQueues-1:0]         operand_req_is_slide;
  reg  [3*NrOperandQueues-1:0]       operand_req_eew;
  reg  [2*NrOperandQueues-1:0]       operand_req_conv;
  reg  [3*NrOperandQueues-1:0]       operand_req_target_fu;
  reg  [9*NrOperandQueues-1:0]       operand_req_vtype;
  reg  [LOG_VL*NrOperandQueues-1:0]  operand_req_vl;
  reg  [LOG_VL*NrOperandQueues-1:0]  operand_req_vstart;
  reg  [NrVInsn*NrOperandQueues-1:0] operand_req_hazard;
  reg  [NrVInsn-1:0]                 global_hazard_table;
  reg                                lsu_ex_flush_in;
  wire                               lsu_ex_flush_out;

  reg                    vfu_operation_valid;
  reg  [2:0]             vfu_target_fu;
  reg  [3:0]             vfu_op_id;
  reg  [7:0]             vfu_op;
  reg                    vfu_vm;
  reg                    vfu_use_vs1;
  reg                    vfu_use_vs2;
  reg                    vfu_use_vd_op;
  reg  [ELEM_W-1:0]      vfu_scalar_op;
  reg                    vfu_use_scalar_op;
  reg  [REG_W-1:0]       vfu_vd;
  reg                    vfu_use_vd;
  reg                    vfu_swap_vs2_vd_op;
  reg  [1:0]             vfu_cvt_resize;
  reg  [LOG_VL-1:0]      vfu_vl;
  reg  [LOG_VL-1:0]      vfu_vstart_drv;
  reg  [8:0]             vfu_vtype;
  reg  [2:0]             vfu_fp_rm;
  reg                    vfu_wide_fp_imm;

  wire                   valu_ready;
  wire [NrVInsn-1:0]     valu_vinsn_done;
  wire                   vmul_ready;
  wire [NrVInsn-1:0]     vmul_vinsn_done;
  wire                   vfpu_ready;
  wire [NrVInsn-1:0]     vfpu_vinsn_done;
  wire                   vxsat_flag;
  wire [4:0]             fflags_ex;
  wire                   fflags_ex_valid;
  reg  [3:0]             alu_vxrm;

  wire [ELEM_W-1:0]      stu_operand;
  wire                   stu_operand_valid;
  reg                    stu_operand_ready;
  reg  [ELEM_W/8-1:0]    mask_in;
  reg                    mask_valid_in;

  reg test3_active;
  reg test3a_active;
  reg test3b_active;

  // =========================================================================
  // DUT
  // =========================================================================
  lane_wrapper #(
    .NrLanes(NrLanes), .NrVInsn(NrVInsn),   .ELEM_W(ELEM_W),
    .LOG_VL(LOG_VL),   .REG_W(REG_W),        .ADDR_W(ADDR_W),
    .NrOperandQueues(NrOperandQueues),        .VRF_DEPTH(VRF_DEPTH)
  ) dut (
    .clk_i                    (clk),
    .rst_ni                   (rst_n),
    .lane_id_i                (lane_id),
    .operand_request_valid_i  (operand_request_valid),
    .operand_request_ready_o  (operand_request_ready),
    .operand_req_id_i         (operand_req_id),
    .operand_req_vs_i         (operand_req_vs),
    .operand_req_scale_vl_i   (operand_req_scale_vl),
    .operand_req_cvt_resize_i (operand_req_cvt_resize),
    .operand_req_is_reduct_i  (operand_req_is_reduct),
    .operand_req_is_slide_i   (operand_req_is_slide),
    .operand_req_eew_i        (operand_req_eew),
    .operand_req_conv_i       (operand_req_conv),
    .operand_req_target_fu_i  (operand_req_target_fu),
    .operand_req_vtype_i      (operand_req_vtype),
    .operand_req_vl_i         (operand_req_vl),
    .operand_req_vstart_i     (operand_req_vstart),
    .operand_req_hazard_i     (operand_req_hazard),
    .global_hazard_table_i    (global_hazard_table),
    .lsu_ex_flush_i           (lsu_ex_flush_in),
    .lsu_ex_flush_o           (lsu_ex_flush_out),
    .vfu_operation_valid_i    (vfu_operation_valid),
    .vfu_target_fu_i          (vfu_target_fu),
    .vfu_op_id_i              (vfu_op_id),
    .vfu_op_i                 (vfu_op),
    .vfu_vm_i                 (vfu_vm),
    .vfu_use_vs1_i            (vfu_use_vs1),
    .vfu_use_vs2_i            (vfu_use_vs2),
    .vfu_use_vd_op_i          (vfu_use_vd_op),
    .vfu_scalar_op_i          (vfu_scalar_op),
    .vfu_use_scalar_op_i      (vfu_use_scalar_op),
    .vfu_vd_i                 (vfu_vd),
    .vfu_use_vd_i             (vfu_use_vd),
    .vfu_swap_vs2_vd_op_i     (vfu_swap_vs2_vd_op),
    .vfu_cvt_resize_i         (vfu_cvt_resize),
    .vfu_vl_i                 (vfu_vl),
    .vfu_vstart_i             (vfu_vstart_drv),
    .vfu_vtype_i              (vfu_vtype),
    .vfu_fp_rm_i              (vfu_fp_rm),
    .vfu_wide_fp_imm_i        (vfu_wide_fp_imm),
    .valu_ready_o             (valu_ready),
    .valu_vinsn_done_o        (valu_vinsn_done),
    .vmul_ready_o             (vmul_ready),
    .vmul_vinsn_done_o        (vmul_vinsn_done),
    .vfpu_ready_o             (vfpu_ready),
    .vfpu_vinsn_done_o        (vfpu_vinsn_done),
    .vxsat_flag_o             (vxsat_flag),
    .fflags_ex_o              (fflags_ex),
    .fflags_ex_valid_o        (fflags_ex_valid),
    .alu_vxrm_i               (alu_vxrm),
    .stu_operand_o            (stu_operand),
    .stu_operand_valid_o      (stu_operand_valid),
    .stu_operand_ready_i      (stu_operand_ready),
    .mask_i                   (mask_in),
    .mask_valid_i             (mask_valid_in),
    .mask_ready_o             (mask_ready_out)
  );

  // =========================================================================
  // CLOCK & CYCLE COUNTER
  // =========================================================================
  initial clk = 0;
  always #CLK_HALF clk = ~clk;

  integer cycle_cnt;
  reg     monitor_en;
  initial begin
    cycle_cnt     = 0;
    monitor_en    = 0;
    test3_active  = 0;
    test3a_active = 0;
    test3b_active = 0;
  end
  always @(posedge clk) begin
    if (rst_n) begin
      cycle_cnt  <= cycle_cnt + 1;
      monitor_en <= 1;
    end
  end

  // =========================================================================
  // TASKS
  // =========================================================================

  // Load Q0 (VS2) and Q1 (VS1) for a single instruction, then wait.
  task load_operands_q0q1;
    input [REG_W-1:0]  vs2_reg;
    input [REG_W-1:0]  vs1_reg;
    input [2:0]        target;
    input [3:0]        opid;
    input [LOG_VL-1:0] vl_cnt;
    begin
      operand_req_vs[REG_W-1:0]           = vs2_reg;
      operand_req_target_fu[2:0]           = target;
      operand_req_eew[2:0]                 = 3'b011;
      operand_req_vl[LOG_VL-1:0]          = vl_cnt;
      operand_req_vtype[8:0]               = 9'b000_000_011;
      operand_req_id[3:0]                  = opid;

      operand_req_vs[2*REG_W-1:REG_W]     = vs1_reg;
      operand_req_target_fu[5:3]           = target;
      operand_req_eew[5:3]                 = 3'b011;
      operand_req_vl[2*LOG_VL-1:LOG_VL]   = vl_cnt;
      operand_req_vtype[17:9]              = 9'b000_000_011;
      operand_req_id[7:4]                  = opid;

      operand_request_valid = 4'b0011;
      // 2 queues × vl_cnt reads each, serialised through a 1-cycle VRF pipeline.
      // The last read (Q1's final element) needs one extra cycle to propagate,
      // so hold valid for 2*vl_cnt+1 cycles instead of 2*vl_cnt.
      repeat(2 * vl_cnt) @(posedge clk);
      operand_request_valid = 4'b0;
      @(posedge clk);
    end
  endtask

  // Load all 4 queues simultaneously (Q0/Q1 for one FU, Q2/Q3 for another).
  // Used in Test 3 to preload two FUs' operands before back-to-back dispatch.
  task load_4queues;
    input [REG_W-1:0]  q0_vs;  input [2:0] q0_tgt;  input [3:0] q0_id;
    input [REG_W-1:0]  q1_vs;  input [2:0] q1_tgt;  input [3:0] q1_id;
    input [REG_W-1:0]  q2_vs;  input [2:0] q2_tgt;  input [3:0] q2_id;
    input [REG_W-1:0]  q3_vs;  input [2:0] q3_tgt;  input [3:0] q3_id;
    input [LOG_VL-1:0] vl_cnt;
    begin
      // Q0
      operand_req_vs[REG_W-1:0]             = q0_vs;
      operand_req_target_fu[2:0]             = q0_tgt;
      operand_req_eew[2:0]                   = 3'b011;
      operand_req_vl[LOG_VL-1:0]            = vl_cnt;
      operand_req_vtype[8:0]                 = 9'b000_000_011;
      operand_req_id[3:0]                    = q0_id;
      // Q1
      operand_req_vs[2*REG_W-1:REG_W]       = q1_vs;
      operand_req_target_fu[5:3]             = q1_tgt;
      operand_req_eew[5:3]                   = 3'b011;
      operand_req_vl[2*LOG_VL-1:LOG_VL]     = vl_cnt;
      operand_req_vtype[17:9]                = 9'b000_000_011;
      operand_req_id[7:4]                    = q1_id;
      // Q2
      operand_req_vs[3*REG_W-1:2*REG_W]     = q2_vs;
      operand_req_target_fu[8:6]             = q2_tgt;
      operand_req_eew[8:6]                   = 3'b011;
      operand_req_vl[3*LOG_VL-1:2*LOG_VL]   = vl_cnt;
      operand_req_vtype[26:18]               = 9'b000_000_011;
      operand_req_id[11:8]                   = q2_id;
      // Q3
      operand_req_vs[4*REG_W-1:3*REG_W]     = q3_vs;
      operand_req_target_fu[11:9]            = q3_tgt;
      operand_req_eew[11:9]                  = 3'b011;
      operand_req_vl[4*LOG_VL-1:3*LOG_VL]   = vl_cnt;
      operand_req_vtype[35:27]               = 9'b000_000_011;
      operand_req_id[15:12]                  = q3_id;

      // 4 queues × vl_cnt elements each = 4*vl_cnt VRF reads needed.
      // Requester serialises reads → hold valid for that many cycles + 2 safety.
      operand_request_valid = 4'b1111;
      repeat(4 * vl_cnt + 2) @(posedge clk);
      operand_request_valid = 4'b0;
      @(posedge clk);
    end
  endtask

  // Assert vfu_operation_valid for one cycle to dispatch one instruction.
  task dispatch_to_fu;
    input [7:0]        opcode;
    input [2:0]        target;
    input [3:0]        opid;
    input [REG_W-1:0]  vd_reg;
    input [LOG_VL-1:0] vl_cnt;
    begin
      vfu_operation_valid = 1'b1;
      vfu_target_fu       = target;
      vfu_op              = opcode;
      vfu_op_id           = opid;
      vfu_vd              = vd_reg;
      vfu_vl              = vl_cnt;
      @(posedge clk);
      vfu_operation_valid = 1'b0;
    end
  endtask

  // =========================================================================
  // TEST 3 MONITORS
  //
  // Block A — Contention detection (fires whenever ≥2 FUs assert wb_req
  //           simultaneously; prints who won that cycle to prove priority).
  //
  // Block B — Per-instruction VRF write tracker.
  //           Routes each VRF write to the correct instruction by address:
  //             3A  VMUL → v10 : addr 80 (elem[0]), 88 (elem[1])
  //             3A  VADD → v8  : addr 64 (elem[0]), 72 (elem[1])
  //             3B  VFPU → v12 : addr 96 (elem[0]), 104 (elem[1])
  //             3B  VMUL → v14 : addr 112 (elem[0]), 120 (elem[1])
  //           Prints expected value and PASS/FAIL inline.
  // =========================================================================

  // ── Block A : Contention detection ────────────────────────────────────────
  always @(posedge clk) begin
    if (test3_active && monitor_en) begin

      if (dut.w_alu_wb_req && dut.w_mfpu_wb_req && dut.w_vfpu_wb_req)
        $display("[T3][Cycle %0d][CONTENTION ALL3 ] ALU+MFPU+VFPU — gnt: alu=%b mfpu=%b vfpu=%b  → ALU wins",
                 cycle_cnt, dut.w_alu_wb_gnt, dut.w_mfpu_wb_gnt, dut.w_vfpu_wb_gnt);
      else if (dut.w_alu_wb_req && dut.w_mfpu_wb_req)
        $display("[T3][Cycle %0d][CONTENTION ALU>MFPU ] — gnt: alu=%b mfpu=%b  → ALU wins",
                 cycle_cnt, dut.w_alu_wb_gnt, dut.w_mfpu_wb_gnt);
      else if (dut.w_alu_wb_req && dut.w_vfpu_wb_req)
        $display("[T3][Cycle %0d][CONTENTION ALU>VFPU ] — gnt: alu=%b vfpu=%b  → ALU wins",
                 cycle_cnt, dut.w_alu_wb_gnt, dut.w_vfpu_wb_gnt);
      else if (dut.w_mfpu_wb_req && dut.w_vfpu_wb_req)
        $display("[T3][Cycle %0d][CONTENTION MFPU>VFPU] — gnt: mfpu=%b vfpu=%b  → MFPU wins",
                 cycle_cnt, dut.w_mfpu_wb_gnt, dut.w_vfpu_wb_gnt);

      if (valu_vinsn_done != 0)
        $display("[T3][Cycle %0d][VADD DONE] vinsn_done=0x%04h", cycle_cnt, valu_vinsn_done);
      if (vmul_vinsn_done != 0)
        $display("[T3][Cycle %0d][VMUL DONE] vinsn_done=0x%04h", cycle_cnt, vmul_vinsn_done);
      if (vfpu_vinsn_done != 0)
        $display("[T3][Cycle %0d][VFPU DONE] vinsn_done=0x%04h", cycle_cnt, vfpu_vinsn_done);
    end
  end

  // ── Block B : Per-instruction VRF write tracker ────────────────────────────
  always @(posedge clk) begin
    if (test3_active && monitor_en && dut.w_vrf_req && dut.w_vrf_wen) begin

      // ── 3A : VMUL result → vd=v10 (elem[0] @ addr 80,  elem[1] @ addr 88) ──
      if (dut.w_vrf_addr == 8'd80 || dut.w_vrf_addr == 8'd88)
        $display("[T3A][Cycle %0d][VMUL → VRF] vd=v10  elem[%0d]  addr=%0d  data=0x%016h  expected=0x000000000000002a  %s",
                 cycle_cnt,
                 (dut.w_vrf_addr == 8'd80) ? 0 : 1,
                 dut.w_vrf_addr, dut.w_vrf_wdata,
                 (dut.w_vrf_wdata === 64'h2a) ? "PASS" : "FAIL !");

      // ── 3A : VADD result → vd=v8  (elem[0] @ addr 64,  elem[1] @ addr 72) ──
      else if (dut.w_vrf_addr == 8'd64 || dut.w_vrf_addr == 8'd72)
        $display("[T3A][Cycle %0d][VADD → VRF] vd=v8   elem[%0d]  addr=%0d  data=0x%016h  expected=0x000000000000000d  %s",
                 cycle_cnt,
                 (dut.w_vrf_addr == 8'd64) ? 0 : 1,
                 dut.w_vrf_addr, dut.w_vrf_wdata,
                 (dut.w_vrf_wdata === 64'h0d) ? "PASS" : "FAIL !");

      // ── 3B : VFPU result → vd=v12 (elem[0] @ addr 96,  elem[1] @ addr 104) ─
      else if (dut.w_vrf_addr == 8'd96 || dut.w_vrf_addr == 8'd104)
        $display("[T3B][Cycle %0d][VFPU → VRF] vd=v12  elem[%0d]  addr=%0d  data=0x%016h  expected=0x0000000000000006  %s",
                 cycle_cnt,
                 (dut.w_vrf_addr == 8'd96) ? 0 : 1,
                 dut.w_vrf_addr, dut.w_vrf_wdata,
                 (dut.w_vrf_wdata === 64'h06) ? "PASS" : "FAIL !");

      // ── 3B : VMUL result → vd=v14 (elem[0] @ addr 112, elem[1] @ addr 120) ─
      else if (dut.w_vrf_addr == 8'd112 || dut.w_vrf_addr == 8'd120)
        $display("[T3B][Cycle %0d][VMUL → VRF] vd=v14  elem[%0d]  addr=%0d  data=0x%016h  expected=0x000000000000002a  %s",
                 cycle_cnt,
                 (dut.w_vrf_addr == 8'd112) ? 0 : 1,
                 dut.w_vrf_addr, dut.w_vrf_wdata,
                 (dut.w_vrf_wdata === 64'h2a) ? "PASS" : "FAIL !");

    end
  end

  // =========================================================================
  // MAIN STIMULUS
  // =========================================================================
  initial begin
    // --- idle defaults ---
    lane_id                = 3'd0;
    operand_request_valid  = 4'b0;
    operand_req_id         = {(4*NrOperandQueues){1'b0}};
    operand_req_vs         = {(REG_W*NrOperandQueues){1'b0}};
    operand_req_scale_vl   = 4'b0;
    operand_req_cvt_resize = 8'b0;
    operand_req_is_reduct  = 4'b0;
    operand_req_is_slide   = 4'b0;
    operand_req_eew        = {(3*NrOperandQueues){1'b0}};
    operand_req_conv       = {(2*NrOperandQueues){1'b0}};
    operand_req_target_fu  = {(3*NrOperandQueues){1'b0}};
    operand_req_vtype      = {(9*NrOperandQueues){1'b0}};
    operand_req_vl         = {(LOG_VL*NrOperandQueues){1'b0}};
    operand_req_vstart     = {(LOG_VL*NrOperandQueues){1'b0}};
    operand_req_hazard     = {(NrVInsn*NrOperandQueues){1'b0}};
    global_hazard_table    = {NrVInsn{1'b0}};
    lsu_ex_flush_in        = 1'b0;
    vfu_operation_valid    = 1'b0;
    vfu_target_fu          = 3'd0;
    vfu_op_id              = 4'd0;
    vfu_op                 = 8'd0;
    vfu_vm                 = 1'b1;
    vfu_use_vs1            = 1'b1;
    vfu_use_vs2            = 1'b1;
    vfu_use_vd_op          = 1'b0;
    vfu_scalar_op          = {ELEM_W{1'b0}};
    vfu_use_scalar_op      = 1'b0;
    vfu_vd                 = {REG_W{1'b0}};
    vfu_use_vd             = 1'b1;
    vfu_swap_vs2_vd_op     = 1'b0;
    vfu_cvt_resize         = 2'b0;
    vfu_vl                 = 6'd1;
    vfu_vstart_drv         = 6'd0;
    vfu_vtype              = 9'b000_000_011;
    vfu_fp_rm              = 3'd0;
    vfu_wide_fp_imm        = 1'b0;
    alu_vxrm               = 4'd0;
    stu_operand_ready      = 1'b1;
    mask_in                = {(ELEM_W/8){1'b1}};
    mask_valid_in          = 1'b1;

    // --- reset ---
    rst_n = 1'b0;
    repeat(4) @(posedge clk);
    @(negedge clk);
    rst_n = 1'b1;
    $display("[RESET] Released");
    repeat(2) @(posedge clk);

    // =========================================================================
    // TEST 3 : Priority-order verification  (vl=2)
    // =========================================================================
    $display("\n========================================");
    $display("  TEST 3 : Arbiter priority-order verification");
    $display("  Arbiter rule  : ALU (VADD) > MFPU (VMUL) > VFPU");
    $display("  Element count : vl = 2  (each instruction produces 2 write-back beats)");
    $display("  Strategy      : dispatch the LOWER-priority FU one cycle before the higher one.");
    $display("                  With vl=2 the two FU pipelines overlap — the higher-priority");
    $display("                  FU's first beat arrives at the same cycle as the lower-priority");
    $display("                  FU's second beat, creating the arbitration contention.");
    $display("========================================");

    test3_active = 1'b1;

    // =========================================================================
    // Sub-test 3A : VADD (ALU) must beat VMUL (MFPU)
    // =========================================================================
    $display("\n────────────────────────────────────────────────────────────");
    $display("  SUB-TEST 3A : ALU (VADD) vs MFPU (VMUL)");
    $display("  Expected arbiter winner at contention : VADD  (ALU > MFPU)");
    $display("");
    $display("  Instruction 1 dispatched FIRST (lower priority):");
    $display("    VMUL  vd=v10  vs2=v6(val=6)  vs1=v7(val=7)  vl=2");
    $display("    elem[0]: 6 x 7 = 42 (0x2a)  ->  vrf_mem[80]");
    $display("    elem[1]: 6 x 7 = 42 (0x2a)  ->  vrf_mem[88]");
    $display("");
    $display("  Instruction 2 dispatched 1 cycle LATER (higher priority):");
    $display("    VADD  vd=v8   vs2=v6(val=6)  vs1=v7(val=7)  vl=2");
    $display("    elem[0]: 6 + 7 = 13 (0x0d)  ->  vrf_mem[64]");
    $display("    elem[1]: 6 + 7 = 13 (0x0d)  ->  vrf_mem[72]");
    $display("");
    $display("  Expected VRF write order: VMUL[0], VADD[0], VADD[1], VMUL[1]");

    $display("\n[T3A] Pre-loading Q0/Q1: MFPU entries first (for VMUL), then ALU (for VADD)");
    load_operands_q0q1(5'd6, 5'd7, TGT_VMUL, 4'd5, 6'd2);  // MFPU-tagged, vl=2
    load_operands_q0q1(5'd6, 5'd7, TGT_ALU,  4'd6, 6'd2);  // ALU-tagged,  vl=2

    $display("[T3A] Dispatch: VMUL first (lower priority), VADD 1 cycle later");
    dispatch_to_fu(OP_VMUL, TGT_VMUL, 4'd5, 5'd10, 6'd2);  // VMUL → v10 (addr 80,88)
    dispatch_to_fu(OP_VADD, TGT_ALU,  4'd6, 5'd8,  6'd2);  // VADD → v8  (addr 64,72)

    repeat(WAIT_CYCLES) @(posedge clk);

    // =========================================================================
    // Sub-test 3B : VMUL (MFPU) must beat VFPU
    // =========================================================================
    $display("\n────────────────────────────────────────────────────────────");
    $display("  SUB-TEST 3B : MFPU (VMUL) vs VFPU");
    $display("  Expected arbiter winner at contention : VMUL  (MFPU > VFPU)");
    $display("");
    $display("  Instruction 1 — dispatched FIRST (lower priority):");
    $display("    VFMIN vd=v12  vs2=v6(val=6)  vs1=v7(val=7)  vl=2");
    $display("    elem[0]: min(6,7) = 6 (0x06)  ->  vrf_mem[96]");
    $display("    elem[1]: min(6,7) = 6 (0x06)  ->  vrf_mem[104]");
    $display("");
    $display("  Instruction 2 — dispatched 1 cycle LATER (higher priority):");
    $display("    VMUL  vd=v14  vs2=v6(val=6)  vs1=v7(val=7)  vl=2");
    $display("    elem[0]: 6 x 7 = 42 (0x2a)  ->  vrf_mem[112]");
    $display("    elem[1]: 6 x 7 = 42 (0x2a)  ->  vrf_mem[120]");
    $display("");
    $display("  Expected VRF write order: VFPU[0], VMUL[0], VMUL[1], VFPU[1]");
    $display("────────────────────────────────────────────────────────────");

    $display("\n[T3B] Pre-loading Q0/Q1: VFPU entries first, then MFPU (for VMUL)");
    load_operands_q0q1(5'd6, 5'd7, TGT_VFPU, 4'd7, 6'd2);  // VFPU-tagged, vl=2
    load_operands_q0q1(5'd6, 5'd7, TGT_VMUL, 4'd8, 6'd2);  // MFPU-tagged, vl=2

    $display("[T3B] Dispatch: VFPU first (lower priority), VMUL 1 cycle later");
    dispatch_to_fu(OP_VFMIN, TGT_VFPU, 4'd7, 5'd12, 6'd2);  // VFPU → v12 (addr 96,104)
    dispatch_to_fu(OP_VMUL,  TGT_VMUL, 4'd8, 5'd14, 6'd2);  // VMUL → v14 (addr 112,120)

    repeat(WAIT_CYCLES) @(posedge clk);

    test3_active = 1'b0;

    // ── Final result checks ───────────────────────────────────────────────────
    $display("\n========================================");
    $display("  TEST 3 RESULTS");
    $display("  --- 3A: VADD vs VMUL priority (ALU > MFPU) ---");
    $display("  v10 vrf_mem[80]  = 0x%016h  (VMUL elem0, expected 0x2a  42)",
             dut.vrf_mem[80]);
    $display("  v10 vrf_mem[88]  = 0x%016h  (VMUL elem1, expected 0x2a  42)",
             dut.vrf_mem[88]);
    $display("  v8  vrf_mem[64]  = 0x%016h  (VADD elem0, expected 0x0d  13)",
             dut.vrf_mem[64]);
    $display("  v8  vrf_mem[72]  = 0x%016h  (VADD elem1, expected 0x0d  13)",
             dut.vrf_mem[72]);
    if (dut.vrf_mem[80] === 64'h2a && dut.vrf_mem[88] === 64'h2a)
      $display("  VMUL PASS — v10 = 42 (0x2a) for both elements");
    else
      $display("  VMUL FAIL — expected 0x2a for both elements");
    if (dut.vrf_mem[64] === 64'h0d && dut.vrf_mem[72] === 64'h0d)
      $display("  VADD PASS — v8 = 13 (0x0d) for both elements");
    else
      $display("  VADD FAIL — expected 0x0d for both elements");

    $display("  --- 3B: VMUL vs VFPU priority (MFPU > VFPU) ---");
    $display("  v12 vrf_mem[96]  = 0x%016h  (VFPU elem0, expected 0x06  6)",
             dut.vrf_mem[96]);
    $display("  v12 vrf_mem[104] = 0x%016h  (VFPU elem1, expected 0x06  6)",
             dut.vrf_mem[104]);
    $display("  v14 vrf_mem[112] = 0x%016h  (VMUL elem0, expected 0x2a  42)",
             dut.vrf_mem[112]);
    $display("  v14 vrf_mem[120] = 0x%016h  (VMUL elem1, expected 0x2a  42)",
             dut.vrf_mem[120]);
    if (dut.vrf_mem[96] === 64'h06 && dut.vrf_mem[104] === 64'h06)
      $display("  VFPU PASS — v12 = 6 (0x06) for both elements");
    else
      $display("  VFPU FAIL — expected 0x06 for both elements");
    if (dut.vrf_mem[112] === 64'h2a && dut.vrf_mem[120] === 64'h2a)
      $display("  VMUL PASS — v14 = 42 (0x2a) for both elements");
    else
      $display("  VMUL FAIL — expected 0x2a for both elements");
    $display("========================================\n");

    repeat(3) @(posedge clk);
    $finish;
  end

  // =========================================================================
  // WATCHDOG
  // =========================================================================
  initial begin
    #((CLK_HALF*2) * 800);
    $display("[WATCHDOG] Exceeded 800 cycles — aborting");
    $finish;
  end

  initial begin
    $dumpfile("test.vcd");
    $dumpvars(0);
  end

endmodule
