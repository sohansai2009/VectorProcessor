// =============================================================================
// TESTBENCH: vpu_operand_queues_tb.v
//
// Purpose: Standalone verification of vpu_operand_queues.
//
// What is being verified:
//   1. Correct routing — data tagged for ALU reaches alu_operand_o with
//      valid=1; all other FU valid outputs remain 0 for the same entry.
//   2. Backpressure — if the target FU holds ready=0, the FIFO does NOT
//      dequeue (read pointer does not advance; valid stays asserted).
//   3. Handshake — FIFO dequeues exactly when valid && ready both asserted.
//   4. All target_fu tags exercised: ALU, MFPU, VFPU, STU, SLDU, MASK.
//   5. Sequential routing — two back-to-back entries for different FUs
//      dispatch to the correct outputs in order.
//
// How the DUT is stimulated (mimicking operand_requester behaviour):
//   - operand_issued_i[q]   : pulsed for one cycle to trigger a FIFO write
//   - operand_valid_i[q]    : held high during the issued pulse (VRF data ready)
//   - operand_i[q]          : the 64-bit element value for that queue
//   - opqueue_cmd_target_fu_i[q]: the routing tag (ALU/MFPU/VFPU/STU/SLDU/MASK)
//   - <fu>_operand_ready_i  : driven by the testbench to simulate FU accept/stall
//
// Tests:
//   T1: ALU routing  — Q0=VS2, Q1=VS1 → alu_operand_o, valid=1; others=0
//   T2: ALU backpressure — ready held low, then released; verify stall+release
//   T3: MFPU routing — Q0/Q1/Q2 → mfpu_operand_o  (3-operand)
//   T4: VFPU routing — Q0/Q1/Q2 → vfpu_operand_o  (3-operand)
//   T5: STU  routing — Q3        → stu_operand_o
//   T6: SLDU routing — Q3        → sldu_addrgen_operand_o
//   T7: MASK routing — Q0 + Q3   → mask_operand_o  (2-operand)
//   T8: Sequential routing — ALU entry followed by VFPU entry in same queue;
//       verify they dispatch in order to the correct FUs
//
// =============================================================================

`timescale 1ns / 1ps

module vpu_operand_queues_tb;

  // =========================================================================
  // PARAMETERS
  // =========================================================================
  parameter NrLanes         = 8;
  parameter NrOperandQueues = 4;
  parameter ELEM_W          = 64;
  parameter LOG_VL          = 6;

  // =========================================================================
  // TARGET_FU ENCODINGS (must match DUT)
  // =========================================================================
  localparam TARGET_FU_ALU  = 3'd0;
  localparam TARGET_FU_MFPU = 3'd1;
  localparam TARGET_FU_VFPU = 3'd2;
  localparam TARGET_FU_MASK = 3'd3;
  localparam TARGET_FU_SLDU = 3'd4;
  localparam TARGET_FU_STU  = 3'd5;

  // =========================================================================
  // CLOCK & RESET
  // =========================================================================
  reg clk;
  reg rst_n;

  initial clk = 1'b0;
  always #5 clk = ~clk;

  // =========================================================================
  // DUT SIGNALS
  // =========================================================================
  reg  [2:0]                          lane_id_i;

  // VRF data inputs (4 queues × 64-bit)
  reg  [NrOperandQueues*ELEM_W-1:0]   operand_i;
  reg  [NrOperandQueues-1:0]          operand_valid_i;
  reg  [NrOperandQueues-1:0]          operand_issued_i;
  wire [NrOperandQueues-1:0]          operand_queue_ready_o;

  // Operand queue command interface
  reg  [NrOperandQueues*4-1:0]        opqueue_cmd_id_i;
  reg  [NrOperandQueues*3-1:0]        opqueue_cmd_eew_i;
  reg  [NrOperandQueues*LOG_VL-1:0]   opqueue_cmd_elem_count_i;
  reg  [NrOperandQueues*2-1:0]        opqueue_cmd_conv_i;
  reg  [NrOperandQueues*2-1:0]        opqueue_cmd_ntr_red_i;
  reg  [NrOperandQueues-1:0]          opqueue_cmd_is_reduct_i;
  reg  [NrOperandQueues*3-1:0]        opqueue_cmd_target_fu_i;
  reg  [NrOperandQueues-1:0]          opqueue_cmd_valid_i;

  // LSU flush
  reg                                 lsu_ex_flush_i;
  wire                                lsu_ex_flush_o;

  // ALU outputs
  wire [2*ELEM_W-1:0]                 alu_operand_o;
  wire [1:0]                          alu_operand_valid_o;
  reg  [1:0]                          alu_operand_ready_i;

  // MFPU outputs
  wire [3*ELEM_W-1:0]                 mfpu_operand_o;
  wire [2:0]                          mfpu_operand_valid_o;
  reg  [2:0]                          mfpu_operand_ready_i;

  // VFPU outputs
  wire [3*ELEM_W-1:0]                 vfpu_operand_o;
  wire [2:0]                          vfpu_operand_valid_o;
  reg  [2:0]                          vfpu_operand_ready_i;

  // STU output
  wire [ELEM_W-1:0]                   stu_operand_o;
  wire                                stu_operand_valid_o;
  reg                                 stu_operand_ready_i;

  // SLDU/ADDRGEN output
  wire [ELEM_W-1:0]                   sldu_addrgen_operand_o;
  wire [2:0]                          sldu_addrgen_operand_target_fu_o;
  wire                                sldu_addrgen_operand_valid_o;
  reg                                 sldu_addrgen_operand_ready_i;

  // MASK output
  wire [2*ELEM_W-1:0]                 mask_operand_o;
  wire [1:0]                          mask_operand_valid_o;
  reg  [1:0]                          mask_operand_ready_i;

  // =========================================================================
  // DUT INSTANTIATION
  // =========================================================================
  vpu_operand_queues #(
    .NrLanes         (NrLanes),
    .NrOperandQueues (NrOperandQueues),
    .ELEM_W          (ELEM_W),
    .LOG_VL          (LOG_VL)
  ) dut (
    .clk_i                           (clk),
    .rst_ni                          (rst_n),
    .lane_id_i                       (lane_id_i),
    .operand_i                       (operand_i),
    .operand_valid_i                 (operand_valid_i),
    .operand_issued_i                (operand_issued_i),
    .operand_queue_ready_o           (operand_queue_ready_o),
    .opqueue_cmd_id_i                (opqueue_cmd_id_i),
    .opqueue_cmd_eew_i               (opqueue_cmd_eew_i),
    .opqueue_cmd_elem_count_i        (opqueue_cmd_elem_count_i),
    .opqueue_cmd_conv_i              (opqueue_cmd_conv_i),
    .opqueue_cmd_ntr_red_i           (opqueue_cmd_ntr_red_i),
    .opqueue_cmd_is_reduct_i         (opqueue_cmd_is_reduct_i),
    .opqueue_cmd_target_fu_i         (opqueue_cmd_target_fu_i),
    .opqueue_cmd_valid_i             (opqueue_cmd_valid_i),
    .lsu_ex_flush_i                  (lsu_ex_flush_i),
    .lsu_ex_flush_o                  (lsu_ex_flush_o),
    .alu_operand_o                   (alu_operand_o),
    .alu_operand_valid_o             (alu_operand_valid_o),
    .alu_operand_ready_i             (alu_operand_ready_i),
    .mfpu_operand_o                  (mfpu_operand_o),
    .mfpu_operand_valid_o            (mfpu_operand_valid_o),
    .mfpu_operand_ready_i            (mfpu_operand_ready_i),
    .vfpu_operand_o                  (vfpu_operand_o),
    .vfpu_operand_valid_o            (vfpu_operand_valid_o),
    .vfpu_operand_ready_i            (vfpu_operand_ready_i),
    .stu_operand_o                   (stu_operand_o),
    .stu_operand_valid_o             (stu_operand_valid_o),
    .stu_operand_ready_i             (stu_operand_ready_i),
    .sldu_addrgen_operand_o          (sldu_addrgen_operand_o),
    .sldu_addrgen_operand_target_fu_o(sldu_addrgen_operand_target_fu_o),
    .sldu_addrgen_operand_valid_o    (sldu_addrgen_operand_valid_o),
    .sldu_addrgen_operand_ready_i    (sldu_addrgen_operand_ready_i),
    .mask_operand_o                  (mask_operand_o),
    .mask_operand_valid_o            (mask_operand_valid_o),
    .mask_operand_ready_i            (mask_operand_ready_i)
  );

  // =========================================================================
  // VCD DUMP
  // =========================================================================
  initial begin
    $dumpfile("vpu_operand_queues_tb.vcd");
    $dumpvars(0, vpu_operand_queues_tb);
  end

  // =========================================================================
  // TEST COUNTERS
  // =========================================================================
  integer test_pass;
  integer test_fail;

  // =========================================================================
  // HELPER TASKS
  // =========================================================================

  // reset_dut: full reset, all inputs to safe defaults
  task reset_dut;
    begin
      rst_n                    = 1'b0;
      lane_id_i                = 3'd0;
      operand_i                = '0;
      operand_valid_i          = 4'b0000;
      operand_issued_i         = 4'b0000;
      opqueue_cmd_id_i         = '0;
      opqueue_cmd_eew_i        = '0;
      opqueue_cmd_elem_count_i = '0;
      opqueue_cmd_conv_i       = '0;
      opqueue_cmd_ntr_red_i    = '0;
      opqueue_cmd_is_reduct_i  = 4'b0000;
      opqueue_cmd_target_fu_i  = '0;
      opqueue_cmd_valid_i      = 4'b0000;
      lsu_ex_flush_i           = 1'b0;
      alu_operand_ready_i      = 2'b11;   // FUs idle → ready by default
      mfpu_operand_ready_i     = 3'b111;
      vfpu_operand_ready_i     = 3'b111;
      stu_operand_ready_i      = 1'b1;
      sldu_addrgen_operand_ready_i = 1'b0;
      mask_operand_ready_i     = 2'b11;
      @(posedge clk);
      @(posedge clk);
      rst_n = 1'b1;
      @(posedge clk);
    end
  endtask

  // enqueue_operand: push one element into queue[q] with the given target_fu and data.
  // Mimics operand_requester asserting issued + command for one cycle.
  task enqueue_operand;
    input integer      q;
    input [2:0]        target_fu;
    input [ELEM_W-1:0] data;
    begin
      operand_i[q*ELEM_W +: ELEM_W]         = data;
      operand_valid_i[q]                     = 1'b1;
      operand_issued_i[q]                    = 1'b1;
      opqueue_cmd_target_fu_i[q*3 +: 3]     = target_fu;
      opqueue_cmd_valid_i[q]                 = 1'b1;
      opqueue_cmd_eew_i[q*3 +: 3]           = 3'd3;   // 64-bit
      opqueue_cmd_elem_count_i[q*LOG_VL +: LOG_VL] = 6'd1;
      @(posedge clk);
      operand_issued_i[q]  = 1'b0;
      operand_valid_i[q]   = 1'b0;
      opqueue_cmd_valid_i[q] = 1'b0;
    end
  endtask

  // wait_for_valid: wait until a specific output valid bit goes high (with timeout)
  task wait_for_valid;
    input reg   valid_bit;
    output reg  timed_out;
    integer     timeout;
    begin
      timed_out = 0;
      timeout   = 0;
      while (valid_bit == 1'b0 && timeout < 50) begin
        @(posedge clk);
        timeout = timeout + 1;
      end
      if (timeout >= 50) timed_out = 1;
    end
  endtask

  // check: compare got vs expected, print pass/fail
  task check;
    input [ELEM_W-1:0]  got;
    input [ELEM_W-1:0]  expected;
    input [80*8-1:0]    name;
    begin
      if (got === expected) begin
        $display("[PASS] %s: got 0x%016X", name, got);
        test_pass = test_pass + 1;
      end else begin
        $display("[FAIL] %s: got 0x%016X  expected 0x%016X", name, got, expected);
        test_fail = test_fail + 1;
      end
    end
  endtask

  // check_zero: verify a valid bit is 0 (no false routing)
  task check_zero;
    input       got;
    input [80*8-1:0] name;
    begin
      if (got === 1'b0) begin
        $display("[PASS] %s: valid=0 (correctly not routed)", name);
        test_pass = test_pass + 1;
      end else begin
        $display("[FAIL] %s: valid=1 (unexpected routing)", name);
        test_fail = test_fail + 1;
      end
    end
  endtask

  // =========================================================================
  // MAIN TEST SEQUENCE
  // =========================================================================
  initial begin
    test_pass = 0;
    test_fail = 0;

    $display("");
    $display("=============================================================================");
    $display("  VPU_OPERAND_QUEUES STANDALONE TESTBENCH");
    $display("=============================================================================");
    $display("");

    reset_dut();

    // -----------------------------------------------------------------------
    // T1: ALU ROUTING
    //   Push VS2=0xAAAA into Q0, VS1=0x5555 into Q1, both tagged ALU.
    //   Expect: alu_operand_valid_o = 2'b11
    //           alu_operand_o[0]    = 0xAAAA (VS2)
    //           alu_operand_o[1]    = 0x5555 (VS1)
    //           mfpu/vfpu/stu valid = 0 (no false routing)
    // -----------------------------------------------------------------------
    $display("-----------------------------------------------------------");
    $display("[T1] ALU ROUTING: Q0=VS2(0xAAAA), Q1=VS1(0x5555) -> ALU");
    $display("-----------------------------------------------------------");
    begin : t1
      reg timed_out;

      enqueue_operand(0, TARGET_FU_ALU, 64'h0000_0000_0000_AAAA);
      enqueue_operand(1, TARGET_FU_ALU, 64'h0000_0000_0000_5555);

      // Wait for both valid bits to appear
      @(posedge clk);
      wait_for_valid(alu_operand_valid_o[0], timed_out);
      if (timed_out) begin
        $display("[FAIL] T1: TIMEOUT waiting for alu_operand_valid_o[0]");
        test_fail = test_fail + 1;
      end else begin
        // Check data routed correctly
        check(alu_operand_o[ELEM_W-1:0],       64'h0000_0000_0000_AAAA, "T1: alu_op[0] VS2");
        check(alu_operand_o[2*ELEM_W-1:ELEM_W], 64'h0000_0000_0000_5555, "T1: alu_op[1] VS1");
        // Verify no false routing to other FUs
        check_zero(mfpu_operand_valid_o[0], "T1: mfpu_valid[0] must be 0");
        check_zero(vfpu_operand_valid_o[0], "T1: vfpu_valid[0] must be 0");
        check_zero(stu_operand_valid_o,     "T1: stu_valid must be 0");
      end

      // Accept (grant) the ALU operands
      alu_operand_ready_i = 2'b11;
      @(posedge clk);
      @(posedge clk);
    end

    @(posedge clk); @(posedge clk);

    // -----------------------------------------------------------------------
    // T2: ALU BACKPRESSURE
    //   Push Q0+Q1 tagged ALU, but hold alu_operand_ready_i = 0 for 3 cycles.
    //   Verify valid stays asserted (FIFO stalls).
    //   Then release ready and verify data is correctly consumed.
    // -----------------------------------------------------------------------
    $display("");
    $display("-----------------------------------------------------------");
    $display("[T2] ALU BACKPRESSURE: ready=0 for 3 cycles, then release");
    $display("-----------------------------------------------------------");
    begin : t2
      reg timed_out;

      // Stall the ALU
      alu_operand_ready_i = 2'b00;

      enqueue_operand(0, TARGET_FU_ALU, 64'h0000_0000_0000_1234);
      enqueue_operand(1, TARGET_FU_ALU, 64'h0000_0000_0000_5678);

      @(posedge clk);
      wait_for_valid(alu_operand_valid_o[0], timed_out);

      if (timed_out) begin
        $display("[FAIL] T2: TIMEOUT waiting for alu_operand_valid_o[0] during stall");
        test_fail = test_fail + 1;
      end else begin
        // Hold for 3 more cycles - valid must stay high
        @(posedge clk);
        check_zero(~alu_operand_valid_o[0], "T2: valid stays 1 during stall (cycle +1)");
        @(posedge clk);
        check_zero(~alu_operand_valid_o[0], "T2: valid stays 1 during stall (cycle +2)");
        @(posedge clk);
        check_zero(~alu_operand_valid_o[0], "T2: valid stays 1 during stall (cycle +3)");

        // Release ready
        alu_operand_ready_i = 2'b11;
        @(posedge clk);

        // Verify data was correct at point of release
        check(alu_operand_o[ELEM_W-1:0],        64'h0000_0000_0000_1234, "T2: alu_op[0] after release");
        check(alu_operand_o[2*ELEM_W-1:ELEM_W],  64'h0000_0000_0000_5678, "T2: alu_op[1] after release");
        @(posedge clk);
      end

      alu_operand_ready_i = 2'b11;
    end

    @(posedge clk); @(posedge clk);

    // -----------------------------------------------------------------------
    // T3: MFPU ROUTING (3-operand)
    //   Q0=0xAA00, Q1=0x00BB, Q2=0x00CC, all tagged MFPU.
    //   Expect mfpu_operand_valid_o = 3'b111, correct data on all 3 outputs.
    //   ALU and VFPU valid must remain 0.
    // -----------------------------------------------------------------------
    $display("");
    $display("-----------------------------------------------------------");
    $display("[T3] MFPU ROUTING: Q0/Q1/Q2 -> mfpu_operand_o (3-operand)");
    $display("-----------------------------------------------------------");
    begin : t3
      reg timed_out;

      enqueue_operand(0, TARGET_FU_MFPU, 64'h0000_0000_0000_AA00);
      enqueue_operand(1, TARGET_FU_MFPU, 64'h0000_0000_0000_00BB);
      enqueue_operand(2, TARGET_FU_MFPU, 64'h0000_0000_0000_00CC);

      @(posedge clk);
      wait_for_valid(mfpu_operand_valid_o[0], timed_out);

      if (timed_out) begin
        $display("[FAIL] T3: TIMEOUT waiting for mfpu_operand_valid_o[0]");
        test_fail = test_fail + 1;
      end else begin
        check(mfpu_operand_o[ELEM_W-1:0],         64'h0000_0000_0000_AA00, "T3: mfpu_op[0] VS2");
        check(mfpu_operand_o[2*ELEM_W-1:ELEM_W],  64'h0000_0000_0000_00BB, "T3: mfpu_op[1] VS1");
        check(mfpu_operand_o[3*ELEM_W-1:2*ELEM_W],64'h0000_0000_0000_00CC, "T3: mfpu_op[2] VD");
        check_zero(alu_operand_valid_o[0],  "T3: alu_valid[0] must be 0");
        check_zero(vfpu_operand_valid_o[0], "T3: vfpu_valid[0] must be 0");
      end

      mfpu_operand_ready_i = 3'b111;
      @(posedge clk);
      @(posedge clk);
    end

    @(posedge clk); @(posedge clk);

    // -----------------------------------------------------------------------
    // T4: VFPU ROUTING (3-operand)
    //   Q0=0x1111, Q1=0x2222, Q2=0x3333, all tagged VFPU.
    //   Expect vfpu_operand_valid_o = 3'b111, correct data.
    //   MFPU and ALU valid must remain 0.
    // -----------------------------------------------------------------------
    $display("");
    $display("-----------------------------------------------------------");
    $display("[T4] VFPU ROUTING: Q0/Q1/Q2 -> vfpu_operand_o (3-operand)");
    $display("-----------------------------------------------------------");
    begin : t4
      reg timed_out;

      enqueue_operand(0, TARGET_FU_VFPU, 64'h0000_0000_0000_1111);
      enqueue_operand(1, TARGET_FU_VFPU, 64'h0000_0000_0000_2222);
      enqueue_operand(2, TARGET_FU_VFPU, 64'h0000_0000_0000_3333);

      @(posedge clk);
      wait_for_valid(vfpu_operand_valid_o[0], timed_out);

      if (timed_out) begin
        $display("[FAIL] T4: TIMEOUT waiting for vfpu_operand_valid_o[0]");
        test_fail = test_fail + 1;
      end else begin
        check(vfpu_operand_o[ELEM_W-1:0],         64'h0000_0000_0000_1111, "T4: vfpu_op[0] VS2");
        check(vfpu_operand_o[2*ELEM_W-1:ELEM_W],  64'h0000_0000_0000_2222, "T4: vfpu_op[1] VS1");
        check(vfpu_operand_o[3*ELEM_W-1:2*ELEM_W],64'h0000_0000_0000_3333, "T4: vfpu_op[2] VD");
        check_zero(alu_operand_valid_o[0],  "T4: alu_valid[0]  must be 0");
        check_zero(mfpu_operand_valid_o[0], "T4: mfpu_valid[0] must be 0");
      end

      vfpu_operand_ready_i = 3'b111;
      @(posedge clk);
      @(posedge clk);
    end

    @(posedge clk); @(posedge clk);

    // -----------------------------------------------------------------------
    // T5: STU ROUTING
    //   Q3=0xDEAD tagged STU.
    //   Expect stu_operand_valid_o=1, stu_operand_o=0xDEAD.
    //   SLDU valid must remain 0 (different tag).
    // -----------------------------------------------------------------------
    $display("");
    $display("-----------------------------------------------------------");
    $display("[T5] STU ROUTING: Q3 -> stu_operand_o");
    $display("-----------------------------------------------------------");
    begin : t5
      reg timed_out;

      enqueue_operand(3, TARGET_FU_STU, 64'h0000_0000_0000_DEAD);

      @(posedge clk);
      wait_for_valid(stu_operand_valid_o, timed_out);

      if (timed_out) begin
        $display("[FAIL] T5: TIMEOUT waiting for stu_operand_valid_o");
        test_fail = test_fail + 1;
      end else begin
        check(stu_operand_o, 64'h0000_0000_0000_DEAD, "T5: stu_operand_o");
        check_zero(sldu_addrgen_operand_valid_o, "T5: sldu_valid must be 0");
      end

      stu_operand_ready_i = 1'b1;
      @(posedge clk);
      @(posedge clk);
    end

    @(posedge clk); @(posedge clk);

    // -----------------------------------------------------------------------
    // T6: SLDU ROUTING
    //   Q3=0xBEEF tagged SLDU.
    //   Expect sldu_addrgen_operand_valid_o=1, data=0xBEEF,
    //   target_fu tag on the output = TARGET_FU_SLDU.
    //   STU valid must remain 0.
    // -----------------------------------------------------------------------
    $display("");
    $display("-----------------------------------------------------------");
    $display("[T6] SLDU ROUTING: Q3 -> sldu_addrgen_operand_o");
    $display("-----------------------------------------------------------");
    begin : t6
      reg timed_out;

      sldu_addrgen_operand_ready_i = 1'b0;  // stall first
      enqueue_operand(3, TARGET_FU_SLDU, 64'h0000_0000_0000_BEEF);

      @(posedge clk);
      wait_for_valid(sldu_addrgen_operand_valid_o, timed_out);

      if (timed_out) begin
        $display("[FAIL] T6: TIMEOUT waiting for sldu_addrgen_operand_valid_o");
        test_fail = test_fail + 1;
      end else begin
        check(sldu_addrgen_operand_o, 64'h0000_0000_0000_BEEF, "T6: sldu_operand_o");
        // target_fu tag must be forwarded to the output
        if (sldu_addrgen_operand_target_fu_o === TARGET_FU_SLDU) begin
          $display("[PASS] T6: sldu_target_fu_o correctly = SLDU (%0d)", TARGET_FU_SLDU);
          test_pass = test_pass + 1;
        end else begin
          $display("[FAIL] T6: sldu_target_fu_o = %0d  expected %0d",
                   sldu_addrgen_operand_target_fu_o, TARGET_FU_SLDU);
          test_fail = test_fail + 1;
        end
        check_zero(stu_operand_valid_o, "T6: stu_valid must be 0");
      end

      sldu_addrgen_operand_ready_i = 1'b1;
      @(posedge clk);
      @(posedge clk);
    end

    @(posedge clk); @(posedge clk);

    // -----------------------------------------------------------------------
    // T7: MASK ROUTING (2-operand)
    //   Q0=0xF0F0 tagged MASK (VS2 data), Q3=0x0F0F tagged MASK (mask reg).
    //   Expect mask_operand_valid_o = 2'b11,
    //          mask_operand_o[0]    = 0xF0F0
    //          mask_operand_o[1]    = 0x0F0F
    // -----------------------------------------------------------------------
    $display("");
    $display("-----------------------------------------------------------");
    $display("[T7] MASK ROUTING: Q0+Q3 -> mask_operand_o");
    $display("-----------------------------------------------------------");
    begin : t7
      reg timed_out;

      enqueue_operand(0, TARGET_FU_MASK, 64'h0000_0000_0000_F0F0);
      enqueue_operand(3, TARGET_FU_MASK, 64'h0000_0000_0000_0F0F);

      @(posedge clk);
      wait_for_valid(mask_operand_valid_o[0], timed_out);

      if (timed_out) begin
        $display("[FAIL] T7: TIMEOUT waiting for mask_operand_valid_o[0]");
        test_fail = test_fail + 1;
      end else begin
        check(mask_operand_o[ELEM_W-1:0],       64'h0000_0000_0000_F0F0, "T7: mask_op[0] VS2");
        check(mask_operand_o[2*ELEM_W-1:ELEM_W], 64'h0000_0000_0000_0F0F, "T7: mask_op[1] MASK");
        check_zero(alu_operand_valid_o[0], "T7: alu_valid must be 0");
      end

      mask_operand_ready_i = 2'b11;
      @(posedge clk);
      @(posedge clk);
    end

    @(posedge clk); @(posedge clk);

    // -----------------------------------------------------------------------
    // T8: SEQUENTIAL ROUTING (two entries, different FUs, same queue)
    //   Push ALU entry into Q0 first, then a VFPU entry into Q0.
    //   The ALU entry must dispatch to alu_operand_o first.
    //   After the ALU accepts it, the VFPU entry must appear on vfpu_operand_o.
    //   Verifies that the FIFO respects order and tag-based routing.
    // -----------------------------------------------------------------------
    $display("");
    $display("-----------------------------------------------------------");
    $display("[T8] SEQUENTIAL ROUTING: Q0 ALU(0xABCD) then VFPU(0x1234)");
    $display("-----------------------------------------------------------");
    begin : t8
      reg timed_out;

      // Block VFPU ready so the second entry does not get consumed prematurely
      vfpu_operand_ready_i = 3'b000;

      // Enqueue ALU entry first
      enqueue_operand(0, TARGET_FU_ALU, 64'h0000_0000_0000_ABCD);
      // Also push the paired Q1 operand for ALU so alu_dequeue can fire
      enqueue_operand(1, TARGET_FU_ALU, 64'h0000_0000_0000_0000);

      @(posedge clk);
      wait_for_valid(alu_operand_valid_o[0], timed_out);

      if (timed_out) begin
        $display("[FAIL] T8: TIMEOUT waiting for first ALU entry on Q0");
        test_fail = test_fail + 1;
      end else begin
        check(alu_operand_o[ELEM_W-1:0], 64'h0000_0000_0000_ABCD, "T8: ALU entry appears first on Q0");
        // VFPU must not be valid yet (entry not in queue yet, or tagged ALU)
        check_zero(vfpu_operand_valid_o[0], "T8: vfpu_valid=0 before ALU consumed");

        // Accept the ALU entry → FIFO advances to next entry
        alu_operand_ready_i = 2'b11;
        @(posedge clk);
        alu_operand_ready_i = 2'b11;

        // Now push the VFPU entry into Q0
        enqueue_operand(0, TARGET_FU_VFPU, 64'h0000_0000_0000_1234);
        enqueue_operand(1, TARGET_FU_VFPU, 64'h0000_0000_0000_5678);
        enqueue_operand(2, TARGET_FU_VFPU, 64'h0000_0000_0000_9ABC);

        @(posedge clk);
        // Release VFPU ready so we can check the output
        vfpu_operand_ready_i = 3'b000;
        wait_for_valid(vfpu_operand_valid_o[0], timed_out);

        if (timed_out) begin
          $display("[FAIL] T8: TIMEOUT waiting for VFPU entry on Q0");
          test_fail = test_fail + 1;
        end else begin
          check(vfpu_operand_o[ELEM_W-1:0],         64'h0000_0000_0000_1234, "T8: VFPU entry Q0 after ALU consumed");
          check(vfpu_operand_o[2*ELEM_W-1:ELEM_W],  64'h0000_0000_0000_5678, "T8: VFPU entry Q1");
          check(vfpu_operand_o[3*ELEM_W-1:2*ELEM_W],64'h0000_0000_0000_9ABC, "T8: VFPU entry Q2");
          check_zero(alu_operand_valid_o[0], "T8: alu_valid=0 after ALU consumed");
        end

        vfpu_operand_ready_i = 3'b111;
        @(posedge clk);
        @(posedge clk);
      end
    end

    @(posedge clk); @(posedge clk);

    // =========================================================================
    // TEST SUMMARY
    // =========================================================================
    $display("");
    $display("=============================================================================");
    $display("  TEST SUMMARY");
    $display("=============================================================================");
    $display("  Passed: %0d", test_pass);
    $display("  Failed: %0d", test_fail);
    $display("  Total:  %0d", test_pass + test_fail);
    $display("");
    if (test_fail == 0)
      $display("  ALL TESTS PASSED");
    else
      $display("  SOME TESTS FAILED - Review output above");
    $display("=============================================================================");
    $display("");

    $finish;
  end

  // Global timeout
  initial begin
    #200000;
    $display("ERROR: SIMULATION TIMEOUT");
    $finish;
  end

endmodule
