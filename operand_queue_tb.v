// =============================================================================
// TESTBENCH: operand_queue_tb.v
//
// Purpose: Verification of operand_queues module
// Test: Push data for VALU, verify data appears on VALU output
//
// =============================================================================

`timescale 1ns / 1ps

module operand_queue_tb;

  parameter QUEUE_DEPTH = 4;

  reg clk;
  reg rst_n;

  reg [63:0] vrf_op_1;
  reg [63:0] vrf_op_2;
  reg [63:0] vrf_op_3;
  reg [7:0]  vrf_mask;
  reg [31:0] scalar_in;
  reg [7:0]  alu_Cin_in;
  reg [4:0]  dest_addr_in;
  reg [2:0]  vfu_dest;
  reg        push_req;

  wire queue_full;

  reg valu_ready;
  reg vmul_ready;
  reg vfpu_ready;
  reg vmask_ready;
  reg vredn_ready;
  reg vmove_ready;

  wire [63:0] valu_A, valu_B, valu_C, valu_Acc;
  wire [7:0]  valu_Cin, valu_mask;
  wire [31:0] valu_scalar_in;
  wire [4:0]  valu_dest_addr;

  wire [63:0] vmul_A, vmul_B, vmul_Acc;
  wire [7:0]  vmul_mask;
  wire [4:0]  vmul_dest_addr;

  wire [63:0] vfpu_A, vfpu_B, vfpu_C;
  wire [7:0]  vfpu_mask;
  wire [4:0]  vfpu_dest_addr;

  wire [63:0] vmask_A, vmask_B;
  wire [7:0]  vmask_mask;
  wire [4:0]  vmask_dest_addr;

  wire [63:0] vredn_A;
  wire [7:0]  vredn_mask;
  wire [4:0]  vredn_dest_addr;

  wire [63:0] vmove_A;
  wire [31:0] vmove_scalar_in;
  wire [7:0]  vmove_mask;
  wire [4:0]  vmove_dest_addr;

  operand_queues #(
    .QUEUE_DEPTH (QUEUE_DEPTH)
  ) dut (
    .clk             (clk),
    .rst_n           (rst_n),
    .vrf_op_1        (vrf_op_1),
    .vrf_op_2        (vrf_op_2),
    .vrf_op_3        (vrf_op_3),
    .vrf_mask        (vrf_mask),
    .scalar_in       (scalar_in),
    .alu_Cin_in      (alu_Cin_in),
    .dest_addr_in    (dest_addr_in),
    .vfu_dest        (vfu_dest),
    .push_req        (push_req),
    .queue_full      (queue_full),
    .valu_ready      (valu_ready),
    .vmul_ready      (vmul_ready),
    .vfpu_ready      (vfpu_ready),
    .vmask_ready     (vmask_ready),
    .vredn_ready     (vredn_ready),
    .vmove_ready     (vmove_ready),
    .valu_A          (valu_A),
    .valu_B          (valu_B),
    .valu_C          (valu_C),
    .valu_Acc        (valu_Acc),
    .valu_Cin        (valu_Cin),
    .valu_mask       (valu_mask),
    .valu_scalar_in  (valu_scalar_in),
    .valu_dest_addr  (valu_dest_addr),
    .vmul_A          (vmul_A),
    .vmul_B          (vmul_B),
    .vmul_Acc        (vmul_Acc),
    .vmul_mask       (vmul_mask),
    .vmul_dest_addr  (vmul_dest_addr),
    .vfpu_A          (vfpu_A),
    .vfpu_B          (vfpu_B),
    .vfpu_C          (vfpu_C),
    .vfpu_mask       (vfpu_mask),
    .vfpu_dest_addr  (vfpu_dest_addr),
    .vmask_A         (vmask_A),
    .vmask_B         (vmask_B),
    .vmask_mask      (vmask_mask),
    .vmask_dest_addr (vmask_dest_addr),
    .vredn_A         (vredn_A),
    .vredn_mask      (vredn_mask),
    .vredn_dest_addr (vredn_dest_addr),
    .vmove_A         (vmove_A),
    .vmove_scalar_in (vmove_scalar_in),
    .vmove_mask      (vmove_mask),
    .vmove_dest_addr (vmove_dest_addr)
  );

  initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;
  end

  integer test_pass;
  integer test_fail;

  initial begin
    test_pass = 0;
    test_fail = 0;

    $display("=============================================================");
    $display("  OPERAND_QUEUES Testbench - SANITY CHECK");
    $display("=============================================================");
    $display("");

    rst_n = 1'b0;
    push_req = 1'b0;
    valu_ready = 1'b0;
    vmul_ready = 1'b0;
    vfpu_ready = 1'b0;
    vmask_ready = 1'b0;
    vredn_ready = 1'b0;
    vmove_ready = 1'b0;

    @(posedge clk);
    @(posedge clk);
    rst_n = 1'b1;
    @(posedge clk);

    $display("TEST 1: Push data to VALU queue");
    $display("");

    $display("[Step 1] Setting up operands for VALU...");
    vrf_op_1 = 64'h0000_0000_0000_0005;
    vrf_op_2 = 64'h0000_0000_0000_0003;
    vrf_op_3 = 64'h0;
    vrf_mask = 8'hFF;
    scalar_in = 32'h0;
    alu_Cin_in = 8'h0;
    dest_addr_in = 5'h00;
    vfu_dest = 3'h1;

    $display("  vrf_op_1:      0x%016X", vrf_op_1);
    $display("  vrf_op_2:      0x%016X", vrf_op_2);
    $display("  vrf_mask:      0x%02X", vrf_mask);
    $display("  dest_addr:     0x%02X", dest_addr_in);
    $display("  vfu_dest:      VALU (1)");
    $display("");

    $display("[Step 2] Asserting push_req...");
    push_req = 1'b1;
    @(posedge clk);
    push_req = 1'b0;

    $display("  Push request sent");
    $display("");

    @(posedge clk);
    @(posedge clk);

    $display("[Step 3] Verifying VALU output data...");
    
    if (valu_A == 64'h0000_0000_0000_0005) begin
      $display("  valu_A correct: 0x%016X", valu_A);
      test_pass = test_pass + 1;
    end else begin
      $display("  valu_A incorrect: Got 0x%016X, expected 0x0000_0000_0000_0005", valu_A);
      test_fail = test_fail + 1;
    end

    if (valu_B == 64'h0000_0000_0000_0003) begin
      $display("  valu_B correct: 0x%016X", valu_B);
      test_pass = test_pass + 1;
    end else begin
      $display("  valu_B incorrect: Got 0x%016X, expected 0x0000_0000_0000_0003", valu_B);
      test_fail = test_fail + 1;
    end

    if (valu_mask == 8'hFF) begin
      $display("  valu_mask correct: 0x%02X", valu_mask);
      test_pass = test_pass + 1;
    end else begin
      $display("  valu_mask incorrect: Got 0x%02X, expected 0xFF", valu_mask);
      test_fail = test_fail + 1;
    end

    if (valu_dest_addr == 5'h00) begin
      $display("  valu_dest_addr correct: 0x%02X", valu_dest_addr);
      test_pass = test_pass + 1;
    end else begin
      $display("  valu_dest_addr incorrect: Got 0x%02X, expected 0x00", valu_dest_addr);
      test_fail = test_fail + 1;
    end

    $display("");

    $display("=============================================================");
    $display("  SANITY CHECK RESULTS");
    $display("=============================================================");
    $display("Tests Passed: %d", test_pass);
    $display("Tests Failed: %d", test_fail);
    
    if (test_fail == 0) begin
      $display("Status: SANITY CHECK PASSED");
    end else begin
      $display("Status: SANITY CHECK FAILED");
    end
    
    $display("=============================================================");
    $display("");

    $finish;
  end

endmodule
