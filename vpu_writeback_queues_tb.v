// =============================================================================
// vpu_writeback_queues_tb.v
//
// Tests:
//   T1 : Single entry — ALU result enters main slot, drives wb_req_o correctly
//   T2 : Two back-to-back entries — second goes to spill, spill promotes on grant
//   T3 : Queue full (both slots) — third result gets gnt=0 (FU stalled)
//   T4 : Spill promotion — after main is granted, spill moves to main automatically
//   T5 : Back-to-back grants — both slots drain in consecutive cycles
//   T6 : No grant held — wb_req_o stays asserted until grant arrives
//   T7 : MFPU queue independent of ALU queue — separate FIFOs do not interfere
//   T8 : VFPU queue — correct id/addr/data forwarded to arbiter side
//   T9 : MASKU queue — ID_W=5, verify 5-bit id forwarded correctly
//   T10: Simultaneous push to all 6 queues — all assert wb_req independently
// =============================================================================

`timescale 1ns / 1ps

module vpu_writeback_queues_tb;

  // =========================================================================
  // Parameters (match DUT)
  // =========================================================================
  parameter ADDR_W = 8;
  parameter DATA_W = 64;
  parameter DEPTH  = 2;

  // =========================================================================
  // DUT ports
  // =========================================================================
  reg clk, rst_n;

  // ALU
  reg               alu_result_req_i;
  reg  [3:0]        alu_result_id_i;
  reg  [ADDR_W-1:0] alu_result_addr_i;
  reg  [DATA_W-1:0] alu_result_wdata_i;
  reg  [DATA_W/8-1:0] alu_result_be_i;
  wire              alu_result_gnt_o;
  wire              alu_wb_req_o;
  wire [3:0]        alu_wb_id_o;
  wire [ADDR_W-1:0] alu_wb_addr_o;
  wire [DATA_W-1:0] alu_wb_wdata_o;
  wire [DATA_W/8-1:0] alu_wb_be_o;
  reg               alu_wb_gnt_i;

  // MFPU
  reg               mfpu_result_req_i;
  reg  [3:0]        mfpu_result_id_i;
  reg  [ADDR_W-1:0] mfpu_result_addr_i;
  reg  [DATA_W-1:0] mfpu_result_wdata_i;
  reg  [DATA_W/8-1:0] mfpu_result_be_i;
  wire              mfpu_result_gnt_o;
  wire              mfpu_wb_req_o;
  wire [3:0]        mfpu_wb_id_o;
  wire [ADDR_W-1:0] mfpu_wb_addr_o;
  wire [DATA_W-1:0] mfpu_wb_wdata_o;
  wire [DATA_W/8-1:0] mfpu_wb_be_o;
  reg               mfpu_wb_gnt_i;

  // VFPU
  reg               vfpu_result_req_i;
  reg  [3:0]        vfpu_result_id_i;
  reg  [ADDR_W-1:0] vfpu_result_addr_i;
  reg  [DATA_W-1:0] vfpu_result_wdata_i;
  reg  [DATA_W/8-1:0] vfpu_result_be_i;
  wire              vfpu_result_gnt_o;
  wire              vfpu_wb_req_o;
  wire [3:0]        vfpu_wb_id_o;
  wire [ADDR_W-1:0] vfpu_wb_addr_o;
  wire [DATA_W-1:0] vfpu_wb_wdata_o;
  wire [DATA_W/8-1:0] vfpu_wb_be_o;
  reg               vfpu_wb_gnt_i;

  // MASKU
  reg               masku_result_req_i;
  reg  [4:0]        masku_result_id_i;
  reg  [ADDR_W-1:0] masku_result_addr_i;
  reg  [DATA_W-1:0] masku_result_wdata_i;
  reg  [DATA_W/8-1:0] masku_result_be_i;
  wire              masku_result_gnt_o;
  wire              masku_wb_req_o;
  wire [4:0]        masku_wb_id_o;
  wire [ADDR_W-1:0] masku_wb_addr_o;
  wire [DATA_W-1:0] masku_wb_wdata_o;
  wire [DATA_W/8-1:0] masku_wb_be_o;
  reg               masku_wb_gnt_i;

  // SLDU
  reg               sldu_result_req_i;
  reg  [4:0]        sldu_result_id_i;
  reg  [ADDR_W-1:0] sldu_result_addr_i;
  reg  [DATA_W-1:0] sldu_result_wdata_i;
  reg  [DATA_W/8-1:0] sldu_result_be_i;
  wire              sldu_result_gnt_o;
  wire              sldu_wb_req_o;
  wire [4:0]        sldu_wb_id_o;
  wire [ADDR_W-1:0] sldu_wb_addr_o;
  wire [DATA_W-1:0] sldu_wb_wdata_o;
  wire [DATA_W/8-1:0] sldu_wb_be_o;
  reg               sldu_wb_gnt_i;

  // LDU
  reg               ldu_result_req_i;
  reg  [3:0]        ldu_result_id_i;
  reg  [ADDR_W-1:0] ldu_result_addr_i;
  reg  [DATA_W-1:0] ldu_result_wdata_i;
  reg  [DATA_W/8-1:0] ldu_result_be_i;
  wire              ldu_result_gnt_o;
  wire              ldu_wb_req_o;
  wire [3:0]        ldu_wb_id_o;
  wire [ADDR_W-1:0] ldu_wb_addr_o;
  wire [DATA_W-1:0] ldu_wb_wdata_o;
  wire [DATA_W/8-1:0] ldu_wb_be_o;
  reg               ldu_wb_gnt_i;

  // =========================================================================
  // DUT instantiation
  // =========================================================================
  vpu_writeback_queues #(
    .ADDR_W (ADDR_W),
    .DATA_W (DATA_W),
    .DEPTH  (DEPTH)
  ) dut (
    .clk_i               (clk),
    .rst_ni              (rst_n),
    .alu_result_req_i    (alu_result_req_i),
    .alu_result_id_i     (alu_result_id_i),
    .alu_result_addr_i   (alu_result_addr_i),
    .alu_result_wdata_i  (alu_result_wdata_i),
    .alu_result_be_i     (alu_result_be_i),
    .alu_result_gnt_o    (alu_result_gnt_o),
    .alu_wb_req_o        (alu_wb_req_o),
    .alu_wb_id_o         (alu_wb_id_o),
    .alu_wb_addr_o       (alu_wb_addr_o),
    .alu_wb_wdata_o      (alu_wb_wdata_o),
    .alu_wb_be_o         (alu_wb_be_o),
    .alu_wb_gnt_i        (alu_wb_gnt_i),
    .mfpu_result_req_i   (mfpu_result_req_i),
    .mfpu_result_id_i    (mfpu_result_id_i),
    .mfpu_result_addr_i  (mfpu_result_addr_i),
    .mfpu_result_wdata_i (mfpu_result_wdata_i),
    .mfpu_result_be_i    (mfpu_result_be_i),
    .mfpu_result_gnt_o   (mfpu_result_gnt_o),
    .mfpu_wb_req_o       (mfpu_wb_req_o),
    .mfpu_wb_id_o        (mfpu_wb_id_o),
    .mfpu_wb_addr_o      (mfpu_wb_addr_o),
    .mfpu_wb_wdata_o     (mfpu_wb_wdata_o),
    .mfpu_wb_be_o        (mfpu_wb_be_o),
    .mfpu_wb_gnt_i       (mfpu_wb_gnt_i),
    .vfpu_result_req_i   (vfpu_result_req_i),
    .vfpu_result_id_i    (vfpu_result_id_i),
    .vfpu_result_addr_i  (vfpu_result_addr_i),
    .vfpu_result_wdata_i (vfpu_result_wdata_i),
    .vfpu_result_be_i    (vfpu_result_be_i),
    .vfpu_result_gnt_o   (vfpu_result_gnt_o),
    .vfpu_wb_req_o       (vfpu_wb_req_o),
    .vfpu_wb_id_o        (vfpu_wb_id_o),
    .vfpu_wb_addr_o      (vfpu_wb_addr_o),
    .vfpu_wb_wdata_o     (vfpu_wb_wdata_o),
    .vfpu_wb_be_o        (vfpu_wb_be_o),
    .vfpu_wb_gnt_i       (vfpu_wb_gnt_i),
    .masku_result_req_i  (masku_result_req_i),
    .masku_result_id_i   (masku_result_id_i),
    .masku_result_addr_i (masku_result_addr_i),
    .masku_result_wdata_i(masku_result_wdata_i),
    .masku_result_be_i   (masku_result_be_i),
    .masku_result_gnt_o  (masku_result_gnt_o),
    .masku_wb_req_o      (masku_wb_req_o),
    .masku_wb_id_o       (masku_wb_id_o),
    .masku_wb_addr_o     (masku_wb_addr_o),
    .masku_wb_wdata_o    (masku_wb_wdata_o),
    .masku_wb_be_o       (masku_wb_be_o),
    .masku_wb_gnt_i      (masku_wb_gnt_i),
    .sldu_result_req_i   (sldu_result_req_i),
    .sldu_result_id_i    (sldu_result_id_i),
    .sldu_result_addr_i  (sldu_result_addr_i),
    .sldu_result_wdata_i (sldu_result_wdata_i),
    .sldu_result_be_i    (sldu_result_be_i),
    .sldu_result_gnt_o   (sldu_result_gnt_o),
    .sldu_wb_req_o       (sldu_wb_req_o),
    .sldu_wb_id_o        (sldu_wb_id_o),
    .sldu_wb_addr_o      (sldu_wb_addr_o),
    .sldu_wb_wdata_o     (sldu_wb_wdata_o),
    .sldu_wb_be_o        (sldu_wb_be_o),
    .sldu_wb_gnt_i       (sldu_wb_gnt_i),
    .ldu_result_req_i    (ldu_result_req_i),
    .ldu_result_id_i     (ldu_result_id_i),
    .ldu_result_addr_i   (ldu_result_addr_i),
    .ldu_result_wdata_i  (ldu_result_wdata_i),
    .ldu_result_be_i     (ldu_result_be_i),
    .ldu_result_gnt_o    (ldu_result_gnt_o),
    .ldu_wb_req_o        (ldu_wb_req_o),
    .ldu_wb_id_o         (ldu_wb_id_o),
    .ldu_wb_addr_o       (ldu_wb_addr_o),
    .ldu_wb_wdata_o      (ldu_wb_wdata_o),
    .ldu_wb_be_o         (ldu_wb_be_o),
    .ldu_wb_gnt_i        (ldu_wb_gnt_i)
  );

  // =========================================================================
  // Clock
  // =========================================================================
  initial clk = 0;
  always #5 clk = ~clk;

  // =========================================================================
  // Score tracking
  // =========================================================================
  integer pass_cnt, fail_cnt;

  task check;
    input        cond;
    input [255:0] msg;
    begin
      if (cond) begin
        $display("    PASS: %s", msg);
        pass_cnt = pass_cnt + 1;
      end else begin
        $display("    FAIL: %s", msg);
        fail_cnt = fail_cnt + 1;
      end
    end
  endtask

  // =========================================================================
  // Helper: clear all inputs
  // =========================================================================
  task clear_all;
    begin
      alu_result_req_i   = 0; alu_result_id_i   = 0; alu_result_addr_i   = 0;
      alu_result_wdata_i = 0; alu_result_be_i   = 0; alu_wb_gnt_i        = 0;
      mfpu_result_req_i  = 0; mfpu_result_id_i  = 0; mfpu_result_addr_i  = 0;
      mfpu_result_wdata_i= 0; mfpu_result_be_i  = 0; mfpu_wb_gnt_i       = 0;
      vfpu_result_req_i  = 0; vfpu_result_id_i  = 0; vfpu_result_addr_i  = 0;
      vfpu_result_wdata_i= 0; vfpu_result_be_i  = 0; vfpu_wb_gnt_i       = 0;
      masku_result_req_i = 0; masku_result_id_i = 0; masku_result_addr_i = 0;
      masku_result_wdata_i=0; masku_result_be_i = 0; masku_wb_gnt_i      = 0;
      sldu_result_req_i  = 0; sldu_result_id_i  = 0; sldu_result_addr_i  = 0;
      sldu_result_wdata_i= 0; sldu_result_be_i  = 0; sldu_wb_gnt_i       = 0;
      ldu_result_req_i   = 0; ldu_result_id_i   = 0; ldu_result_addr_i   = 0;
      ldu_result_wdata_i = 0; ldu_result_be_i   = 0; ldu_wb_gnt_i        = 0;
    end
  endtask

  // =========================================================================
  // MAIN TEST SEQUENCE
  // =========================================================================
  initial begin
    pass_cnt = 0; fail_cnt = 0;
    $display("=============================================================");
    $display("  VPU_WRITEBACK_QUEUES Testbench");
    $display("=============================================================");

    clear_all();
    rst_n = 0;
    @(posedge clk); @(posedge clk);
    rst_n = 1;
    @(posedge clk);

    // =================================================================
    // T1: Single ALU entry — enters main slot, wb_req_o asserted,
    //     correct addr/data forwarded to arbiter side
    // =================================================================
    $display("\n--- T1: Single ALU entry into main slot ---");
    clear_all();
    alu_result_req_i   = 1;
    alu_result_id_i    = 4'hA;
    alu_result_addr_i  = 8'h10;
    alu_result_wdata_i = 64'hDEAD_BEEF_CAFE_BABE;
    alu_result_be_i    = 8'hFF;
    @(posedge clk); #1;

    check(alu_result_gnt_o == 1,               "ALU gnt_o=1 (main was empty)");
    check(alu_wb_req_o == 1,                   "alu_wb_req_o=1 (entry in main)");
    check(alu_wb_addr_o  == 8'h10,             "alu_wb_addr_o correct");
    check(alu_wb_wdata_o == 64'hDEAD_BEEF_CAFE_BABE, "alu_wb_wdata_o correct");
    check(alu_wb_id_o    == 4'hA,              "alu_wb_id_o correct");
    alu_result_req_i = 0;
    // Grant it → clear queue
    alu_wb_gnt_i = 1; @(posedge clk); #1;
    alu_wb_gnt_i = 0;
    check(alu_wb_req_o == 0, "alu_wb_req_o=0 after grant (queue empty)");
    @(posedge clk);

    // =================================================================
    // T2: Two back-to-back entries — first to main, second to spill
    // =================================================================
    $display("\n--- T2: Two entries — main + spill both filled ---");
    clear_all();
    // Entry 1
    alu_result_req_i   = 1;
    alu_result_id_i    = 4'h1;
    alu_result_addr_i  = 8'h20;
    alu_result_wdata_i = 64'hAAAA_AAAA_AAAA_AAAA;
    alu_result_be_i    = 8'hFF;
    @(posedge clk); #1;
    check(alu_result_gnt_o == 1, "Entry1: gnt=1 (into main)");
    check(alu_wb_req_o == 1,     "Entry1: wb_req_o=1");

    // Entry 2 (main occupied, goes to spill)
    alu_result_id_i    = 4'h2;
    alu_result_addr_i  = 8'h30;
    alu_result_wdata_i = 64'hBBBB_BBBB_BBBB_BBBB;
    @(posedge clk); #1;
    check(alu_result_gnt_o == 1, "Entry2: gnt=1 (into spill)");
    check(alu_wb_req_o == 1,     "wb_req_o still=1 (main still holds entry1)");
    check(alu_wb_addr_o == 8'h20,"wb_addr_o = entry1 addr (main drives output)");

    alu_result_req_i = 0;
    // Drain both
    alu_wb_gnt_i = 1; @(posedge clk); alu_wb_gnt_i = 0;
    @(posedge clk);

    // =================================================================
    // T3: Queue full — third result gets gnt=0 (FU stalled)
    // =================================================================
    $display("\n--- T3: Queue full — third result stalled ---");
    clear_all();
    // Fill main
    alu_result_req_i=1; alu_result_id_i=4'h1; alu_result_addr_i=8'h10;
    alu_result_wdata_i=64'h1; alu_result_be_i=8'hFF;
    @(posedge clk); #1;
    check(alu_result_gnt_o==1, "Slot1: accepted into main");

    // Fill spill
    alu_result_id_i=4'h2; alu_result_addr_i=8'h20; alu_result_wdata_i=64'h2;
    @(posedge clk); #1;
    check(alu_result_gnt_o==1, "Slot2: accepted into spill");

    // Third result — both slots full, must be stalled
    alu_result_id_i=4'h3; alu_result_addr_i=8'h30; alu_result_wdata_i=64'h3;
    @(posedge clk); #1;
    check(alu_result_gnt_o==0, "Slot3: gnt=0 (queue full, FU stalled)");
    check(alu_wb_req_o==1,     "wb_req_o=1 (main still has entry)");

    alu_result_req_i = 0;
    // Drain both
    alu_wb_gnt_i=1; @(posedge clk); @(posedge clk); alu_wb_gnt_i=0;
    @(posedge clk);

    // =================================================================
    // T4: Spill promotion — after main granted, spill moves to main
    //     Verify output switches to spill's addr/data after grant
    // =================================================================
    $display("\n--- T4: Spill promotes to main after grant ---");
    clear_all();
    alu_result_req_i=1;
    alu_result_id_i=4'h4; alu_result_addr_i=8'h40; alu_result_wdata_i=64'hAAAA; alu_result_be_i=8'hFF;
    @(posedge clk); #1;  // → main

    alu_result_id_i=4'h5; alu_result_addr_i=8'h50; alu_result_wdata_i=64'hBBBB;
    @(posedge clk); #1;  // → spill
    alu_result_req_i = 0;

    check(alu_wb_addr_o == 8'h40, "Before grant: main (addr=0x40) drives output");

    // Grant main → spill should promote
    alu_wb_gnt_i=1; @(posedge clk); #1; alu_wb_gnt_i=0;
    check(alu_wb_req_o  == 1,     "After grant: wb_req_o=1 (spill promoted to main)");
    check(alu_wb_addr_o == 8'h50, "After grant: output now shows spill addr=0x50");
    check(alu_wb_wdata_o== 64'hBBBB, "After grant: output now shows spill data");

    // Drain remaining
    alu_wb_gnt_i=1; @(posedge clk); #1; alu_wb_gnt_i=0;
    check(alu_wb_req_o==0, "After second grant: queue empty");
    @(posedge clk);

    // =================================================================
    // T5: Back-to-back grants drain both slots in 2 consecutive cycles
    // =================================================================
    $display("\n--- T5: Back-to-back grants drain both slots ---");
    clear_all();
    alu_result_req_i=1;
    alu_result_id_i=4'h6; alu_result_addr_i=8'h60; alu_result_wdata_i=64'h6; alu_result_be_i=8'hFF;
    @(posedge clk);
    alu_result_id_i=4'h7; alu_result_addr_i=8'h70; alu_result_wdata_i=64'h7;
    @(posedge clk); alu_result_req_i=0;

    // Grant both consecutive cycles
    alu_wb_gnt_i=1; @(posedge clk); @(posedge clk); #1; alu_wb_gnt_i=0;
    check(alu_wb_req_o==0, "Both slots drained in 2 consecutive grant cycles");
    @(posedge clk);

    // =================================================================
    // T6: No grant held — wb_req_o stays asserted until grant arrives
    //     Grant withheld for 3 cycles, then released
    // =================================================================
    $display("\n--- T6: wb_req_o held until grant (3-cycle delay) ---");
    clear_all();
    alu_result_req_i=1; alu_result_id_i=4'h8; alu_result_addr_i=8'h80;
    alu_result_wdata_i=64'hCAFE; alu_result_be_i=8'hFF;
    @(posedge clk); alu_result_req_i=0;

    // Withhold grant for 3 cycles
    repeat(3) begin
      @(posedge clk); #1;
      check(alu_wb_req_o==1, "wb_req_o=1 while grant withheld");
    end

    // Release grant
    alu_wb_gnt_i=1; @(posedge clk); #1; alu_wb_gnt_i=0;
    check(alu_wb_req_o==0, "wb_req_o=0 after grant released");
    @(posedge clk);

    // =================================================================
    // T7: MFPU queue independent of ALU queue
    //     Push to both simultaneously; verify no cross-contamination
    // =================================================================
    $display("\n--- T7: ALU and MFPU queues independent ---");
    clear_all();
    alu_result_req_i=1;  alu_result_id_i=4'h1;  alu_result_addr_i=8'hAA;
    alu_result_wdata_i=64'hAAAA; alu_result_be_i=8'hFF;
    mfpu_result_req_i=1; mfpu_result_id_i=4'h2; mfpu_result_addr_i=8'hBB;
    mfpu_result_wdata_i=64'hBBBB; mfpu_result_be_i=8'hFF;
    @(posedge clk); #1;

    check(alu_wb_req_o==1  && alu_wb_addr_o==8'hAA,  "ALU queue has its own entry");
    check(mfpu_wb_req_o==1 && mfpu_wb_addr_o==8'hBB, "MFPU queue has its own entry");
    check(alu_wb_wdata_o != mfpu_wb_wdata_o,          "ALU and MFPU data do not alias");

    alu_result_req_i=0; mfpu_result_req_i=0;
    alu_wb_gnt_i=1; mfpu_wb_gnt_i=1;
    @(posedge clk); #1;
    alu_wb_gnt_i=0; mfpu_wb_gnt_i=0;
    check(alu_wb_req_o==0 && mfpu_wb_req_o==0, "Both queues empty after grant");
    @(posedge clk);

    // =================================================================
    // T8: VFPU queue — correct id/addr/data forwarded
    // =================================================================
    $display("\n--- T8: VFPU queue forwarding ---");
    clear_all();
    vfpu_result_req_i=1; vfpu_result_id_i=4'hF; vfpu_result_addr_i=8'hCC;
    vfpu_result_wdata_i=64'hFFFF_0000_FFFF_0000; vfpu_result_be_i=8'hFF;
    @(posedge clk); #1;

    check(vfpu_wb_req_o==1,                          "VFPU wb_req_o=1");
    check(vfpu_wb_id_o==4'hF,                        "VFPU id forwarded correctly");
    check(vfpu_wb_addr_o==8'hCC,                     "VFPU addr forwarded correctly");
    check(vfpu_wb_wdata_o==64'hFFFF_0000_FFFF_0000,  "VFPU data forwarded correctly");

    vfpu_result_req_i=0;
    vfpu_wb_gnt_i=1; @(posedge clk); vfpu_wb_gnt_i=0;
    @(posedge clk);

    // =================================================================
    // T9: MASKU queue — ID_W=5, verify 5-bit id forwarded correctly
    // =================================================================
    $display("\n--- T9: MASKU queue — 5-bit ID ---");
    clear_all();
    masku_result_req_i=1; masku_result_id_i=5'h1F; masku_result_addr_i=8'hDD;
    masku_result_wdata_i=64'h1234_5678_9ABC_DEF0; masku_result_be_i=8'hFF;
    @(posedge clk); #1;

    check(masku_wb_req_o==1,          "MASKU wb_req_o=1");
    check(masku_wb_id_o==5'h1F,       "MASKU 5-bit id=0x1F forwarded correctly");
    check(masku_wb_addr_o==8'hDD,     "MASKU addr forwarded correctly");

    masku_result_req_i=0;
    masku_wb_gnt_i=1; @(posedge clk); masku_wb_gnt_i=0;
    @(posedge clk);

    // =================================================================
    // T10: All 6 queues simultaneously — each asserts wb_req independently
    // =================================================================
    $display("\n--- T10: All 6 queues simultaneously ---");
    clear_all();
    alu_result_req_i=1;  alu_result_id_i=4'h1;  alu_result_addr_i=8'h01; alu_result_wdata_i=64'h1;  alu_result_be_i=8'hFF;
    mfpu_result_req_i=1; mfpu_result_id_i=4'h2; mfpu_result_addr_i=8'h02; mfpu_result_wdata_i=64'h2; mfpu_result_be_i=8'hFF;
    vfpu_result_req_i=1; vfpu_result_id_i=4'h3; vfpu_result_addr_i=8'h03; vfpu_result_wdata_i=64'h3; vfpu_result_be_i=8'hFF;
    masku_result_req_i=1;masku_result_id_i=5'h4; masku_result_addr_i=8'h04;masku_result_wdata_i=64'h4;masku_result_be_i=8'hFF;
    sldu_result_req_i=1; sldu_result_id_i=5'h5;  sldu_result_addr_i=8'h05; sldu_result_wdata_i=64'h5; sldu_result_be_i=8'hFF;
    ldu_result_req_i=1;  ldu_result_id_i=4'h6;  ldu_result_addr_i=8'h06; ldu_result_wdata_i=64'h6;  ldu_result_be_i=8'hFF;
    @(posedge clk); #1;

    check(alu_wb_req_o==1,   "ALU wb_req_o=1");
    check(mfpu_wb_req_o==1,  "MFPU wb_req_o=1");
    check(vfpu_wb_req_o==1,  "VFPU wb_req_o=1");
    check(masku_wb_req_o==1, "MASKU wb_req_o=1");
    check(sldu_wb_req_o==1,  "SLDU wb_req_o=1");
    check(ldu_wb_req_o==1,   "LDU wb_req_o=1");

    // Verify data integrity per queue (no aliasing)
    check(alu_wb_wdata_o==64'h1,  "ALU data=1 (no aliasing)");
    check(mfpu_wb_wdata_o==64'h2, "MFPU data=2 (no aliasing)");
    check(vfpu_wb_wdata_o==64'h3, "VFPU data=3 (no aliasing)");

    // Grant all simultaneously
    alu_result_req_i=0; mfpu_result_req_i=0; vfpu_result_req_i=0;
    masku_result_req_i=0; sldu_result_req_i=0; ldu_result_req_i=0;
    alu_wb_gnt_i=1; mfpu_wb_gnt_i=1; vfpu_wb_gnt_i=1;
    masku_wb_gnt_i=1; sldu_wb_gnt_i=1; ldu_wb_gnt_i=1;
    @(posedge clk); #1;
    alu_wb_gnt_i=0; mfpu_wb_gnt_i=0; vfpu_wb_gnt_i=0;
    masku_wb_gnt_i=0; sldu_wb_gnt_i=0; ldu_wb_gnt_i=0;

    check(alu_wb_req_o==0 && mfpu_wb_req_o==0 && vfpu_wb_req_o==0 &&
          masku_wb_req_o==0 && sldu_wb_req_o==0 && ldu_wb_req_o==0,
          "All queues empty after simultaneous grant");

    // =================================================================
    // Summary
    // =================================================================
    $display("\n=============================================================");
    $display("  RESULTS: %0d passed, %0d failed", pass_cnt, fail_cnt);
    if (fail_cnt == 0)
      $display("  Status: ALL TESTS PASSED");
    else
      $display("  Status: FAILURES DETECTED");
    $display("=============================================================");

    #20; $finish;
  end

endmodule
