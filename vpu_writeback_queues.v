// =============================================================================
// vpu_writeback_queues.v
// Module: vpu_writeback_queues
//
// Description:
//   Wrapper that instantiates one vpu_writeback_queue per functional unit.
//   Sits between the FUs and the operand requester, decoupling each FU's
//   result output from VRF write-port availability.
//
//   One depth-2 FIFO per FU:
//     WBQ0: ALU   — ID_W=4
//     WBQ1: MFPU  — ID_W=4
//     WBQ2: VFPU  — ID_W=4
//     WBQ3: MASKU — ID_W=5
//     WBQ4: SLDU  — ID_W=5
//     WBQ5: LDU   — ID_W=4
//
//   Each queue has:
//     - Input  side: FU drives result_req; queue grants if not full
//     - Output side: queue drives result_req to operand requester;
//                    operand requester grants when VRF write port is free
//
//   The FU is never stalled at the cycle it produces a result (depth-2 absorbs
//   back-to-back results). Only when both FIFO slots are occupied does the FU
//   have to wait.
// =============================================================================

module vpu_writeback_queues #(
  parameter ADDR_W = 8,    // VRF byte address width
  parameter DATA_W = 64,   // Element width
  parameter DEPTH  = 2     // FIFO depth per queue
)(
  input  wire clk_i,
  input  wire rst_ni,

  // ===========================================================================
  // ALU — ID_W = 4
  // ===========================================================================

  // From ALU (FU side input)
  input  wire         alu_result_req_i,
  input  wire [3:0]   alu_result_id_i,
  input  wire [ADDR_W-1:0]   alu_result_addr_i,
  input  wire [DATA_W-1:0]   alu_result_wdata_i,
  input  wire [DATA_W/8-1:0] alu_result_be_i,
  output wire         alu_result_gnt_o,         // to ALU: queue has space

  // To operand requester (arbiter side output)
  output wire         alu_wb_req_o,
  output wire [3:0]   alu_wb_id_o,
  output wire [ADDR_W-1:0]   alu_wb_addr_o,
  output wire [DATA_W-1:0]   alu_wb_wdata_o,
  output wire [DATA_W/8-1:0] alu_wb_be_o,
  input  wire         alu_wb_gnt_i,             // from requester: VRF port granted

  // ===========================================================================
  // MFPU — ID_W = 4
  // ===========================================================================
  input  wire         mfpu_result_req_i,
  input  wire [3:0]   mfpu_result_id_i,
  input  wire [ADDR_W-1:0]   mfpu_result_addr_i,
  input  wire [DATA_W-1:0]   mfpu_result_wdata_i,
  input  wire [DATA_W/8-1:0] mfpu_result_be_i,
  output wire         mfpu_result_gnt_o,

  output wire         mfpu_wb_req_o,
  output wire [3:0]   mfpu_wb_id_o,
  output wire [ADDR_W-1:0]   mfpu_wb_addr_o,
  output wire [DATA_W-1:0]   mfpu_wb_wdata_o,
  output wire [DATA_W/8-1:0] mfpu_wb_be_o,
  input  wire         mfpu_wb_gnt_i,

  // ===========================================================================
  // VFPU — ID_W = 4
  // ===========================================================================
  input  wire         vfpu_result_req_i,
  input  wire [3:0]   vfpu_result_id_i,
  input  wire [ADDR_W-1:0]   vfpu_result_addr_i,
  input  wire [DATA_W-1:0]   vfpu_result_wdata_i,
  input  wire [DATA_W/8-1:0] vfpu_result_be_i,
  output wire         vfpu_result_gnt_o,

  output wire         vfpu_wb_req_o,
  output wire [3:0]   vfpu_wb_id_o,
  output wire [ADDR_W-1:0]   vfpu_wb_addr_o,
  output wire [DATA_W-1:0]   vfpu_wb_wdata_o,
  output wire [DATA_W/8-1:0] vfpu_wb_be_o,
  input  wire         vfpu_wb_gnt_i,

  // ===========================================================================
  // MASKU — ID_W = 5
  // ===========================================================================
  input  wire         masku_result_req_i,
  input  wire [4:0]   masku_result_id_i,
  input  wire [ADDR_W-1:0]   masku_result_addr_i,
  input  wire [DATA_W-1:0]   masku_result_wdata_i,
  input  wire [DATA_W/8-1:0] masku_result_be_i,
  output wire         masku_result_gnt_o,

  output wire         masku_wb_req_o,
  output wire [4:0]   masku_wb_id_o,
  output wire [ADDR_W-1:0]   masku_wb_addr_o,
  output wire [DATA_W-1:0]   masku_wb_wdata_o,
  output wire [DATA_W/8-1:0] masku_wb_be_o,
  input  wire         masku_wb_gnt_i,

  // ===========================================================================
  // SLDU — ID_W = 5
  // ===========================================================================
  input  wire         sldu_result_req_i,
  input  wire [4:0]   sldu_result_id_i,
  input  wire [ADDR_W-1:0]   sldu_result_addr_i,
  input  wire [DATA_W-1:0]   sldu_result_wdata_i,
  input  wire [DATA_W/8-1:0] sldu_result_be_i,
  output wire         sldu_result_gnt_o,

  output wire         sldu_wb_req_o,
  output wire [4:0]   sldu_wb_id_o,
  output wire [ADDR_W-1:0]   sldu_wb_addr_o,
  output wire [DATA_W-1:0]   sldu_wb_wdata_o,
  output wire [DATA_W/8-1:0] sldu_wb_be_o,
  input  wire         sldu_wb_gnt_i,

  // ===========================================================================
  // LDU — ID_W = 4
  // ===========================================================================
  input  wire         ldu_result_req_i,
  input  wire [3:0]   ldu_result_id_i,
  input  wire [ADDR_W-1:0]   ldu_result_addr_i,
  input  wire [DATA_W-1:0]   ldu_result_wdata_i,
  input  wire [DATA_W/8-1:0] ldu_result_be_i,
  output wire         ldu_result_gnt_o,

  output wire         ldu_wb_req_o,
  output wire [3:0]   ldu_wb_id_o,
  output wire [ADDR_W-1:0]   ldu_wb_addr_o,
  output wire [DATA_W-1:0]   ldu_wb_wdata_o,
  output wire [DATA_W/8-1:0] ldu_wb_be_o,
  input  wire         ldu_wb_gnt_i
);

  // ===========================================================================
  // WBQ0: ALU
  // ===========================================================================
  vpu_writeback_queue #(
    .ID_W   (4),
    .ADDR_W (ADDR_W),
    .DATA_W (DATA_W),
    .DEPTH  (DEPTH),
    .FU_ID  (0)
  ) u_wbq_alu (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .writeback_req_i    (alu_result_req_i),
    .writeback_id_i     (alu_result_id_i),
    .writeback_addr_i   (alu_result_addr_i),
    .writeback_wdata_i  (alu_result_wdata_i),
    .writeback_be_i     (alu_result_be_i),
    .writeback_req_gnt_o(alu_result_gnt_o),
    .writeback_req_o    (alu_wb_req_o),
    .writeback_id_o     (alu_wb_id_o),
    .writeback_addr_o   (alu_wb_addr_o),
    .writeback_wdata_o  (alu_wb_wdata_o),
    .writeback_be_o     (alu_wb_be_o),
    .writeback_req_gnt_i(alu_wb_gnt_i)
  );

  // ===========================================================================
  // WBQ1: MFPU
  // ===========================================================================
  vpu_writeback_queue #(
    .ID_W   (4),
    .ADDR_W (ADDR_W),
    .DATA_W (DATA_W),
    .DEPTH  (DEPTH),
    .FU_ID  (1)
  ) u_wbq_mfpu (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .writeback_req_i    (mfpu_result_req_i),
    .writeback_id_i     (mfpu_result_id_i),
    .writeback_addr_i   (mfpu_result_addr_i),
    .writeback_wdata_i  (mfpu_result_wdata_i),
    .writeback_be_i     (mfpu_result_be_i),
    .writeback_req_gnt_o(mfpu_result_gnt_o),
    .writeback_req_o    (mfpu_wb_req_o),
    .writeback_id_o     (mfpu_wb_id_o),
    .writeback_addr_o   (mfpu_wb_addr_o),
    .writeback_wdata_o  (mfpu_wb_wdata_o),
    .writeback_be_o     (mfpu_wb_be_o),
    .writeback_req_gnt_i(mfpu_wb_gnt_i)
  );

  // ===========================================================================
  // WBQ2: VFPU
  // ===========================================================================
  vpu_writeback_queue #(
    .ID_W   (4),
    .ADDR_W (ADDR_W),
    .DATA_W (DATA_W),
    .DEPTH  (DEPTH),
    .FU_ID  (2)
  ) u_wbq_vfpu (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .writeback_req_i    (vfpu_result_req_i),
    .writeback_id_i     (vfpu_result_id_i),
    .writeback_addr_i   (vfpu_result_addr_i),
    .writeback_wdata_i  (vfpu_result_wdata_i),
    .writeback_be_i     (vfpu_result_be_i),
    .writeback_req_gnt_o(vfpu_result_gnt_o),
    .writeback_req_o    (vfpu_wb_req_o),
    .writeback_id_o     (vfpu_wb_id_o),
    .writeback_addr_o   (vfpu_wb_addr_o),
    .writeback_wdata_o  (vfpu_wb_wdata_o),
    .writeback_be_o     (vfpu_wb_be_o),
    .writeback_req_gnt_i(vfpu_wb_gnt_i)
  );

  // ===========================================================================
  // WBQ3: MASKU (ID_W=5)
  // ===========================================================================
  vpu_writeback_queue #(
    .ID_W   (5),
    .ADDR_W (ADDR_W),
    .DATA_W (DATA_W),
    .DEPTH  (DEPTH)
  ) u_wbq_masku (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .writeback_req_i    (masku_result_req_i),
    .writeback_id_i     (masku_result_id_i),
    .writeback_addr_i   (masku_result_addr_i),
    .writeback_wdata_i  (masku_result_wdata_i),
    .writeback_be_i     (masku_result_be_i),
    .writeback_req_gnt_o(masku_result_gnt_o),
    .writeback_req_o    (masku_wb_req_o),
    .writeback_id_o     (masku_wb_id_o),
    .writeback_addr_o   (masku_wb_addr_o),
    .writeback_wdata_o  (masku_wb_wdata_o),
    .writeback_be_o     (masku_wb_be_o),
    .writeback_req_gnt_i(masku_wb_gnt_i)
  );

  // ===========================================================================
  // WBQ4: SLDU (ID_W=5)
  // ===========================================================================
  vpu_writeback_queue #(
    .ID_W   (5),
    .ADDR_W (ADDR_W),
    .DATA_W (DATA_W),
    .DEPTH  (DEPTH)
  ) u_wbq_sldu (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .writeback_req_i    (sldu_result_req_i),
    .writeback_id_i     (sldu_result_id_i),
    .writeback_addr_i   (sldu_result_addr_i),
    .writeback_wdata_i  (sldu_result_wdata_i),
    .writeback_be_i     (sldu_result_be_i),
    .writeback_req_gnt_o(sldu_result_gnt_o),
    .writeback_req_o    (sldu_wb_req_o),
    .writeback_id_o     (sldu_wb_id_o),
    .writeback_addr_o   (sldu_wb_addr_o),
    .writeback_wdata_o  (sldu_wb_wdata_o),
    .writeback_be_o     (sldu_wb_be_o),
    .writeback_req_gnt_i(sldu_wb_gnt_i)
  );

  // ===========================================================================
  // WBQ5: LDU
  // ===========================================================================
  vpu_writeback_queue #(
    .ID_W   (4),
    .ADDR_W (ADDR_W),
    .DATA_W (DATA_W),
    .DEPTH  (DEPTH)
  ) u_wbq_ldu (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .writeback_req_i    (ldu_result_req_i),
    .writeback_id_i     (ldu_result_id_i),
    .writeback_addr_i   (ldu_result_addr_i),
    .writeback_wdata_i  (ldu_result_wdata_i),
    .writeback_be_i     (ldu_result_be_i),
    .writeback_req_gnt_o(ldu_result_gnt_o),
    .writeback_req_o    (ldu_wb_req_o),
    .writeback_id_o     (ldu_wb_id_o),
    .writeback_addr_o   (ldu_wb_addr_o),
    .writeback_wdata_o  (ldu_wb_wdata_o),
    .writeback_be_o     (ldu_wb_be_o),
    .writeback_req_gnt_i(ldu_wb_gnt_i)
  );

endmodule
