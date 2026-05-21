// =============================================================================
// lane_wrapper.v  —  Core path verification (VALU + VMUL + VFPU only)
//
// Purpose:
//   Verify that operand_queues, writeback_queues, operand_requester, VRF
//   and the three functional units (VALU, VMUL, VFPU) work correctly together.
//   SLDU and MASKU are excluded from this version and will be added later.
//
// Write path:
//   FU commit  →  vpu_writeback_queues  →  vpu_operand_requester  →  VRF
//
// Read path:
//   Lane Sequencer  →  vpu_operand_requester  →  VRF  →  vpu_operand_queues  →  FU
//
// Lane sequencer is external — its signals are top-level inputs here.
// =============================================================================

`timescale 1ns/1ps

module lane_wrapper #(
  parameter NrLanes         = 8,
  parameter NrVInsn         = 16,
  parameter ELEM_W          = 64,
  parameter LOG_VL          = 6,
  parameter REG_W           = 5,
  parameter ADDR_W          = 8,
  parameter NrOperandQueues = 4,
  parameter VRF_DEPTH       = 256
)(
  input  wire        clk_i,
  input  wire        rst_ni,
  input  wire [2:0]  lane_id_i,
 
  // =========================================================================
  // Lane Sequencer → Operand Requester  (read-path requests)
  // =========================================================================
  input  wire [NrOperandQueues-1:0]              operand_request_valid_i,
  output wire [NrOperandQueues-1:0]              operand_request_ready_o,
  input  wire [4*NrOperandQueues-1:0]             operand_req_id_i,
  input  wire [REG_W*NrOperandQueues-1:0]        operand_req_vs_i,
  input  wire [NrOperandQueues-1:0]              operand_req_scale_vl_i,
  input  wire [2*NrOperandQueues-1:0]            operand_req_cvt_resize_i,
  input  wire [NrOperandQueues-1:0]              operand_req_is_reduct_i,
  input  wire [NrOperandQueues-1:0]              operand_req_is_slide_i,
  input  wire [3*NrOperandQueues-1:0]            operand_req_eew_i,
  input  wire [2*NrOperandQueues-1:0]            operand_req_conv_i,
  input  wire [3*NrOperandQueues-1:0]            operand_req_target_fu_i,
  input  wire [9*NrOperandQueues-1:0]            operand_req_vtype_i,
  input  wire [LOG_VL*NrOperandQueues-1:0]       operand_req_vl_i,
  input  wire [LOG_VL*NrOperandQueues-1:0]       operand_req_vstart_i,
  input  wire [NrVInsn*NrOperandQueues-1:0]      operand_req_hazard_i,
  input  wire [NrVInsn-1:0]                      global_hazard_table_i,
  input  wire                                    lsu_ex_flush_i,
  output wire                                    lsu_ex_flush_o,

  // =========================================================================
  // Lane Sequencer → Execution Units  (FU dispatch)
  // =========================================================================
  input  wire                                    vfu_operation_valid_i,
  input  wire [2:0]                              vfu_target_fu_i,   // 0=VALU 1=VMUL 2=VFPU
  input  wire [3:0]                              vfu_op_id_i,
  input  wire [7:0]                              vfu_op_i,
  input  wire                                    vfu_vm_i,
  input  wire                                    vfu_use_vs1_i,
  input  wire                                    vfu_use_vs2_i,
  input  wire                                    vfu_use_vd_op_i,
  input  wire [ELEM_W-1:0]                       vfu_scalar_op_i,
  input  wire                                    vfu_use_scalar_op_i,
  input  wire [REG_W-1:0]                        vfu_vd_i,
  input  wire                                    vfu_use_vd_i,
  input  wire                                    vfu_swap_vs2_vd_op_i,
  input  wire [1:0]                              vfu_cvt_resize_i,
  input  wire [LOG_VL-1:0]                       vfu_vl_i,
  input  wire [LOG_VL-1:0]                       vfu_vstart_i,
  input  wire [8:0]                              vfu_vtype_i,
  input  wire [2:0]                              vfu_fp_rm_i,
  input  wire                                    vfu_wide_fp_imm_i,

  // FU status back to lane sequencer
  output wire                                    valu_ready_o,
  output wire [NrVInsn-1:0]                      valu_vinsn_done_o,
  output wire                                    vmul_ready_o,
  output wire [NrVInsn-1:0]                      vmul_vinsn_done_o,
  output wire                                    vfpu_ready_o,
  output wire [NrVInsn-1:0]                      vfpu_vinsn_done_o,
  output wire                                    vxsat_flag_o,
  output wire [4:0]                              fflags_ex_o,
  output wire                                    fflags_ex_valid_o,
  input  wire [3:0]                              alu_vxrm_i,

  // =========================================================================
  // Store Unit operand output  (from operand_queues)
  // =========================================================================
  output wire [ELEM_W-1:0]                       stu_operand_o,
  output wire                                    stu_operand_valid_o,
  input  wire                                    stu_operand_ready_i,

  // Runtime mask for FUs
  input  wire [ELEM_W/8-1:0]                     mask_i,
  input  wire                                    mask_valid_i,
  output wire                                    mask_ready_o
);

  // =========================================================================
  // INTERNAL WIRES
  // =========================================================================

  // --- Per-FU operation valid (decoded from vfu_target_fu_i) ---
  wire w_valu_op_valid = vfu_operation_valid_i && (vfu_target_fu_i == 3'd0);
  wire w_vmul_op_valid = vfu_operation_valid_i && (vfu_target_fu_i == 3'd1);
  wire w_vfpu_op_valid = vfu_operation_valid_i && (vfu_target_fu_i == 3'd2);

  // --- Operand Requester → VRF  (shared read+write bus) ---
  wire                w_vrf_req;
  wire [ADDR_W-1:0]   w_vrf_addr;
  wire                w_vrf_wen;
  wire [ELEM_W-1:0]   w_vrf_wdata;
  wire [ELEM_W/8-1:0] w_vrf_be;

  // --- VRF → Operand Queues  (1-cycle read latency) ---
  wire [ELEM_W-1:0]   w_vrf_operand;
  wire                w_vrf_operand_valid;

  // --- Operand Requester → Operand Queues  (cmd metadata) ---
  wire [NrOperandQueues-1:0]        w_operand_issued;
  wire [NrOperandQueues-1:0]        w_operand_queue_ready;
  wire [4*NrOperandQueues-1:0]      w_opqueue_cmd_id;
  wire [3*NrOperandQueues-1:0]      w_opqueue_cmd_eew;
  wire [LOG_VL*NrOperandQueues-1:0] w_opqueue_cmd_elem_count;
  wire [2*NrOperandQueues-1:0]      w_opqueue_cmd_conv;
  wire [2*NrOperandQueues-1:0]      w_opqueue_cmd_ntr_red;
  wire [NrOperandQueues-1:0]        w_opqueue_cmd_is_reduct;
  wire [3*NrOperandQueues-1:0]      w_opqueue_cmd_target_fu;
  wire [NrOperandQueues-1:0]        w_opqueue_cmd_valid;

  // --- Operand Queues → FUs ---
  wire [2*ELEM_W-1:0] w_valu_operand;
  wire [1:0]          w_valu_operand_valid;
  wire [1:0]          w_valu_operand_ready;

  wire [3*ELEM_W-1:0] w_vmul_operand;
  wire [2:0]          w_vmul_operand_valid;
  wire [2:0]          w_vmul_operand_ready;

  wire [3*ELEM_W-1:0] w_vfpu_operand;
  wire [2:0]          w_vfpu_operand_valid;
  wire [2:0]          w_vfpu_operand_ready;

  // --- FU → WBQ  (FU-side) ---
  wire                w_valu_result_req;
  wire [3:0]          w_valu_result_id;
  wire [ADDR_W-1:0]   w_valu_result_addr;
  wire [ELEM_W-1:0]   w_valu_result_wdata;
  wire [ELEM_W/8-1:0] w_valu_result_be;
  wire                w_valu_result_gnt;

  wire                w_vmul_result_req;
  wire [3:0]          w_vmul_result_id;
  wire [ADDR_W-1:0]   w_vmul_result_addr;
  wire [ELEM_W-1:0]   w_vmul_result_wdata;
  wire [ELEM_W/8-1:0] w_vmul_result_be;
  wire                w_vmul_result_gnt;

  wire                w_vfpu_result_req;
  wire [3:0]          w_vfpu_result_id;
  wire [ADDR_W-1:0]   w_vfpu_result_addr;
  wire [ELEM_W-1:0]   w_vfpu_result_wdata;
  wire [ELEM_W/8-1:0] w_vfpu_result_be;
  wire                w_vfpu_result_gnt;

  // --- WBQ → Operand Requester  (arbiter-side) ---
  wire                w_alu_wb_req;
  wire [3:0]          w_alu_wb_id;
  wire [ADDR_W-1:0]   w_alu_wb_addr;
  wire [ELEM_W-1:0]   w_alu_wb_wdata;
  wire [ELEM_W/8-1:0] w_alu_wb_be;
  wire                w_alu_wb_gnt;

  wire                w_mfpu_wb_req;
  wire [3:0]          w_mfpu_wb_id;
  wire [ADDR_W-1:0]   w_mfpu_wb_addr;
  wire [ELEM_W-1:0]   w_mfpu_wb_wdata;
  wire [ELEM_W/8-1:0] w_mfpu_wb_be;
  wire                w_mfpu_wb_gnt;

  wire                w_vfpu_wb_req;
  wire [3:0]          w_vfpu_wb_id;
  wire [ADDR_W-1:0]   w_vfpu_wb_addr;
  wire [ELEM_W-1:0]   w_vfpu_wb_wdata;
  wire [ELEM_W/8-1:0] w_vfpu_wb_be;
  wire                w_vfpu_wb_gnt;

  // Reduction stubs
  wire w_valu_red_complete, w_valu_red_req_valid, w_valu_red_ready;

  // =========================================================================
  // 1. VRF  (synchronous SRAM placeholder — 1-cycle read latency)
  // =========================================================================
  reg [ELEM_W-1:0] vrf_mem [0:VRF_DEPTH-1];

  initial begin
    $readmemh("vrf_init.hex", vrf_mem);
  end

  reg              w_vrf_operand_valid_r;
  reg [ELEM_W-1:0] w_vrf_operand_r;

   //the below seqential block will update the vrf with the result from the functional unit.
  // w_vrf_req will be '1' for both read(from lane_sequencer) and write(from functional_unit)
  //w_vrf_wen will be '1'for write operations (from functional unit)

  always @(posedge clk_i) begin
    if (w_vrf_req && w_vrf_wen) begin
      $display("[VRF][WRITE] addr=0x%02h  w_vrf_wdata=0x%016h  be=%08b  vrf_mem[addr]_before=0x%016h",
               w_vrf_addr, w_vrf_wdata, w_vrf_be, vrf_mem[w_vrf_addr]);
      if (w_vrf_be[0]) vrf_mem[w_vrf_addr][7:0]   <= w_vrf_wdata[7:0];
      if (w_vrf_be[1]) vrf_mem[w_vrf_addr][15:8]  <= w_vrf_wdata[15:8];
      if (w_vrf_be[2]) vrf_mem[w_vrf_addr][23:16] <= w_vrf_wdata[23:16];
      if (w_vrf_be[3]) vrf_mem[w_vrf_addr][31:24] <= w_vrf_wdata[31:24];
      if (w_vrf_be[4]) vrf_mem[w_vrf_addr][39:32] <= w_vrf_wdata[39:32];
      if (w_vrf_be[5]) vrf_mem[w_vrf_addr][47:40] <= w_vrf_wdata[47:40];
      if (w_vrf_be[6]) vrf_mem[w_vrf_addr][55:48] <= w_vrf_wdata[55:48];
      if (w_vrf_be[7]) vrf_mem[w_vrf_addr][63:56] <= w_vrf_wdata[63:56];
    end
    w_vrf_operand_r       <= vrf_mem[w_vrf_addr];
    w_vrf_operand_valid_r <= w_vrf_req && !w_vrf_wen;
  end

  assign w_vrf_operand       = w_vrf_operand_r;
  assign w_vrf_operand_valid = w_vrf_operand_valid_r;

  // Debug: monitor VRF read bus and output register
  always @(posedge clk_i) begin
    if (w_vrf_req && !w_vrf_wen)
      $display("[VRF][READ]  addr=0x%02h  vrf_mem[addr]=0x%016h  -> w_vrf_operand_r(next)=0x%016h",
               w_vrf_addr, vrf_mem[w_vrf_addr], vrf_mem[w_vrf_addr]);
    if (w_vrf_operand_valid_r)
      $display("[VRF][OUT]   w_vrf_operand_r=0x%016h  (this is what operand_queues receive)",
               w_vrf_operand_r);
  end

  // =========================================================================
  // 2. OPERAND REQUESTER
  //    Read path : lane_seqr sends operand_request → reads VRF → feeds opqueues
  //    Write path: picks highest-priority wb_req (ALU>MFPU>VFPU), drives VRF write
  //    MASKU / SLDU / LDU result ports tied to 0 (not active in this version)
  // =========================================================================
  vpu_operand_requester #(
    .NrLanes         (NrLanes),
    .NrBanks         (1),
    .NrOperandQueues (NrOperandQueues),
    .NrVInsn         (NrVInsn),
    .ELEM_W          (ELEM_W),
    .ADDR_W          (ADDR_W),
    .LOG_VL          (LOG_VL)
  ) i_operand_requester (
    .clk_i                    (clk_i),
    .rst_ni                   (rst_ni),
    .global_hazard_table_i    (global_hazard_table_i),

    // Read path
    .operand_request_valid_i  (operand_request_valid_i),
    .operand_request_ready_o  (operand_request_ready_o),
    .operand_req_id_i         (operand_req_id_i),
    .operand_req_vs_i         (operand_req_vs_i),
    .operand_req_scale_vl_i   (operand_req_scale_vl_i),
    .operand_req_cvt_resize_i (operand_req_cvt_resize_i),
    .operand_req_is_reduct_i  (operand_req_is_reduct_i),
    .operand_req_is_slide_i   (operand_req_is_slide_i),
    .operand_req_eew_i        (operand_req_eew_i),
    .operand_req_conv_i       (operand_req_conv_i),
    .operand_req_target_fu_i  (operand_req_target_fu_i),
    .operand_req_vtype_i      (operand_req_vtype_i),
    .operand_req_vl_i         (operand_req_vl_i),
    .operand_req_vstart_i     (operand_req_vstart_i),
    .operand_req_hazard_i     (operand_req_hazard_i),

    // VRF shared bus
    .vrf_req_o                (w_vrf_req),
    .vrf_addr_o               (w_vrf_addr),
    .vrf_wen_o                (w_vrf_wen),
    .vrf_wdata_o              (w_vrf_wdata),
    .vrf_be_o                 (w_vrf_be),
    .vrf_tgt_opqueue_o        (),

    // Cmd path to operand queues
    .operand_issued_o         (w_operand_issued),
    .operand_queue_ready_i    (w_operand_queue_ready),
    .opqueue_cmd_id_o         (w_opqueue_cmd_id),
    .opqueue_cmd_eew_o        (w_opqueue_cmd_eew),
    .opqueue_cmd_elem_count_o (w_opqueue_cmd_elem_count),
    .opqueue_cmd_conv_o       (w_opqueue_cmd_conv),
    .opqueue_cmd_ntr_red_o    (w_opqueue_cmd_ntr_red),
    .opqueue_cmd_is_reduct_o  (w_opqueue_cmd_is_reduct),
    .opqueue_cmd_target_fu_o  (w_opqueue_cmd_target_fu),
    .opqueue_cmd_valid_o      (w_opqueue_cmd_valid),

    .lsu_ex_flush_i           (lsu_ex_flush_i),
    .lsu_ex_flush_o           (lsu_ex_flush_o),

    // Write path — active FUs
    .alu_result_req_i         (w_alu_wb_req),
    .alu_result_id_i          (w_alu_wb_id),
    .alu_result_addr_i        (w_alu_wb_addr),
    .alu_result_wdata_i       (w_alu_wb_wdata),
    .alu_result_be_i          (w_alu_wb_be),
    .alu_result_gnt_o         (w_alu_wb_gnt),

    .mfpu_result_req_i        (w_mfpu_wb_req),
    .mfpu_result_id_i         (w_mfpu_wb_id),
    .mfpu_result_addr_i       (w_mfpu_wb_addr),
    .mfpu_result_wdata_i      (w_mfpu_wb_wdata),
    .mfpu_result_be_i         (w_mfpu_wb_be),
    .mfpu_result_gnt_o        (w_mfpu_wb_gnt),

    .vfpu_result_req_i        (w_vfpu_wb_req),
    .vfpu_result_id_i         (w_vfpu_wb_id),
    .vfpu_result_addr_i       (w_vfpu_wb_addr),
    .vfpu_result_wdata_i      (w_vfpu_wb_wdata),
    .vfpu_result_be_i         (w_vfpu_wb_be),
    .vfpu_result_gnt_o        (w_vfpu_wb_gnt),

    // Write path — inactive FUs (tied off)
    .masku_result_req_i       (1'b0),
    .masku_result_id_i        (5'b0),
    .masku_result_addr_i      ({ADDR_W{1'b0}}),
    .masku_result_wdata_i     ({ELEM_W{1'b0}}),
    .masku_result_be_i        ({(ELEM_W/8){1'b0}}),
    .masku_result_gnt_o       (),
    .masku_result_final_gnt_o (),

    .sldu_result_req_i        (1'b0),
    .sldu_result_id_i         (5'b0),
    .sldu_result_addr_i       ({ADDR_W{1'b0}}),
    .sldu_result_wdata_i      ({ELEM_W{1'b0}}),
    .sldu_result_be_i         ({(ELEM_W/8){1'b0}}),
    .sldu_result_gnt_o        (),
    .sldu_result_final_gnt_o  (),

    .ldu_result_req_i         (1'b0),
    .ldu_result_id_i          (4'b0),
    .ldu_result_addr_i        ({ADDR_W{1'b0}}),
    .ldu_result_wdata_i       ({ELEM_W{1'b0}}),
    .ldu_result_be_i          ({(ELEM_W/8){1'b0}}),
    .ldu_result_gnt_o         (),
    .ldu_result_final_gnt_o   ()
  );

  // =========================================================================
  // 3. WRITEBACK QUEUES
  //    Depth-2 FIFO (main slot + spill slot) per FU.
  //    FU asserts result_req → WBQ latches into main slot → asserts wb_req_o
  //    Operand_requester grants → wb_gnt_i pops main slot.
  //    MASKU / SLDU / LDU FU-side tied to 0 (not active in this version).
  // =========================================================================
  vpu_writeback_queues #(
    .ADDR_W (ADDR_W),
    .DATA_W (ELEM_W),
    .DEPTH  (2)
  ) i_writeback_queues (
    .clk_i  (clk_i),
    .rst_ni (rst_ni),

    // ALU
    .alu_result_req_i   (w_valu_result_req),
    .alu_result_id_i    (w_valu_result_id),
    .alu_result_addr_i  (w_valu_result_addr),
    .alu_result_wdata_i (w_valu_result_wdata),
    .alu_result_be_i    (w_valu_result_be),
    .alu_result_gnt_o   (w_valu_result_gnt),
    .alu_wb_req_o       (w_alu_wb_req),
    .alu_wb_id_o        (w_alu_wb_id),
    .alu_wb_addr_o      (w_alu_wb_addr),
    .alu_wb_wdata_o     (w_alu_wb_wdata),
    .alu_wb_be_o        (w_alu_wb_be),
    .alu_wb_gnt_i       (w_alu_wb_gnt),

    // MFPU (VMUL)
    .mfpu_result_req_i   (w_vmul_result_req),
    .mfpu_result_id_i    (w_vmul_result_id),
    .mfpu_result_addr_i  (w_vmul_result_addr),
    .mfpu_result_wdata_i (w_vmul_result_wdata),
    .mfpu_result_be_i    (w_vmul_result_be),
    .mfpu_result_gnt_o   (w_vmul_result_gnt),
    .mfpu_wb_req_o       (w_mfpu_wb_req),
    .mfpu_wb_id_o        (w_mfpu_wb_id),
    .mfpu_wb_addr_o      (w_mfpu_wb_addr),
    .mfpu_wb_wdata_o     (w_mfpu_wb_wdata),
    .mfpu_wb_be_o        (w_mfpu_wb_be),
    .mfpu_wb_gnt_i       (w_mfpu_wb_gnt),

    // VFPU
    .vfpu_result_req_i   (w_vfpu_result_req),
    .vfpu_result_id_i    (w_vfpu_result_id),
    .vfpu_result_addr_i  (w_vfpu_result_addr),
    .vfpu_result_wdata_i (w_vfpu_result_wdata),
    .vfpu_result_be_i    (w_vfpu_result_be),
    .vfpu_result_gnt_o   (w_vfpu_result_gnt),
    .vfpu_wb_req_o       (w_vfpu_wb_req),
    .vfpu_wb_id_o        (w_vfpu_wb_id),
    .vfpu_wb_addr_o      (w_vfpu_wb_addr),
    .vfpu_wb_wdata_o     (w_vfpu_wb_wdata),
    .vfpu_wb_be_o        (w_vfpu_wb_be),
    .vfpu_wb_gnt_i       (w_vfpu_wb_gnt),

    // MASKU — tied off
    .masku_result_req_i   (1'b0),
    .masku_result_id_i    (5'b0),
    .masku_result_addr_i  ({ADDR_W{1'b0}}),
    .masku_result_wdata_i ({ELEM_W{1'b0}}),
    .masku_result_be_i    ({(ELEM_W/8){1'b0}}),
    .masku_result_gnt_o   (),
    .masku_wb_req_o       (),
    .masku_wb_id_o        (),
    .masku_wb_addr_o      (),
    .masku_wb_wdata_o     (),
    .masku_wb_be_o        (),
    .masku_wb_gnt_i       (1'b0),

    // SLDU — tied off
    .sldu_result_req_i   (1'b0),
    .sldu_result_id_i    (5'b0),
    .sldu_result_addr_i  ({ADDR_W{1'b0}}),
    .sldu_result_wdata_i ({ELEM_W{1'b0}}),
    .sldu_result_be_i    ({(ELEM_W/8){1'b0}}),
    .sldu_result_gnt_o   (),
    .sldu_wb_req_o       (),
    .sldu_wb_id_o        (),
    .sldu_wb_addr_o      (),
    .sldu_wb_wdata_o     (),
    .sldu_wb_be_o        (),
    .sldu_wb_gnt_i       (1'b0),

    // LDU — tied off
    .ldu_result_req_i   (1'b0),
    .ldu_result_id_i    (4'b0),
    .ldu_result_addr_i  ({ADDR_W{1'b0}}),
    .ldu_result_wdata_i ({ELEM_W{1'b0}}),
    .ldu_result_be_i    ({(ELEM_W/8){1'b0}}),
    .ldu_result_gnt_o   (),
    .ldu_wb_req_o       (),
    .ldu_wb_id_o        (),
    .ldu_wb_addr_o      (),
    .ldu_wb_wdata_o     (),
    .ldu_wb_be_o        (),
    .ldu_wb_gnt_i       (1'b0)
  );

  // =========================================================================
  // 4. OPERAND QUEUES
  //    Receives VRF read data 1 cycle after operand_requester issued the read.
  //    Buffers operand + metadata, routes to the correct FU each cycle.
  //    SLDU and mask operand outputs left unconnected (not active here).
  // =========================================================================
  vpu_operand_queues #(
    .NrLanes         (NrLanes),
    .NrOperandQueues (NrOperandQueues),
    .ELEM_W          (ELEM_W),
    .LOG_VL          (LOG_VL)
  ) i_operand_queues (
    .clk_i                           (clk_i),
    .rst_ni                          (rst_ni),
    .lane_id_i                       (lane_id_i),

    .operand_i                       ({NrOperandQueues{w_vrf_operand}}),
    .operand_valid_i                 ({NrOperandQueues{w_vrf_operand_valid}}),

    .operand_issued_i                (w_operand_issued),
    .operand_queue_ready_o           (w_operand_queue_ready),
    .opqueue_cmd_id_i                (w_opqueue_cmd_id),
    .opqueue_cmd_eew_i               (w_opqueue_cmd_eew),
    .opqueue_cmd_elem_count_i        (w_opqueue_cmd_elem_count),
    .opqueue_cmd_conv_i              (w_opqueue_cmd_conv),
    .opqueue_cmd_ntr_red_i           (w_opqueue_cmd_ntr_red),
    .opqueue_cmd_is_reduct_i         (w_opqueue_cmd_is_reduct),
    .opqueue_cmd_target_fu_i         (w_opqueue_cmd_target_fu),
    .opqueue_cmd_valid_i             (w_opqueue_cmd_valid),

    .lsu_ex_flush_i                  (lsu_ex_flush_i),
    .lsu_ex_flush_o                  (),

    .alu_operand_o                   (w_valu_operand),
    .alu_operand_valid_o             (w_valu_operand_valid),
    .alu_operand_ready_i             (w_valu_operand_ready),

    .mfpu_operand_o                  (w_vmul_operand),
    .mfpu_operand_valid_o            (w_vmul_operand_valid),
    .mfpu_operand_ready_i            (w_vmul_operand_ready),

    .vfpu_operand_o                  (w_vfpu_operand),
    .vfpu_operand_valid_o            (w_vfpu_operand_valid),
    .vfpu_operand_ready_i            (w_vfpu_operand_ready),

    .stu_operand_o                   (stu_operand_o),
    .stu_operand_valid_o             (stu_operand_valid_o),
    .stu_operand_ready_i             (stu_operand_ready_i),

    // SLDU and mask outputs — not connected in this version
    .sldu_addrgen_operand_o          (),
    .sldu_addrgen_operand_target_fu_o(),
    .sldu_addrgen_operand_valid_o    (),
    .sldu_addrgen_operand_ready_i    (1'b0),

    .mask_operand_o                  (),
    .mask_operand_valid_o            (),
    .mask_operand_ready_i            (2'b11)  // always ready — no consumer
  );

  // =========================================================================
  // 5. VALU
  //    Issue : reads w_valu_operand from operand_queues each cycle
  //    Commit: asserts w_valu_result_req → WBQ → operand_requester → VRF
  // =========================================================================
  vpu_valu #(
    .NrLanes (NrLanes), .NrVInsn (NrVInsn),
    .ELEM_W  (ELEM_W),  .LOG_VL  (LOG_VL),
    .REG_W   (REG_W),   .ADDR_W  (ADDR_W)
  ) i_valu (
    .clk_i (clk_i), .rst_ni (rst_ni), .lane_id_i (lane_id_i),
    .vxsat_flag_o          (vxsat_flag_o),
    .alu_vxrm_i            (alu_vxrm_i),
    .vfu_operation_valid_i (w_valu_op_valid),
    .vfu_op_id_i           (vfu_op_id_i),
    .vfu_op_i              (vfu_op_i),
    .vfu_vm_i              (vfu_vm_i),
    .vfu_use_vs1_i         (vfu_use_vs1_i),
    .vfu_use_vs2_i         (vfu_use_vs2_i),
    .vfu_use_vd_op_i       (vfu_use_vd_op_i),
    .vfu_scalar_op_i       (vfu_scalar_op_i),
    .vfu_use_scalar_op_i   (vfu_use_scalar_op_i),
    .vfu_vd_i              (vfu_vd_i),
    .vfu_use_vd_i          (vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i  (vfu_swap_vs2_vd_op_i),
    .vfu_cvt_resize_i      (vfu_cvt_resize_i),
    .vfu_vl_i              (vfu_vl_i),
    .vfu_vstart_i          (vfu_vstart_i),
    .vfu_vtype_i           (vfu_vtype_i),
    .valu_ready_o          (valu_ready_o),
    .valu_vinsn_done_o     (valu_vinsn_done_o),
    .valu_operand_i        (w_valu_operand),
    .valu_operand_valid_i  (w_valu_operand_valid),
    .valu_operand_ready_o  (w_valu_operand_ready),
    .valu_result_req_o     (w_valu_result_req),
    .valu_result_id_o      (w_valu_result_id),
    .valu_result_addr_o    (w_valu_result_addr),
    .valu_result_wdata_o   (w_valu_result_wdata),
    .valu_result_be_o      (w_valu_result_be),
    .valu_result_gnt_i     (w_valu_result_gnt),
    .valu_red_complete_o   (w_valu_red_complete),
    .valu_red_req_valid_o  (w_valu_red_req_valid),
    .valu_red_valid_i      (1'b0),
    .valu_red_ready_o      (w_valu_red_ready),
    .valu_red_gnt_i        (1'b0),
    .valu_red_operand_i    ({ELEM_W{1'b0}}),
    .mask_i                (mask_i),
    .mask_valid_i          (mask_valid_i),
    .mask_ready_o          (mask_ready_o)
  );

  // =========================================================================
  // 6. VMUL
  // =========================================================================
  vpu_vmul #(
    .NrLanes (NrLanes), .NrVInsn (NrVInsn),
    .ELEM_W  (ELEM_W),  .LOG_VL  (LOG_VL),
    .REG_W   (REG_W),   .ADDR_W  (ADDR_W)
  ) i_vmul (
    .clk_i (clk_i), .rst_ni (rst_ni), .lane_id_i (lane_id_i),
    .vfu_operation_valid_i (w_vmul_op_valid),
    .vfu_op_id_i           (vfu_op_id_i),
    .vfu_op_i              (vfu_op_i),
    .vfu_vm_i              (vfu_vm_i),
    .vfu_use_vs1_i         (vfu_use_vs1_i),
    .vfu_use_vs2_i         (vfu_use_vs2_i),
    .vfu_use_vd_op_i       (vfu_use_vd_op_i),
    .vfu_scalar_op_i       (vfu_scalar_op_i),
    .vfu_use_scalar_op_i   (vfu_use_scalar_op_i),
    .vfu_vd_i              (vfu_vd_i),
    .vfu_use_vd_i          (vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i  (vfu_swap_vs2_vd_op_i),
    .vfu_cvt_resize_i      (vfu_cvt_resize_i),
    .vfu_vl_i              (vfu_vl_i),
    .vfu_vstart_i          (vfu_vstart_i),
    .vfu_vtype_i           (vfu_vtype_i),
    .vmul_ready_o          (vmul_ready_o),
    .vmul_vinsn_done_o     (vmul_vinsn_done_o),
    .vmul_operand_i        (w_vmul_operand),
    .vmul_operand_valid_i  (w_vmul_operand_valid),
    .vmul_operand_ready_o  (w_vmul_operand_ready),
    .vmul_result_req_o     (w_vmul_result_req),
    .vmul_result_id_o      (w_vmul_result_id),
    .vmul_result_addr_o    (w_vmul_result_addr),
    .vmul_result_wdata_o   (w_vmul_result_wdata),
    .vmul_result_be_o      (w_vmul_result_be),
    .vmul_result_gnt_i     (w_vmul_result_gnt),
    .mask_i                (mask_i),
    .mask_valid_i          (mask_valid_i),
    .mask_ready_o          ()
  );

  // =========================================================================
  // 7. VFPU
  // =========================================================================
  vpu_vfpu #(
    .NrLanes (NrLanes), .NrVInsn (NrVInsn),
    .ELEM_W  (ELEM_W),  .LOG_VL  (LOG_VL),
    .REG_W   (REG_W),   .ADDR_W  (ADDR_W)
  ) i_vfpu (
    .clk_i (clk_i), .rst_ni (rst_ni), .lane_id_i (lane_id_i),
    .fflags_ex_o           (fflags_ex_o),
    .fflags_ex_valid_o     (fflags_ex_valid_o),
    .vfu_operation_valid_i (w_vfpu_op_valid),
    .vfu_op_id_i           (vfu_op_id_i),
    .vfu_op_i              (vfu_op_i),
    .vfu_vm_i              (vfu_vm_i),
    .vfu_use_vs1_i         (vfu_use_vs1_i),
    .vfu_use_vs2_i         (vfu_use_vs2_i),
    .vfu_use_vd_op_i       (vfu_use_vd_op_i),
    .vfu_scalar_op_i       (vfu_scalar_op_i),
    .vfu_use_scalar_op_i   (vfu_use_scalar_op_i),
    .vfu_vd_i              (vfu_vd_i),
    .vfu_use_vd_i          (vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i  (vfu_swap_vs2_vd_op_i),
    .vfu_fp_rm_i           (vfu_fp_rm_i),
    .vfu_wide_fp_imm_i     (vfu_wide_fp_imm_i),
    .vfu_cvt_resize_i      (vfu_cvt_resize_i),
    .vfu_vl_i              (vfu_vl_i),
    .vfu_vstart_i          (vfu_vstart_i),
    .vfu_vtype_i           (vfu_vtype_i),
    .vfpu_ready_o          (vfpu_ready_o),
    .vfpu_vinsn_done_o     (vfpu_vinsn_done_o),
    .vfpu_operand_i        (w_vfpu_operand),
    .vfpu_operand_valid_i  (w_vfpu_operand_valid),
    .vfpu_operand_ready_o  (w_vfpu_operand_ready),
    .vfpu_result_req_o     (w_vfpu_result_req),
    .vfpu_result_id_o      (w_vfpu_result_id),
    .vfpu_result_addr_o    (w_vfpu_result_addr),
    .vfpu_result_wdata_o   (w_vfpu_result_wdata),
    .vfpu_result_be_o      (w_vfpu_result_be),
    .vfpu_result_gnt_i     (w_vfpu_result_gnt),
    .vfpu_red_complete_o   (),
    .vfpu_red_req_valid_o  (),
    .vfpu_red_valid_i      (1'b0),
    .vfpu_red_ready_o      (),
    .vfpu_red_gnt_i        (1'b0),
    .vfpu_red_operand_i    ({ELEM_W{1'b0}}),
    .mask_i                (mask_i),
    .mask_valid_i          (mask_valid_i),
    .mask_ready_o          ()
  );

  // =========================================================================
  // TODO: SLDU — add once core path is verified
  //   Connects: operand_queues sldu_addrgen_operand_o → SLDU operand
  //             SLDU result_req → WBQ SLDU FU-side → operand_requester → VRF
  //
  // TODO: MASKU — add once teammate delivers vpu_masku.v
  //   Connects: operand_queues mask_operand_o → MASKU operands
  //             MASKU result_req → WBQ MASKU FU-side → operand_requester → VRF
  // =========================================================================

endmodule
