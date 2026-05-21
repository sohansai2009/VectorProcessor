// =============================================================================
// lane_wrapper_with_sequencer.v  —  Full lane with integrated lane sequencer
//
// Integrates vpu_lane_sequencer into the lane, replacing the external
// vfu_* and operand_req_* ports with the pe_req/pe_resp interface.
//
// Architecture:
//   pe_req → vpu_lane_sequencer → operand_req commands → vpu_operand_requester
//                               → vfu_operation dispatch → FUs (VALU/VMUL/VFPU)
//   FUs → vpu_writeback_queues → vpu_operand_requester → VRF
// =============================================================================

`timescale 1ns/1ps

module lane_wrapper_with_sequencer #(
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
  // pe_req Interface (Global Sequencer → Lane Sequencer)
  // =========================================================================
  input  wire                           pe_req_valid_i,
  output wire                           pe_req_ready_o,
  input  wire [NrVInsn-1:0]             pe_vinsn_running_i,

  input  wire [3:0]                     pe_id_i,
  input  wire [7:0]                     pe_op_i,
  input  wire                           pe_vm_i,
  input  wire [2:0]                     pe_eew_vmask_i,
  input  wire [2:0]                     pe_sew_i,
  input  wire [2:0]                     pe_vfu_i,
  input  wire                           pe_scale_vl_i,
  input  wire [1:0]                     pe_vxrm_i,
  input  wire [2:0]                     pe_start_lane_i,
  input  wire [2:0]                     pe_end_lane_i,

  input  wire [4:0]                     pe_vs1_i,
  input  wire                           pe_use_vs1_i,
  input  wire [1:0]                     pe_conversion_vs1_i,
  input  wire [2:0]                     pe_eew_vs1_i,
  input  wire [2:0]                     pe_old_eew_vs1_i,
  input  wire [4:0]                     pe_vs2_i,
  input  wire                           pe_use_vs2_i,
  input  wire [1:0]                     pe_conversion_vs2_i,
  input  wire [2:0]                     pe_eew_vs2_i,
  input  wire                           pe_use_vd_op_i,
  input  wire [2:0]                     pe_eew_vd_op_i,

  input  wire [ELEM_W-1:0]              pe_scalar_op_i,
  input  wire                           pe_use_scalar_op_i,
  input  wire                           pe_swap_vs2_vd_op_i,
  input  wire [ELEM_W-1:0]              pe_stride_i,
  input  wire                           pe_is_stride_np2_i,

  input  wire [4:0]                     pe_vd_i,
  input  wire                           pe_use_vd_i,
  input  wire [2:0]                     pe_emul_i,

  input  wire [2:0]                     pe_fp_rm_i,
  input  wire                           pe_wide_fp_imm_i,
  input  wire [1:0]                     pe_cvt_resize_i,

  input  wire [LOG_VL-1:0]              pe_vl_i,
  input  wire [LOG_VL-1:0]              pe_vstart_i,
  input  wire [8:0]                     pe_vtype_i,
  input  wire                           pe_fault_only_first_i,

  input  wire [NrVInsn-1:0]             pe_hazard_vs1_i,
  input  wire [NrVInsn-1:0]             pe_hazard_vs2_i,
  input  wire [NrVInsn-1:0]             pe_hazard_vm_i,
  input  wire [NrVInsn-1:0]             pe_hazard_vd_i,

  // =========================================================================
  // pe_resp Interface (Lane Sequencer → Global Sequencer)
  // =========================================================================
  output wire                           pe_resp_valid_o,
  output wire [3:0]                     pe_resp_id_o,

  // =========================================================================
  // Global hazard table (for operand_requester)
  // =========================================================================
  input  wire [NrVInsn-1:0]             global_hazard_table_i,

  // =========================================================================
  // LSU Exception Flush
  // =========================================================================
  input  wire                           lsu_ex_flush_i,
  output wire                           lsu_ex_flush_o,

  // =========================================================================
  // VFPU status (not consumed by sequencer — exposed for external use)
  // =========================================================================
  output wire                           vfpu_ready_o,
  output wire [NrVInsn-1:0]             vfpu_vinsn_done_o,

  // =========================================================================
  // FU misc outputs
  // =========================================================================
  output wire                           vxsat_flag_o,
  output wire [4:0]                     fflags_ex_o,
  output wire                           fflags_ex_valid_o,
  input  wire [3:0]                     alu_vxrm_i,

  // =========================================================================
  // Store Unit operand output
  // =========================================================================
  output wire [ELEM_W-1:0]              stu_operand_o,
  output wire                           stu_operand_valid_o,
  input  wire                           stu_operand_ready_i,

  // =========================================================================
  // Runtime mask for FUs
  // =========================================================================
  input  wire [ELEM_W/8-1:0]            mask_i,
  input  wire                           mask_valid_i,
  output wire                           mask_ready_o
);

  // =========================================================================
  // INTERNAL WIRES — Sequencer → Operand Requester (read path)
  // =========================================================================
  wire [NrOperandQueues-1:0]              w_operand_request_valid;
  wire [NrOperandQueues-1:0]              w_operand_request_ready;
  wire [4*NrOperandQueues-1:0]            w_operand_req_id;
  wire [REG_W*NrOperandQueues-1:0]        w_operand_req_vs;
  wire [NrOperandQueues-1:0]              w_operand_req_scale_vl;
  wire [2*NrOperandQueues-1:0]            w_operand_req_cvt_resize;
  wire [NrOperandQueues-1:0]              w_operand_req_is_reduct;
  wire [NrOperandQueues-1:0]              w_operand_req_is_slide;
  wire [3*NrOperandQueues-1:0]            w_operand_req_eew;
  wire [2*NrOperandQueues-1:0]            w_operand_req_conv;
  wire [3*NrOperandQueues-1:0]            w_operand_req_target_fu;
  wire [9*NrOperandQueues-1:0]            w_operand_req_vtype;
  wire [LOG_VL*NrOperandQueues-1:0]       w_operand_req_vl;
  wire [LOG_VL*NrOperandQueues-1:0]       w_operand_req_vstart;
  wire [NrVInsn*NrOperandQueues-1:0]      w_operand_req_hazard;

  // =========================================================================
  // INTERNAL WIRES — Sequencer → FU dispatch
  // =========================================================================
  wire                w_vfu_operation_valid;
  wire [2:0]          w_vfu_target_fu;
  wire [3:0]          w_vfu_op_id;
  wire [7:0]          w_vfu_op;
  wire                w_vfu_vm;
  wire                w_vfu_use_vs1;
  wire                w_vfu_use_vs2;
  wire                w_vfu_use_vd_op;
  wire [ELEM_W-1:0]   w_vfu_scalar_op;
  wire                w_vfu_use_scalar_op;
  wire [REG_W-1:0]    w_vfu_vd;
  wire                w_vfu_use_vd;
  wire                w_vfu_swap_vs2_vd_op;
  wire [2:0]          w_vfu_fp_rm;
  wire                w_vfu_wide_fp_imm;
  wire [1:0]          w_vfu_cvt_resize;
  wire [LOG_VL-1:0]   w_vfu_vl;
  wire [LOG_VL-1:0]   w_vfu_vstart;
  wire [8:0]          w_vfu_vtype;

  // =========================================================================
  // INTERNAL WIRES — LSU flush (sequencer forwards through)
  // =========================================================================
  wire w_lsu_ex_flush_seq;

  // =========================================================================
  // Per-FU operation valid decoded from w_vfu_target_fu
  // =========================================================================
  wire w_valu_op_valid = w_vfu_operation_valid && (w_vfu_target_fu == 3'd0);
  wire w_vmul_op_valid = w_vfu_operation_valid && (w_vfu_target_fu == 3'd1);
  wire w_vfpu_op_valid = w_vfu_operation_valid && (w_vfu_target_fu == 3'd2);

  // =========================================================================
  // INTERNAL WIRES — Operand Requester → VRF (shared bus)
  // =========================================================================
  wire                w_vrf_req;
  wire [ADDR_W-1:0]   w_vrf_addr;
  wire                w_vrf_wen;
  wire [ELEM_W-1:0]   w_vrf_wdata;
  wire [ELEM_W/8-1:0] w_vrf_be;

  wire [ELEM_W-1:0]   w_vrf_operand;
  wire                w_vrf_operand_valid;

  // =========================================================================
  // INTERNAL WIRES — Operand Requester → Operand Queues (cmd metadata)
  // =========================================================================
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

  // =========================================================================
  // INTERNAL WIRES — Operand Queues → FUs
  // =========================================================================
  wire [2*ELEM_W-1:0] w_valu_operand;
  wire [1:0]          w_valu_operand_valid;
  wire [1:0]          w_valu_operand_ready;

  wire [3*ELEM_W-1:0] w_vmul_operand;
  wire [2:0]          w_vmul_operand_valid;
  wire [2:0]          w_vmul_operand_ready;

  wire [3*ELEM_W-1:0] w_vfpu_operand;
  wire [2:0]          w_vfpu_operand_valid;
  wire [2:0]          w_vfpu_operand_ready;

  // =========================================================================
  // INTERNAL WIRES — FU → WBQ (FU side)
  // =========================================================================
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

  // =========================================================================
  // INTERNAL WIRES — WBQ → Operand Requester (arbiter side)
  // =========================================================================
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

  // =========================================================================
  // INTERNAL WIRES — FU status fed back to sequencer
  // =========================================================================
  wire                w_valu_ready;
  wire [NrVInsn-1:0]  w_valu_vinsn_done;
  wire                w_vmul_ready;
  wire [NrVInsn-1:0]  w_vmul_vinsn_done;

  // Reduction stubs
  wire w_valu_red_complete, w_valu_red_req_valid, w_valu_red_ready;

  // =========================================================================
  // 1. LANE SEQUENCER
  // =========================================================================
  vpu_lane_sequencer #(
    .NrLanes         (NrLanes),
    .NrVInsn         (NrVInsn),
    .NrOperandQueues (NrOperandQueues),
    .ELEM_W          (ELEM_W),
    .LOG_VL          (LOG_VL)
  ) i_lane_sequencer (
    .clk_i                    (clk_i),
    .rst_ni                   (rst_ni),
    .lane_id_i                (lane_id_i),

    .pe_req_valid_i           (pe_req_valid_i),
    .pe_req_ready_o           (pe_req_ready_o),
    .pe_vinsn_running_i       (pe_vinsn_running_i),
    .pe_id_i                  (pe_id_i),
    .pe_op_i                  (pe_op_i),
    .pe_vm_i                  (pe_vm_i),
    .pe_eew_vmask_i           (pe_eew_vmask_i),
    .pe_sew_i                 (pe_sew_i),
    .pe_vfu_i                 (pe_vfu_i),
    .pe_scale_vl_i            (pe_scale_vl_i),
    .pe_vxrm_i                (pe_vxrm_i),
    .pe_start_lane_i          (pe_start_lane_i),
    .pe_end_lane_i            (pe_end_lane_i),
    .pe_vs1_i                 (pe_vs1_i),
    .pe_use_vs1_i             (pe_use_vs1_i),
    .pe_conversion_vs1_i      (pe_conversion_vs1_i),
    .pe_eew_vs1_i             (pe_eew_vs1_i),
    .pe_old_eew_vs1_i         (pe_old_eew_vs1_i),
    .pe_vs2_i                 (pe_vs2_i),
    .pe_use_vs2_i             (pe_use_vs2_i),
    .pe_conversion_vs2_i      (pe_conversion_vs2_i),
    .pe_eew_vs2_i             (pe_eew_vs2_i),
    .pe_use_vd_op_i           (pe_use_vd_op_i),
    .pe_eew_vd_op_i           (pe_eew_vd_op_i),
    .pe_scalar_op_i           (pe_scalar_op_i),
    .pe_use_scalar_op_i       (pe_use_scalar_op_i),
    .pe_swap_vs2_vd_op_i      (pe_swap_vs2_vd_op_i),
    .pe_stride_i              (pe_stride_i),
    .pe_is_stride_np2_i       (pe_is_stride_np2_i),
    .pe_vd_i                  (pe_vd_i),
    .pe_use_vd_i              (pe_use_vd_i),
    .pe_emul_i                (pe_emul_i),
    .pe_fp_rm_i               (pe_fp_rm_i),
    .pe_wide_fp_imm_i         (pe_wide_fp_imm_i),
    .pe_cvt_resize_i          (pe_cvt_resize_i),
    .pe_vl_i                  (pe_vl_i),
    .pe_vstart_i              (pe_vstart_i),
    .pe_vtype_i               (pe_vtype_i),
    .pe_fault_only_first_i    (pe_fault_only_first_i),
    .pe_hazard_vs1_i          (pe_hazard_vs1_i),
    .pe_hazard_vs2_i          (pe_hazard_vs2_i),
    .pe_hazard_vm_i           (pe_hazard_vm_i),
    .pe_hazard_vd_i           (pe_hazard_vd_i),

    .pe_resp_valid_o          (pe_resp_valid_o),
    .pe_resp_id_o             (pe_resp_id_o),

    .lsu_ex_flush_i           (lsu_ex_flush_i),
    .lsu_ex_flush_o           (w_lsu_ex_flush_seq),

    .operand_request_valid_o  (w_operand_request_valid),
    .operand_request_ready_i  (w_operand_request_ready),
    .operand_req_id_o         (w_operand_req_id),
    .operand_req_vs_o         (w_operand_req_vs),
    .operand_req_scale_vl_o   (w_operand_req_scale_vl),
    .operand_req_cvt_resize_o (w_operand_req_cvt_resize),
    .operand_req_is_reduct_o  (w_operand_req_is_reduct),
    .operand_req_is_slide_o   (w_operand_req_is_slide),
    .operand_req_eew_o        (w_operand_req_eew),
    .operand_req_conv_o       (w_operand_req_conv),
    .operand_req_target_fu_o  (w_operand_req_target_fu),
    .operand_req_vtype_o      (w_operand_req_vtype),
    .operand_req_vl_o         (w_operand_req_vl),
    .operand_req_vstart_o     (w_operand_req_vstart),
    .operand_req_hazard_o     (w_operand_req_hazard),

    .vfu_operation_valid_o    (w_vfu_operation_valid),
    .vfu_op_id_o              (w_vfu_op_id),
    .vfu_op_o                 (w_vfu_op),
    .vfu_vm_o                 (w_vfu_vm),
    .vfu_use_vs1_o            (w_vfu_use_vs1),
    .vfu_use_vs2_o            (w_vfu_use_vs2),
    .vfu_use_vd_op_o          (w_vfu_use_vd_op),
    .vfu_scalar_op_o          (w_vfu_scalar_op),
    .vfu_use_scalar_op_o      (w_vfu_use_scalar_op),
    .vfu_vfu_o                (w_vfu_target_fu),
    .vfu_vd_o                 (w_vfu_vd),
    .vfu_use_vd_o             (w_vfu_use_vd),
    .vfu_swap_vs2_vd_op_o     (w_vfu_swap_vs2_vd_op),
    .vfu_fp_rm_o              (w_vfu_fp_rm),
    .vfu_wide_fp_imm_o        (w_vfu_wide_fp_imm),
    .vfu_cvt_resize_o         (w_vfu_cvt_resize),
    .vfu_vl_o                 (w_vfu_vl),
    .vfu_vstart_o             (w_vfu_vstart),
    .vfu_vtype_o              (w_vfu_vtype),

    .alu_ready_i              (w_valu_ready),
    .alu_vinsn_done_i         (w_valu_vinsn_done),
    .alu_vinsn_done_o         (),
    .mfpu_ready_i             (w_vmul_ready),
    .mfpu_vinsn_done_i        (w_vmul_vinsn_done),
    .mfpu_vinsn_done_o        (),

    .masku_vrgat_req_valid_i  (1'b0),
    .masku_vrgat_req_ready_o  (),
    .masku_vrgat_req_id_i     (5'b0),
    .masku_vrgat_req_addr_i   (12'b0),
    .masku_vrgat_req_eew_i    (3'b0),
    .masku_vrgat_req_offset_i (2'b0)
  );

  // =========================================================================
  // 2. VRF  (synchronous SRAM placeholder — 1-cycle read latency)
  // =========================================================================
  reg [ELEM_W-1:0] vrf_mem [0:VRF_DEPTH-1];

  initial begin
    $readmemh("vrf_init.hex", vrf_mem);
  end

  reg              w_vrf_operand_valid_r;
  reg [ELEM_W-1:0] w_vrf_operand_r;

  always @(posedge clk_i) begin
    if (w_vrf_req && w_vrf_wen) begin
      $display("[VRF][WRITE] addr=0x%02h  wdata=0x%016h  be=%08b  prev=0x%016h",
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
    if (w_vrf_req && !w_vrf_wen) begin
      $display("[VRF][READ]  addr=0x%02h  data=0x%016h",
               w_vrf_addr, vrf_mem[w_vrf_addr]);
    end
    w_vrf_operand_r       <= vrf_mem[w_vrf_addr];
    w_vrf_operand_valid_r <= w_vrf_req && !w_vrf_wen;
  end

  assign w_vrf_operand       = w_vrf_operand_r;
  assign w_vrf_operand_valid = w_vrf_operand_valid_r;

  // =========================================================================
  // 3. OPERAND REQUESTER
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

    .operand_request_valid_i  (w_operand_request_valid),
    .operand_request_ready_o  (w_operand_request_ready),
    .operand_req_id_i         (w_operand_req_id),
    .operand_req_vs_i         (w_operand_req_vs),
    .operand_req_scale_vl_i   (w_operand_req_scale_vl),
    .operand_req_cvt_resize_i (w_operand_req_cvt_resize),
    .operand_req_is_reduct_i  (w_operand_req_is_reduct),
    .operand_req_is_slide_i   (w_operand_req_is_slide),
    .operand_req_eew_i        (w_operand_req_eew),
    .operand_req_conv_i       (w_operand_req_conv),
    .operand_req_target_fu_i  (w_operand_req_target_fu),
    .operand_req_vtype_i      (w_operand_req_vtype),
    .operand_req_vl_i         (w_operand_req_vl),
    .operand_req_vstart_i     (w_operand_req_vstart),
    .operand_req_hazard_i     (w_operand_req_hazard),

    .vrf_req_o                (w_vrf_req),
    .vrf_addr_o               (w_vrf_addr),
    .vrf_wen_o                (w_vrf_wen),
    .vrf_wdata_o              (w_vrf_wdata),
    .vrf_be_o                 (w_vrf_be),
    .vrf_tgt_opqueue_o        (),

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

    .lsu_ex_flush_i           (w_lsu_ex_flush_seq),
    .lsu_ex_flush_o           (lsu_ex_flush_o),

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
  // 4. WRITEBACK QUEUES
  // =========================================================================
  vpu_writeback_queues #(
    .ADDR_W (ADDR_W),
    .DATA_W (ELEM_W),
    .DEPTH  (2)
  ) i_writeback_queues (
    .clk_i  (clk_i),
    .rst_ni (rst_ni),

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
  // 5. OPERAND QUEUES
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

    .sldu_addrgen_operand_o          (),
    .sldu_addrgen_operand_target_fu_o(),
    .sldu_addrgen_operand_valid_o    (),
    .sldu_addrgen_operand_ready_i    (1'b0),

    .mask_operand_o                  (),
    .mask_operand_valid_o            (),
    .mask_operand_ready_i            (2'b11)
  );

  // =========================================================================
  // 6. VALU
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
    .vfu_op_id_i           (w_vfu_op_id),
    .vfu_op_i              (w_vfu_op),
    .vfu_vm_i              (w_vfu_vm),
    .vfu_use_vs1_i         (w_vfu_use_vs1),
    .vfu_use_vs2_i         (w_vfu_use_vs2),
    .vfu_use_vd_op_i       (w_vfu_use_vd_op),
    .vfu_scalar_op_i       (w_vfu_scalar_op),
    .vfu_use_scalar_op_i   (w_vfu_use_scalar_op),
    .vfu_vd_i              (w_vfu_vd),
    .vfu_use_vd_i          (w_vfu_use_vd),
    .vfu_swap_vs2_vd_op_i  (w_vfu_swap_vs2_vd_op),
    .vfu_cvt_resize_i      (w_vfu_cvt_resize),
    .vfu_vl_i              (w_vfu_vl),
    .vfu_vstart_i          (w_vfu_vstart),
    .vfu_vtype_i           (w_vfu_vtype),
    .valu_ready_o          (w_valu_ready),
    .valu_vinsn_done_o     (w_valu_vinsn_done),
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
  // 7. VMUL
  // =========================================================================
  vpu_vmul #(
    .NrLanes (NrLanes), .NrVInsn (NrVInsn),
    .ELEM_W  (ELEM_W),  .LOG_VL  (LOG_VL),
    .REG_W   (REG_W),   .ADDR_W  (ADDR_W)
  ) i_vmul (
    .clk_i (clk_i), .rst_ni (rst_ni), .lane_id_i (lane_id_i),
    .vfu_operation_valid_i (w_vmul_op_valid),
    .vfu_op_id_i           (w_vfu_op_id),
    .vfu_op_i              (w_vfu_op),
    .vfu_vm_i              (w_vfu_vm),
    .vfu_use_vs1_i         (w_vfu_use_vs1),
    .vfu_use_vs2_i         (w_vfu_use_vs2),
    .vfu_use_vd_op_i       (w_vfu_use_vd_op),
    .vfu_scalar_op_i       (w_vfu_scalar_op),
    .vfu_use_scalar_op_i   (w_vfu_use_scalar_op),
    .vfu_vd_i              (w_vfu_vd),
    .vfu_use_vd_i          (w_vfu_use_vd),
    .vfu_swap_vs2_vd_op_i  (w_vfu_swap_vs2_vd_op),
    .vfu_cvt_resize_i      (w_vfu_cvt_resize),
    .vfu_vl_i              (w_vfu_vl),
    .vfu_vstart_i          (w_vfu_vstart),
    .vfu_vtype_i           (w_vfu_vtype),
    .vmul_ready_o          (w_vmul_ready),
    .vmul_vinsn_done_o     (w_vmul_vinsn_done),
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
  // 8. VFPU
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
    .vfu_op_id_i           (w_vfu_op_id),
    .vfu_op_i              (w_vfu_op),
    .vfu_vm_i              (w_vfu_vm),
    .vfu_use_vs1_i         (w_vfu_use_vs1),
    .vfu_use_vs2_i         (w_vfu_use_vs2),
    .vfu_use_vd_op_i       (w_vfu_use_vd_op),
    .vfu_scalar_op_i       (w_vfu_scalar_op),
    .vfu_use_scalar_op_i   (w_vfu_use_scalar_op),
    .vfu_vd_i              (w_vfu_vd),
    .vfu_use_vd_i          (w_vfu_use_vd),
    .vfu_swap_vs2_vd_op_i  (w_vfu_swap_vs2_vd_op),
    .vfu_fp_rm_i           (w_vfu_fp_rm),
    .vfu_wide_fp_imm_i     (w_vfu_wide_fp_imm),
    .vfu_cvt_resize_i      (w_vfu_cvt_resize),
    .vfu_vl_i              (w_vfu_vl),
    .vfu_vstart_i          (w_vfu_vstart),
    .vfu_vtype_i           (w_vfu_vtype),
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

endmodule
