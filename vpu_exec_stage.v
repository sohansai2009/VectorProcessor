// =============================================================================
// VPU_vector_fus_stage.v
// Module: vector_fus_stage
//
// Description:
//   Vector Functional Units Stage — Execute Wrapper.
//   Contains:
//     - ALU  (integer/fixed-point ALU, widening multiply, reductions, slides)
//     - MFPU (IEEE-754 floating-point unit: FADD, FMUL, FMA, FDIV, reductions)
//
//   Receives a single vfu_operation dispatch per cycle from the lane_sequencer
//   and steers it to ALU or MFPU based on vfu_vfu field.  Both units share an
//   NrVInsn-deep scoreboard for in-flight tracking.
//
//   Writeback: both units produce a result_req / result_id / result_addr /
//   result_wdata / result_be handshake to the operand_requester for VRF write.
//
//   Reduction handshake: when a reduction operation completes its intra-lane
//   partial result, it signals sldu_alu_req_valid / sldu_mfpu_req_valid so the
//   SLDU can collect the partial sum via the sldu_addrgen_mux.
//
//   Mask input: incoming mask bits (from spill register) are applied per-element
//   inside the ALU/MFPU for masked operations (vm=0).
// =============================================================================

module vpu_exec_stage #(
  parameter NrLanes      = 8,
  parameter NrVInsn      = 16,
  parameter ELEM_W       = 64,
  parameter LOG_VL       = 6,
  parameter REG_W        = 5,
  parameter ADDR_W       = 8,   // per-lane VRF byte address width
  parameter NrMaskFUnits = 3     // # of mask-producing functional units in FUs stage
)(
  // -------------------------------------------------------------------------
  // Clock / Reset
  // -------------------------------------------------------------------------
  input  wire                           clk_i,
  input  wire                           rst_ni,

  // -------------------------------------------------------------------------
  // Lane ID
  // -------------------------------------------------------------------------
  input  wire [2:0]                     lane_id_i,

  // -------------------------------------------------------------------------
  // Dispatcher Status Interface
  // -------------------------------------------------------------------------
  output wire                           vxsat_flag_o,         // integer saturation flag
  input  wire [3:0]                     alu_vxrm_i,           // fixed-pt rounding mode
  output wire [4:0]                     fflags_ex_o,          // FP exception flags
  output wire                           fflags_ex_valid_o,

  // -------------------------------------------------------------------------
  // VFU Operation Dispatch (from Lane Sequencer)
  // Flattened vfu_operation_t
  // -------------------------------------------------------------------------
  input  wire                           vfu_operation_valid_i,
  input  wire [3:0]                     vfu_op_id_i,
  input  wire [7:0]                     vfu_op_i,             // ara_op_e
  input  wire                           vfu_vm_i,
  input  wire                           vfu_use_vs1_i,
  input  wire                           vfu_use_vs2_i,
  input  wire                           vfu_use_vd_op_i,
  input  wire [ELEM_W-1:0]              vfu_scalar_op_i,
  input  wire                           vfu_use_scalar_op_i,
  input  wire [2:0]                     vfu_vfu_i,            // vfu_e: ALU=0, MFPU=1, ...
  input  wire [4:0]                     vfu_vd_i,
  input  wire                           vfu_use_vd_i,
  input  wire                           vfu_swap_vs2_vd_op_i,
  input  wire [2:0]                     vfu_fp_rm_i,          // roundmode_e
  input  wire                           vfu_wide_fp_imm_i,
  input  wire [1:0]                     vfu_cvt_resize_i,
  input  wire [LOG_VL-1:0]              vfu_vl_i,
  input  wire [LOG_VL-1:0]              vfu_vstart_i,
  input  wire [8:0]                     vfu_vtype_i,

  // Issue readiness / completion back to lane_sequencer
  output wire                           valu_ready_o,
  output wire [NrVInsn-1:0]             valu_vinsn_done_o,
  output wire                           vmul_ready_o,
  output wire [NrVInsn-1:0]             vmul_vinsn_done_o,
  output wire                           vfpu_ready_o,
  output wire [NrVInsn-1:0]             vfpu_vinsn_done_o,

  // -------------------------------------------------------------------------
  // Reduction Handshake to SLDU/ADDRGEN Mux
  // -------------------------------------------------------------------------
  output wire                           valu_red_complete_o,  // intra-lane VALU reduction done
  output wire                           vmul_red_complete_o,  // intra-lane VMUL reduction done (if used)
  output wire                           vfpu_red_complete_o,  // intra-lane VFPU reduction done
  output wire                           valu_red_req_valid_o,
  input  wire                           valu_red_valid_i,
  output wire                           valu_red_ready_o,
  input  wire                           valu_red_gnt_i,
  output wire                           vfpu_red_req_valid_o,
  input  wire                           vfpu_red_valid_i,
  output wire                           vfpu_red_ready_o,
  input  wire                           vfpu_red_gnt_i,
  input  wire [ELEM_W-1:0]              valu_rel_operand_i,   // SLDU partial-sum input for VALU reduce
  input  wire [ELEM_W-1:0]              vfpu_rel_operand_i,   // SLDU partial-sum input for VFPU reduce

  // -------------------------------------------------------------------------
  // Operand Inputs (from Operand Queues Stage)
  // -------------------------------------------------------------------------
  // VALU: 2 operands
  input  wire [2*ELEM_W-1:0]            valu_operand_i,
  input  wire [1:0]                     valu_operand_valid_i,
  output wire [1:0]                     valu_operand_ready_o,

  // VMUL: 3 operands
  input  wire [3*ELEM_W-1:0]            vmul_operand_i,
  input  wire [2:0]                     vmul_operand_valid_i,
  output wire [2:0]                     vmul_operand_ready_o,

  // VFPU: 3 operands
  input  wire [3*ELEM_W-1:0]            vfpu_operand_i,
  input  wire [2:0]                     vfpu_operand_valid_i,
  output wire [2:0]                     vfpu_operand_ready_o,

  // -------------------------------------------------------------------------
  // VALU Result Writeback (to Operand Requester -> VRF)
  // -------------------------------------------------------------------------
  output wire                           valu_result_req_o,
  output wire [3:0]                    valu_result_id_o,      // Instruction ID (log2(NrVInsn))
  output wire [ADDR_W-1:0]              valu_result_addr_o,    // VRF byte address
  output wire [ELEM_W-1:0]              valu_result_wdata_o,
  output wire [ELEM_W/8-1:0]            valu_result_be_o,
  input  wire                           valu_result_gnt_i,

  // -------------------------------------------------------------------------
  // VMUL Result Writeback (to Operand Requester -> VRF)
  // -------------------------------------------------------------------------
  output wire                           vmul_result_req_o,
  output wire [3:0]                    vmul_result_id_o,      // Instruction ID (log2(NrVInsn))
  output wire [ADDR_W-1:0]              vmul_result_addr_o,    // VRF byte address
  output wire [ELEM_W-1:0]              vmul_result_wdata_o,
  output wire [ELEM_W/8-1:0]            vmul_result_be_o,
  input  wire                           vmul_result_gnt_i,

  // -------------------------------------------------------------------------
  // VFPU Result Writeback (to Operand Requester -> VRF)
  // -------------------------------------------------------------------------
  output wire                           vfpu_result_req_o,
  output wire [3:0]                    vfpu_result_id_o,      // Instruction ID (log2(NrVInsn))
  output wire [ADDR_W-1:0]              vfpu_result_addr_o,    // VRF byte address
  output wire [ELEM_W-1:0]              vfpu_result_wdata_o,
  output wire [ELEM_W/8-1:0]            vfpu_result_be_o,
  input  wire                           vfpu_result_gnt_i,

  // -------------------------------------------------------------------------
  // Mask Unit Operand Outputs
  //   FUs produce mask-op results (viota, vmsbf, etc.) that feed the mask unit.
  //   Indices [NrMaskFUnits+1:2] of the lane-level mask_operand bus.
  //   Packed: [k*ELEM_W +: ELEM_W], k = 0..NrMaskFUnits-1
  // -------------------------------------------------------------------------
  output wire [NrMaskFUnits*ELEM_W-1:0]  mask_operand_o,
  output wire [NrMaskFUnits-1:0]         mask_operand_valid_o,
  input  wire [NrMaskFUnits-1:0]         mask_operand_ready_i,

  // -------------------------------------------------------------------------
  // Runtime Mask Input (from spill register, sourced from MASKU)
  // -------------------------------------------------------------------------
  input  wire [ELEM_W/8-1:0]             mask_i,
  input  wire                            mask_valid_i,
  output wire                            mask_ready_o
);

  // =========================================================================
  // VALU Instance
  // =========================================================================
  vpu_valu #(
    .NrLanes(NrLanes),
    .NrVInsn(NrVInsn),
    .ELEM_W(ELEM_W),
    .LOG_VL(LOG_VL),
    .REG_W(REG_W),
    .ADDR_W(ADDR_W)
  ) i_valu (
    .clk_i(clk_i),
    .rst_ni(rst_ni),
    .lane_id_i(lane_id_i),
    .vxsat_flag_o(vxsat_flag_o),
    .alu_vxrm_i(alu_vxrm_i),
    .vfu_operation_valid_i(vfu_operation_valid_i),
    .vfu_op_id_i(vfu_op_id_i),
    .vfu_op_i(vfu_op_i),
    .vfu_vm_i(vfu_vm_i),
    .vfu_use_vs1_i(vfu_use_vs1_i),
    .vfu_use_vs2_i(vfu_use_vs2_i),
    .vfu_use_vd_op_i(vfu_use_vd_op_i),
    .vfu_scalar_op_i(vfu_scalar_op_i),
    .vfu_use_scalar_op_i(vfu_use_scalar_op_i),
    .vfu_vd_i(vfu_vd_i),
    .vfu_use_vd_i(vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i(vfu_swap_vs2_vd_op_i),
    .vfu_cvt_resize_i(vfu_cvt_resize_i),
    .vfu_vl_i(vfu_vl_i),
    .vfu_vstart_i(vfu_vstart_i),
    .vfu_vtype_i(vfu_vtype_i),
    .valu_ready_o(valu_ready_o),
    .valu_vinsn_done_o(valu_vinsn_done_o),
    .valu_operand_i(valu_operand_i),
    .valu_operand_valid_i(valu_operand_valid_i),
    .valu_operand_ready_o(valu_operand_ready_o),
    .valu_result_req_o(valu_result_req_o),
    .valu_result_id_o(valu_result_id_o),
    .valu_result_addr_o(valu_result_addr_o),
    .valu_result_wdata_o(valu_result_wdata_o),
    .valu_result_be_o(valu_result_be_o),
    .valu_result_gnt_i(valu_result_gnt_i),
    .valu_red_complete_o(valu_red_complete_o),
    .valu_red_req_valid_o(valu_red_req_valid_o),
    .valu_red_valid_i(valu_red_valid_i),
    .valu_red_ready_o(valu_red_ready_o),
    .valu_red_gnt_i(valu_red_gnt_i),
    .valu_red_operand_i(valu_rel_operand_i),
    .mask_i(mask_i),
    .mask_valid_i(mask_valid_i),
    .mask_ready_o(mask_ready_o)
  );

  // =========================================================================
  // VMUL Instance
  // =========================================================================
  vpu_vmul #(
    .NrLanes(NrLanes),
    .NrVInsn(NrVInsn),
    .ELEM_W(ELEM_W),
    .LOG_VL(LOG_VL),
    .REG_W(REG_W),
    .ADDR_W(ADDR_W)
  ) i_vmul (
    .clk_i(clk_i),
    .rst_ni(rst_ni),
    .lane_id_i(lane_id_i),
    .vfu_operation_valid_i(vfu_operation_valid_i),
    .vfu_op_id_i(vfu_op_id_i),
    .vfu_op_i(vfu_op_i),
    .vfu_vm_i(vfu_vm_i),
    .vfu_use_vs1_i(vfu_use_vs1_i),
    .vfu_use_vs2_i(vfu_use_vs2_i),
    .vfu_use_vd_op_i(vfu_use_vd_op_i),
    .vfu_scalar_op_i(vfu_scalar_op_i),
    .vfu_use_scalar_op_i(vfu_use_scalar_op_i),
    .vfu_vd_i(vfu_vd_i),
    .vfu_use_vd_i(vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i(vfu_swap_vs2_vd_op_i),
    .vfu_cvt_resize_i(vfu_cvt_resize_i),
    .vfu_vl_i(vfu_vl_i),
    .vfu_vstart_i(vfu_vstart_i),
    .vfu_vtype_i(vfu_vtype_i),
    .vmul_ready_o(vmul_ready_o),
    .vmul_vinsn_done_o(vmul_vinsn_done_o),
    .vmul_operand_i(vmul_operand_i),
    .vmul_operand_valid_i(vmul_operand_valid_i),
    .vmul_operand_ready_o(vmul_operand_ready_o),
    .vmul_result_req_o(vmul_result_req_o),
    .vmul_result_id_o(vmul_result_id_o),
    .vmul_result_addr_o(vmul_result_addr_o),
    .vmul_result_wdata_o(vmul_result_wdata_o),
    .vmul_result_be_o(vmul_result_be_o),
    .vmul_result_gnt_i(vmul_result_gnt_i),
    .mask_i(mask_i),
    .mask_valid_i(mask_valid_i),
    .mask_ready_o(mask_ready_o)
  );

  // =========================================================================
  // VFPU Instance
  // =========================================================================
  vpu_vfpu #(
    .NrLanes(NrLanes),
    .NrVInsn(NrVInsn),
    .ELEM_W(ELEM_W),
    .LOG_VL(LOG_VL),
    .REG_W(REG_W),
    .ADDR_W(ADDR_W)
  ) i_vfpu (
    .clk_i(clk_i),
    .rst_ni(rst_ni),
    .lane_id_i(lane_id_i),
    .fflags_ex_o(fflags_ex_o),
    .fflags_ex_valid_o(fflags_ex_valid_o),
    .vfu_operation_valid_i(vfu_operation_valid_i),
    .vfu_op_id_i(vfu_op_id_i),
    .vfu_op_i(vfu_op_i),
    .vfu_vm_i(vfu_vm_i),
    .vfu_use_vs1_i(vfu_use_vs1_i),
    .vfu_use_vs2_i(vfu_use_vs2_i),
    .vfu_use_vd_op_i(vfu_use_vd_op_i),
    .vfu_scalar_op_i(vfu_scalar_op_i),
    .vfu_use_scalar_op_i(vfu_use_scalar_op_i),
    .vfu_vd_i(vfu_vd_i),
    .vfu_use_vd_i(vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i(vfu_swap_vs2_vd_op_i),
    .vfu_fp_rm_i(vfu_fp_rm_i),
    .vfu_wide_fp_imm_i(vfu_wide_fp_imm_i),
    .vfu_cvt_resize_i(vfu_cvt_resize_i),
    .vfu_vl_i(vfu_vl_i),
    .vfu_vstart_i(vfu_vstart_i),
    .vfu_vtype_i(vfu_vtype_i),
    .vfpu_ready_o(vfpu_ready_o),
    .vfpu_vinsn_done_o(vfpu_vinsn_done_o),
    .vfpu_operand_i(vfpu_operand_i),
    .vfpu_operand_valid_i(vfpu_operand_valid_i),
    .vfpu_operand_ready_o(vfpu_operand_ready_o),
    .vfpu_result_req_o(vfpu_result_req_o),
    .vfpu_result_id_o(vfpu_result_id_o),
    .vfpu_result_addr_o(vfpu_result_addr_o),
    .vfpu_result_wdata_o(vfpu_result_wdata_o),
    .vfpu_result_be_o(vfpu_result_be_o),
    .vfpu_result_gnt_i(vfpu_result_gnt_i),
    .vfpu_red_complete_o(vfpu_red_complete_o),
    .vfpu_red_req_valid_o(vfpu_red_req_valid_o),
    .vfpu_red_valid_i(vfpu_red_valid_i),
    .vfpu_red_ready_o(vfpu_red_ready_o),
    .vfpu_red_gnt_i(vfpu_red_gnt_i),
    .vfpu_red_operand_i(vfpu_rel_operand_i),
    .mask_i(mask_i),
    .mask_valid_i(mask_valid_i),
    .mask_ready_o(mask_ready_o)
  );

endmodule
