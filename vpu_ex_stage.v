// =============================================================================
// VPU_EX_STAGE.v
// Module: vpu_ex_stage
//
// Description:
//   Vector Execution Stage - Wrapper for Vector Functional Units
//   Instantiates and arbitrates between three execution units:
//     - VALU (Vector ALU): Integer arithmetic, logic, shifts, reductions
//     - VMUL (Vector Multiply): Multiply, MAC, widening multiply
//     - VFPU (Vector FPU): Floating-point operations
//
//   This module follows the ARA PULP architecture pattern for vector_fus_stage.
//   For single-lane design: NrLanes = 1
//
// =============================================================================

module vpu_ex_stage #(
  parameter int unsigned NrLanes         = 1,      // Single lane
  parameter int unsigned NrVInsn         = 16,
  parameter int unsigned ELEM_W          = 64,
  parameter int unsigned LOG_VL          = 6,
  parameter int unsigned REG_W           = 5,
  parameter int unsigned ADDR_W          = 12
)
(
  // =========================================================================
  // Clock / Reset
  // =========================================================================
  input  wire                           clk_i,
  input  wire                           rst_ni,

  // =========================================================================
  // Lane ID
  // =========================================================================
  input  wire [2:0]                     lane_id_i,

  // =========================================================================
  // Dispatcher Interface
  // =========================================================================
  output wire                           vxsat_flag_o,        // Saturation flag
  input  wire [3:0]                     alu_vxrm_i,          // Integer rounding mode
  output wire [4:0]                     fflags_ex_o,         // FP exception flags
  output wire                           fflags_ex_valid_o,

  // =========================================================================
  // Lane Sequencer Interface (Instruction Dispatch)
  // =========================================================================
  input  wire                           vfu_operation_valid_i,
  input  wire [3:0]                     vfu_op_id_i,         // Instruction ID (log2(NrVInsn))
  input  wire [7:0]                     vfu_op_i,            // Operation code
  input  wire                           vfu_vm_i,            // Masked?
  input  wire                           vfu_use_vs1_i,       // Uses VS1 register
  input  wire                           vfu_use_vs2_i,       // Uses VS2 register
  input  wire                           vfu_use_vd_op_i,     // Uses VD as operand
  input  wire [ELEM_W-1:0]              vfu_scalar_op_i,     // Scalar operand
  input  wire                           vfu_use_scalar_op_i, // Uses scalar operand
  input  wire [REG_W-1:0]               vfu_vd_i,            // Destination register
  input  wire                           vfu_use_vd_i,        // Uses VD (destination)
  input  wire                           vfu_swap_vs2_vd_op_i, // Swap VS2/VD_OP operands
  input  wire [1:0]                     vfu_cvt_resize_i,    // Conversion/resize type
  input  wire [LOG_VL-1:0]              vfu_vl_i,            // Vector length
  input  wire [LOG_VL-1:0]              vfu_vstart_i,        // Start index
  input  wire [8:0]                     vfu_vtype_i,         // Type info (9 bits)
  input  wire [2:0]                     vfu_fp_rm_i,         // FP rounding mode (VFPU only)
  input  wire                           vfu_wide_fp_imm_i,   // Wide FP immediate (VFPU only)

  // =========================================================================
  // Issue Readiness / Completion
  // =========================================================================
  output wire                           valu_ready_o,
  output wire [NrVInsn-1:0]             valu_vinsn_done_o,
  output wire                           vmul_ready_o,
  output wire [NrVInsn-1:0]             vmul_vinsn_done_o,
  output wire                           vfpu_ready_o,
  output wire [NrVInsn-1:0]             vfpu_vinsn_done_o,

  // =========================================================================
  // Operand Queues Interface
  // =========================================================================
  // VALU operands (2: vs2, vs1)
  input  wire [2*ELEM_W-1:0]            valu_operand_i,
  input  wire [1:0]                     valu_operand_valid_i,
  output wire [1:0]                     valu_operand_ready_o,

  // VMUL operands (3: vs2, vs1, vd_op for FMA)
  input  wire [3*ELEM_W-1:0]            vmul_operand_i,
  input  wire [2:0]                     vmul_operand_valid_i,
  output wire [2:0]                     vmul_operand_ready_o,

  // VFPU operands (3: vs2, vs1, vd_op for FMA)
  input  wire [3*ELEM_W-1:0]            vfpu_operand_i,
  input  wire [2:0]                     vfpu_operand_valid_i,
  output wire [2:0]                     vfpu_operand_ready_o,

  // =========================================================================
  // Write-back Interface (to Operand Requester / VRF Arbiter)
  // =========================================================================
  // VALU Write-back
  output wire                           valu_result_req_o,
  output wire [3:0]                     valu_result_id_o,
  output wire [ADDR_W-1:0]              valu_result_addr_o,
  output wire [ELEM_W-1:0]              valu_result_wdata_o,
  output wire [ELEM_W/8-1:0]            valu_result_be_o,
  input  wire                           valu_result_gnt_i,

  // VMUL Write-back
  output wire                           vmul_result_req_o,
  output wire [3:0]                     vmul_result_id_o,
  output wire [ADDR_W-1:0]              vmul_result_addr_o,
  output wire [ELEM_W-1:0]              vmul_result_wdata_o,
  output wire [ELEM_W/8-1:0]            vmul_result_be_o,
  input  wire                           vmul_result_gnt_i,

  // VFPU Write-back
  output wire                           vfpu_result_req_o,
  output wire [3:0]                     vfpu_result_id_o,
  output wire [ADDR_W-1:0]              vfpu_result_addr_o,
  output wire [ELEM_W-1:0]              vfpu_result_wdata_o,
  output wire [ELEM_W/8-1:0]            vfpu_result_be_o,
  input  wire                           vfpu_result_gnt_i,

  // =========================================================================
  // Reduction Interfaces (to SLDU)
  // =========================================================================
  output wire                           valu_red_complete_o,
  output wire                           valu_red_req_valid_o,
  input  wire                           valu_red_gnt_i,

  output wire                           vfpu_red_complete_o,
  output wire                           vfpu_req_valid_o,
  input  wire                           vfpu_red_gnt_i,

  // =========================================================================
  // Mask Interface (from Mask Unit)
  // =========================================================================
  input  wire [ELEM_W/8-1:0]            mask_i,
  input  wire                           mask_valid_i,
  output wire                           mask_ready_o
);

  // =========================================================================
  // SIGNAL DECLARATIONS
  // =========================================================================

  // Saturation flags from each FU
  wire valu_vxsat, vmul_vxsat, vfpu_vxsat;
  assign vxsat_flag_o = valu_vxsat | vmul_vxsat | vfpu_vxsat;

  // Mask ready signals from each FU
  wire valu_mask_ready, vmul_mask_ready, vfpu_mask_ready;
  assign mask_ready_o = valu_mask_ready | vmul_mask_ready | vfpu_mask_ready;

  // =========================================================================
  // 1. VALU (Vector ALU) INSTANTIATION
  // =========================================================================
  vpu_valu #(
    .NrLanes         (NrLanes),
    .NrVInsn         (NrVInsn),
    .ELEM_W          (ELEM_W),
    .LOG_VL          (LOG_VL),
    .REG_W           (REG_W),
    .ADDR_W          (ADDR_W)
  ) i_vpu_valu (
    .clk_i                    (clk_i),
    .rst_ni                   (rst_ni),
    .lane_id_i                (lane_id_i),

    // Dispatcher interface
    .vxsat_flag_o             (valu_vxsat),
    .alu_vxrm_i               (alu_vxrm_i),

    // Instruction dispatch
    .vfu_operation_valid_i    (vfu_operation_valid_i),
    .vfu_op_id_i              (vfu_op_id_i),
    .vfu_op_i                 (vfu_op_i),
    .vfu_vm_i                 (vfu_vm_i),
    .vfu_use_vs1_i            (vfu_use_vs1_i),
    .vfu_use_vs2_i            (vfu_use_vs2_i),
    .vfu_use_vd_op_i          (vfu_use_vd_op_i),
    .vfu_scalar_op_i          (vfu_scalar_op_i),
    .vfu_use_scalar_op_i      (vfu_use_scalar_op_i),
    .vfu_vd_i                 (vfu_vd_i),
    .vfu_use_vd_i             (vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i     (vfu_swap_vs2_vd_op_i),
    .vfu_cvt_resize_i         (vfu_cvt_resize_i),
    .vfu_vl_i                 (vfu_vl_i),
    .vfu_vstart_i             (vfu_vstart_i),
    .vfu_vtype_i              (vfu_vtype_i),

    // Issue readiness / completion
    .valu_ready_o             (valu_ready_o),
    .valu_vinsn_done_o        (valu_vinsn_done_o),

    // Operand interface (2 operands: vs2, vs1)
    .valu_operand_i           (valu_operand_i),
    .valu_operand_valid_i     (valu_operand_valid_i),
    .valu_operand_ready_o     (valu_operand_ready_o),

    // Write-back interface
    .valu_result_req_o        (valu_result_req_o),
    .valu_result_id_o         (valu_result_id_o),
    .valu_result_addr_o       (valu_result_addr_o),
    .valu_result_wdata_o      (valu_result_wdata_o),
    .valu_result_be_o         (valu_result_be_o),
    .valu_result_gnt_i        (valu_result_gnt_i),

    // Reduction interface
    .valu_red_complete_o      (valu_red_complete_o),
    .valu_red_req_valid_o     (valu_red_req_valid_o),
    .valu_red_valid_i         (1'b0),  // Placeholder: from SLDU
    .valu_red_ready_o         (),      // Placeholder
    .valu_red_gnt_i           (valu_red_gnt_i),
    .valu_red_operand_i       (64'b0), // Placeholder: from SLDU

    // Mask interface
    .mask_i                   (mask_i),
    .mask_valid_i             (mask_valid_i),
    .mask_ready_o             (valu_mask_ready)
  );

  // =========================================================================
  // 2. VMUL (Vector Multiply) INSTANTIATION
  // =========================================================================
  vpu_vmul #(
    .NrLanes         (NrLanes),
    .NrVInsn         (NrVInsn),
    .ELEM_W          (ELEM_W),
    .LOG_VL          (LOG_VL),
    .REG_W           (REG_W),
    .ADDR_W          (ADDR_W)
  ) i_vpu_vmul (
    .clk_i                    (clk_i),
    .rst_ni                   (rst_ni),
    .lane_id_i                (lane_id_i),

    // Dispatcher interface
    .vxsat_flag_o             (vmul_vxsat),
    .alu_vxrm_i               (alu_vxrm_i),

    // Instruction dispatch
    .vfu_operation_valid_i    (vfu_operation_valid_i),
    .vfu_op_id_i              (vfu_op_id_i),
    .vfu_op_i                 (vfu_op_i),
    .vfu_vm_i                 (vfu_vm_i),
    .vfu_use_vs1_i            (vfu_use_vs1_i),
    .vfu_use_vs2_i            (vfu_use_vs2_i),
    .vfu_use_vd_op_i          (vfu_use_vd_op_i),
    .vfu_scalar_op_i          (vfu_scalar_op_i),
    .vfu_use_scalar_op_i      (vfu_use_scalar_op_i),
    .vfu_vd_i                 (vfu_vd_i),
    .vfu_use_vd_i             (vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i     (vfu_swap_vs2_vd_op_i),
    .vfu_cvt_resize_i         (vfu_cvt_resize_i),
    .vfu_vl_i                 (vfu_vl_i),
    .vfu_vstart_i             (vfu_vstart_i),
    .vfu_vtype_i              (vfu_vtype_i),

    // Issue readiness / completion
    .vmul_ready_o             (vmul_ready_o),
    .vmul_vinsn_done_o        (vmul_vinsn_done_o),

    // Operand interface (3 operands: vs2, vs1, vd_op for FMA)
    .vmul_operand_i           (vmul_operand_i),
    .vmul_operand_valid_i     (vmul_operand_valid_i),
    .vmul_operand_ready_o     (vmul_operand_ready_o),

    // Write-back interface
    .vmul_result_req_o        (vmul_result_req_o),
    .vmul_result_id_o         (vmul_result_id_o),
    .vmul_result_addr_o       (vmul_result_addr_o),
    .vmul_result_wdata_o      (vmul_result_wdata_o),
    .vmul_result_be_o         (vmul_result_be_o),
    .vmul_result_gnt_i        (vmul_result_gnt_i),

    // Mask interface
    .mask_i                   (mask_i),
    .mask_valid_i             (mask_valid_i),
    .mask_ready_o             (vmul_mask_ready)
  );

  // =========================================================================
  // 3. VFPU (Vector Floating-Point) INSTANTIATION
  // =========================================================================
  vpu_vfpu #(
    .NrLanes         (NrLanes),
    .NrVInsn         (NrVInsn),
    .ELEM_W          (ELEM_W),
    .LOG_VL          (LOG_VL),
    .REG_W           (REG_W),
    .ADDR_W          (ADDR_W)
  ) i_vpu_vfpu (
    .clk_i                    (clk_i),
    .rst_ni                   (rst_ni),
    .lane_id_i                (lane_id_i),

    // Dispatcher interface
    .fflags_ex_o              (fflags_ex_o),
    .fflags_ex_valid_o        (fflags_ex_valid_o),

    // Instruction dispatch
    .vfu_operation_valid_i    (vfu_operation_valid_i),
    .vfu_op_id_i              (vfu_op_id_i),
    .vfu_op_i                 (vfu_op_i),
    .vfu_vm_i                 (vfu_vm_i),
    .vfu_use_vs1_i            (vfu_use_vs1_i),
    .vfu_use_vs2_i            (vfu_use_vs2_i),
    .vfu_use_vd_op_i          (vfu_use_vd_op_i),
    .vfu_scalar_op_i          (vfu_scalar_op_i),
    .vfu_use_scalar_op_i      (vfu_use_scalar_op_i),
    .vfu_vd_i                 (vfu_vd_i),
    .vfu_use_vd_i             (vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i     (vfu_swap_vs2_vd_op_i),
    .vfu_fp_rm_i              (vfu_fp_rm_i),
    .vfu_wide_fp_imm_i        (vfu_wide_fp_imm_i),
    .vfu_cvt_resize_i         (vfu_cvt_resize_i),
    .vfu_vl_i                 (vfu_vl_i),
    .vfu_vstart_i             (vfu_vstart_i),
    .vfu_vtype_i              (vfu_vtype_i),

    // Issue readiness / completion
    .vfpu_ready_o             (vfpu_ready_o),
    .vfpu_vinsn_done_o        (vfpu_vinsn_done_o),

    // Operand interface (3 operands: vs2, vs1, vd_op for FMA)
    .vfpu_operand_i           (vfpu_operand_i),
    .vfpu_operand_valid_i     (vfpu_operand_valid_i),
    .vfpu_operand_ready_o     (vfpu_operand_ready_o),

    // Write-back interface
    .vfpu_result_req_o        (vfpu_result_req_o),
    .vfpu_result_id_o         (vfpu_result_id_o),
    .vfpu_result_addr_o       (vfpu_result_addr_o),
    .vfpu_result_wdata_o      (vfpu_result_wdata_o),
    .vfpu_result_be_o         (vfpu_result_be_o),
    .vfpu_result_gnt_i        (vfpu_result_gnt_i),

    // Reduction interface
    .vfpu_red_complete_o      (vfpu_red_complete_o),
    .vfpu_red_req_valid_o     (vfpu_req_valid_o),
    .vfpu_red_valid_i         (1'b0),  // Placeholder: from SLDU
    .vfpu_red_ready_o         (),      // Placeholder
    .vfpu_red_gnt_i           (vfpu_red_gnt_i),
    .vfpu_red_operand_i       (64'b0), // Placeholder: from SLDU

    // Mask interface
    .mask_i                   (mask_i),
    .mask_valid_i             (mask_valid_i),
    .mask_ready_o             (vfpu_mask_ready)
  );

endmodule
