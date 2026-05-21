// =============================================================================
// VPU_lane_sequencer.v
// Module: lane_sequencer
//
// Description:
//   Per-lane instruction sequencer. Receives vector instruction requests from
//   the global sequencer (pe_req_t), decodes them, and drives:
//     - operand_request commands to the Operand Requester (NrOperandQueues channels)
//     - vfu_operation dispatch to the Execute Wrapper (ALU/MFPU)
//     - MASKU vrgather/vcompress request forwarding
//   Tracks NrVInsn in-flight instructions. Generates pe_resp (instruction
//   completion) when ALU/MFPU vinsn_done fires.
// =============================================================================

module vpu_lane_sequencer #(
  parameter NrLanes         = 8,
  parameter NrVInsn         = 16,   // Max in-flight vector instructions
  parameter NrOperandQueues = 4,    // Number of operand read channels
  parameter ELEM_W          = 64,   // Element width in bits
  parameter LOG_VL          = 6     // log2(max VL)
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
  // pe_req Interface (from Global Sequencer)
  // Flattened pe_req_t
  // -------------------------------------------------------------------------
  input  wire                           pe_req_valid_i,
  output wire                           pe_req_ready_o,
  input  wire [NrVInsn-1:0]             pe_vinsn_running_i,

  // Instruction fields
  input  wire [3:0]                     pe_id_i,
  input  wire [7:0]                     pe_op_i,             // ara_op_e
  input  wire                           pe_vm_i,
  input  wire [2:0]                     pe_eew_vmask_i,
  input  wire [2:0]                     pe_sew_i,
  input  wire [2:0]                     pe_vfu_i,
  input  wire                           pe_scale_vl_i,
  input  wire [1:0]                     pe_vxrm_i,
  input  wire [2:0]                     pe_start_lane_i,
  input  wire [2:0]                     pe_end_lane_i,

  // Source registers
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

  // Scalar / stride
  input  wire [ELEM_W-1:0]              pe_scalar_op_i,
  input  wire                           pe_use_scalar_op_i,
  input  wire                           pe_swap_vs2_vd_op_i,
  input  wire [ELEM_W-1:0]              pe_stride_i,
  input  wire                           pe_is_stride_np2_i,

  // Destination register
  input  wire [4:0]                     pe_vd_i,
  input  wire                           pe_use_vd_i,
  input  wire [2:0]                     pe_emul_i,

  // Floating-point / conversion
  input  wire [2:0]                     pe_fp_rm_i,          // roundmode_e
  input  wire                           pe_wide_fp_imm_i,
  input  wire [1:0]                     pe_cvt_resize_i,

  // Vector length / type
  input  wire [LOG_VL-1:0]              pe_vl_i,
  input  wire [LOG_VL-1:0]              pe_vstart_i,
  input  wire [8:0]                     pe_vtype_i,
  input  wire                           pe_fault_only_first_i,

  // Hazard masks
  input  wire [NrVInsn-1:0]             pe_hazard_vs1_i,
  input  wire [NrVInsn-1:0]             pe_hazard_vs2_i,
  input  wire [NrVInsn-1:0]             pe_hazard_vm_i,
  input  wire [NrVInsn-1:0]             pe_hazard_vd_i,

  // -------------------------------------------------------------------------
  // pe_resp Interface (to Global Sequencer)
  // -------------------------------------------------------------------------
  output wire                           pe_resp_valid_o,
  output wire [3:0]                     pe_resp_id_o,

  // -------------------------------------------------------------------------
  // LSU Exception Flush
  // -------------------------------------------------------------------------
  input  wire                           lsu_ex_flush_i,
  output wire                           lsu_ex_flush_o,       // forwarded to operand_requester

  // -------------------------------------------------------------------------
  // Operand Request Interface (to Operand Requester)
  // NrOperandQueues channels, each carrying a flattened operand_request_cmd_t
  // -------------------------------------------------------------------------
  output wire [NrOperandQueues-1:0]     operand_request_valid_o,
  input  wire [NrOperandQueues-1:0]     operand_request_ready_i,

  // Flattened operand_request_cmd_t (packed, one field per all queues)
  output wire [NrOperandQueues*4-1:0]   operand_req_id_o,
  output wire [NrOperandQueues*5-1:0]   operand_req_vs_o,
  output wire [NrOperandQueues-1:0]     operand_req_scale_vl_o,
  output wire [NrOperandQueues*2-1:0]   operand_req_cvt_resize_o,
  output wire [NrOperandQueues-1:0]     operand_req_is_reduct_o,
  output wire [NrOperandQueues-1:0]     operand_req_is_slide_o,
  output wire [NrOperandQueues*3-1:0]   operand_req_eew_o,
  output wire [NrOperandQueues*2-1:0]   operand_req_conv_o,
  output wire [NrOperandQueues*3-1:0]   operand_req_target_fu_o,
  output wire [NrOperandQueues*9-1:0]   operand_req_vtype_o,
  output wire [NrOperandQueues*LOG_VL-1:0] operand_req_vl_o,
  output wire [NrOperandQueues*LOG_VL-1:0] operand_req_vstart_o,
  output wire [NrOperandQueues*NrVInsn-1:0] operand_req_hazard_o,

  // -------------------------------------------------------------------------
  // VFU Operation Dispatch (to Execute Wrapper)
  // Flattened vfu_operation_t
  // -------------------------------------------------------------------------
  output wire                           vfu_operation_valid_o,
  output wire [3:0]                     vfu_op_id_o,
  output wire [7:0]                     vfu_op_o,
  output wire                           vfu_vm_o,
  output wire                           vfu_use_vs1_o,
  output wire                           vfu_use_vs2_o,
  output wire                           vfu_use_vd_op_o,
  output wire [ELEM_W-1:0]              vfu_scalar_op_o,
  output wire                           vfu_use_scalar_op_o,
  output wire [2:0]                     vfu_vfu_o,            // vfu_e
  output wire [4:0]                     vfu_vd_o,
  output wire                           vfu_use_vd_o,
  output wire                           vfu_swap_vs2_vd_op_o,
  output wire [2:0]                     vfu_fp_rm_o,
  output wire                           vfu_wide_fp_imm_o,
  output wire [1:0]                     vfu_cvt_resize_o,
  output wire [LOG_VL-1:0]              vfu_vl_o,
  output wire [LOG_VL-1:0]              vfu_vstart_o,
  output wire [8:0]                     vfu_vtype_o,

  // Execute Wrapper readiness / completion feedback
  input  wire                           alu_ready_i,
  input  wire [NrVInsn-1:0]             alu_vinsn_done_i,
  output wire                           alu_vinsn_done_o,     // lane-level done to dispatcher
  input  wire                           mfpu_ready_i,
  input  wire [NrVInsn-1:0]             mfpu_vinsn_done_i,
  output wire                           mfpu_vinsn_done_o,

  // -------------------------------------------------------------------------
  // MASKU vrgather / vcompress Request Interface
  // -------------------------------------------------------------------------
  input  wire                           masku_vrgat_req_valid_i,
  output wire                           masku_vrgat_req_ready_o,
  input  wire [4:0]                     masku_vrgat_req_id_i,
  input  wire [11:0]                    masku_vrgat_req_addr_i,  // ADDR_W = 12
  input  wire [2:0]                     masku_vrgat_req_eew_i,
  input  wire [1:0]                     masku_vrgat_req_offset_i
);

  // =========================================================================
  // Internal Signals and Registers
  // =========================================================================

  // Instruction issue window - stores issued instructions
  reg [3:0]   issue_window_id      [0:NrVInsn-1];
  reg [7:0]   issue_window_op      [0:NrVInsn-1];
  reg         issue_window_vm      [0:NrVInsn-1];
  reg [2:0]   issue_window_vfu     [0:NrVInsn-1];
  reg         issue_window_valid   [0:NrVInsn-1];
  reg [2:0]   issue_window_sew     [0:NrVInsn-1];
  reg [LOG_VL-1:0] issue_window_vl [0:NrVInsn-1];
  reg [LOG_VL-1:0] issue_window_vstart [0:NrVInsn-1];
  reg [8:0]   issue_window_vtype   [0:NrVInsn-1];
  // Additional fields needed for dispatch (CRITICAL FIX)
  reg         issue_window_use_vs1 [0:NrVInsn-1];
  reg         issue_window_use_vs2 [0:NrVInsn-1];
  reg         issue_window_use_vd_op [0:NrVInsn-1];
  reg [4:0]   issue_window_vd      [0:NrVInsn-1];
  reg         issue_window_use_vd  [0:NrVInsn-1];
  reg [ELEM_W-1:0] issue_window_scalar_op [0:NrVInsn-1];
  reg         issue_window_use_scalar_op [0:NrVInsn-1];
  reg         issue_window_swap_vs2_vd_op [0:NrVInsn-1];
  reg [2:0]   issue_window_fp_rm   [0:NrVInsn-1];
  reg         issue_window_wide_fp_imm [0:NrVInsn-1];
  reg [1:0]   issue_window_cvt_resize [0:NrVInsn-1];

  // Instruction completion tracking
  reg [NrVInsn-1:0] instr_completed;
  wire [NrVInsn-1:0] instr_done;

  // Operand queue state
  reg [2:0]   opqueue_beat        [0:NrOperandQueues-1];
  reg [NrVInsn-1:0] opqueue_busy   [0:NrOperandQueues-1];

  // Current dispatch state
  reg         vfu_dispatch_alu;
  wire        can_issue;
  wire        issue_vs1, issue_vs2, issue_vm, issue_vd;

  // Latched dispatch information (for stable output during valid period)
  reg [3:0]   vfu_op_id_latched;  // FIXED: 4 bits, not 8
  reg         vfu_operation_valid_r;  // For edge detection
  
  // Latched completion information (for stable output during valid period)
  reg [3:0]   pe_resp_id_latched;
  reg         pe_resp_valid_latched;
  reg         completion_valid_r;  // For edge detection
  reg         resp_valid_was_pulsed;  // Track if we just pulsed to create one-cycle behavior

  // Latched source register numbers for operand requests.
  // Held valid until operand_request_ready_i fires so the single-port VRF
  // arbiter can serialise reads across multiple cycles.
  reg [4:0]   pending_vs1;
  reg [4:0]   pending_vs2;
  reg         req0_pending;
  reg         req1_pending;

  // Find first free instruction slot
  integer i, j, k;
  integer free_slot;
  wire [3:0] free_slot_w;





  // =========================================================================
  // Instruction Issue Logic
  // =========================================================================

  // Find the first free issue window slot
  always @(*) begin
    free_slot = NrVInsn;
    for (i = 0; i < NrVInsn; i = i + 1) begin
      if (!issue_window_valid[i] && free_slot == NrVInsn) begin
        free_slot = i;
      end
    end
  end

  assign free_slot_w = free_slot[3:0];

  // Check if this instruction falls within the lane's range
  wire lane_in_range;
  assign lane_in_range = (lane_id_i >= pe_start_lane_i) && (lane_id_i <= pe_end_lane_i);

  // Determine hazards for this instruction (CRITICAL FIX #1)
  wire [NrVInsn-1:0] hazard_mask;
  assign hazard_mask = pe_hazard_vs1_i | pe_hazard_vs2_i | pe_hazard_vm_i | pe_hazard_vd_i;

  // Can only issue if:
  // - pe_req_valid is high
  // - lane ID in range
  // - free slot exists
  // - hazards resolved (CRITICAL FIX #1)
  // - instruction ID not already running (CRITICAL FIX #2)
  assign can_issue = pe_req_valid_i && 
                     lane_in_range && 
                     (free_slot < NrVInsn) &&
                     (hazard_mask == {NrVInsn{1'b0}}) &&  // All hazards resolved
                     !pe_vinsn_running_i[pe_id_i];         // ID not already running
  assign pe_req_ready_o = can_issue;

  // Issue new instruction
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      for (i = 0; i < NrVInsn; i = i + 1) begin
        issue_window_valid[i] <= 1'b0;
      end
    end else begin
      // Clear completed instructions (CRITICAL FIX #7)
      for (i = 0; i < NrVInsn; i = i + 1) begin
        if (instr_done[i]) begin
          issue_window_valid[i] <= 1'b0;  // Use done signal, not running flag
        end
      end

      // Issue new instruction if ready
      if (can_issue) begin
        issue_window_id[free_slot]     <= pe_id_i;
        issue_window_op[free_slot]     <= pe_op_i;
        issue_window_vm[free_slot]     <= pe_vm_i;
        issue_window_vfu[free_slot]    <= pe_vfu_i;
        issue_window_sew[free_slot]    <= pe_sew_i;
        issue_window_vl[free_slot]     <= pe_vl_i;
        issue_window_vstart[free_slot] <= pe_vstart_i;
        issue_window_vtype[free_slot]  <= pe_vtype_i;
        // Store dispatch-related fields (CRITICAL FIX #4, #5)
        issue_window_use_vs1[free_slot] <= pe_use_vs1_i;
        issue_window_use_vs2[free_slot] <= pe_use_vs2_i;
        issue_window_use_vd_op[free_slot] <= pe_use_vd_op_i;
        issue_window_vd[free_slot]     <= pe_vd_i;
        issue_window_use_vd[free_slot] <= pe_use_vd_i;
        issue_window_scalar_op[free_slot] <= pe_scalar_op_i;
        issue_window_use_scalar_op[free_slot] <= pe_use_scalar_op_i;
        issue_window_swap_vs2_vd_op[free_slot] <= pe_swap_vs2_vd_op_i;
        issue_window_fp_rm[free_slot]  <= pe_fp_rm_i;
        issue_window_wide_fp_imm[free_slot] <= pe_wide_fp_imm_i;
        issue_window_cvt_resize[free_slot] <= pe_cvt_resize_i;
        issue_window_valid[free_slot]  <= 1'b1;
      end
    end
  end

  // =========================================================================
  // Operand Request Generation
  // =========================================================================

  // Operand request signals (combinational logic)
  wire [3:0]  req0_id    = pe_id_i;
  wire        req0_valid = req0_pending;   // held until operand_request_ready_i[0]
  wire [4:0]  req0_vs    = pending_vs1;   // latched at instruction issue
  wire [2:0]  req0_eew   = pe_eew_vs1_i;
  wire [1:0]  req0_conv  = pe_conversion_vs1_i;

  wire [3:0]  req1_id    = pe_id_i;
  wire        req1_valid = req1_pending;   // held until operand_request_ready_i[1]
  wire [4:0]  req1_vs    = pending_vs2;   // latched at instruction issue
  wire [2:0]  req1_eew   = pe_eew_vs2_i;
  wire [1:0]  req1_conv  = pe_conversion_vs2_i;

  wire [3:0]  req2_id    = pe_id_i;
  wire        req2_valid = pe_vm_i | pe_use_vd_op_i;
  wire [4:0]  req2_vs    = pe_vm_i ? 5'd0 : pe_vd_i;
  wire [2:0]  req2_eew   = pe_vm_i ? pe_eew_vmask_i : pe_eew_vd_op_i;
  wire [1:0]  req2_conv  = 2'b00;

  wire [3:0]  req3_id    = masku_vrgat_req_id_i[3:0];  // FIXED: proper width
  wire        req3_valid = masku_vrgat_req_valid_i;
  wire [4:0]  req3_vs    = masku_vrgat_req_id_i;
  wire [2:0]  req3_eew   = masku_vrgat_req_eew_i;
  wire [1:0]  req3_conv  = 2'b00;

  // Assign operand request outputs for Queue 0 (VS1)
  // CRITICAL FIX #3: VALID should NOT depend on READY
  assign operand_request_valid_o[0] = req0_valid;  // FIXED: removed && operand_request_ready_i[0]
  assign operand_req_id_o[3:0] = req0_id;
  assign operand_req_vs_o[4:0] = req0_vs;
  assign operand_req_scale_vl_o[0] = pe_scale_vl_i;
  assign operand_req_cvt_resize_o[1:0] = pe_cvt_resize_i;
  assign operand_req_is_reduct_o[0] = 1'b0;
  assign operand_req_is_slide_o[0] = 1'b0;
  assign operand_req_eew_o[2:0] = req0_eew;
  assign operand_req_conv_o[1:0] = req0_conv;
  assign operand_req_target_fu_o[2:0] = 3'b000;
  assign operand_req_vtype_o[8:0] = pe_vtype_i;
  assign operand_req_vl_o[LOG_VL-1:0] = pe_vl_i;
  assign operand_req_vstart_o[LOG_VL-1:0] = pe_vstart_i;
  assign operand_req_hazard_o[NrVInsn-1:0] = pe_hazard_vs1_i;

  // Assign operand request outputs for Queue 1 (VS2)
  assign operand_request_valid_o[1] = req1_valid;  // FIXED: removed && operand_request_ready_i[1]
  assign operand_req_id_o[7:4] = req1_id;
  assign operand_req_vs_o[9:5] = req1_vs;
  assign operand_req_scale_vl_o[1] = pe_scale_vl_i;
  assign operand_req_cvt_resize_o[3:2] = pe_cvt_resize_i;
  assign operand_req_is_reduct_o[1] = 1'b0;
  assign operand_req_is_slide_o[1] = 1'b0;
  assign operand_req_eew_o[5:3] = req1_eew;
  assign operand_req_conv_o[3:2] = req1_conv;
  assign operand_req_target_fu_o[5:3] = 3'b000;
  assign operand_req_vtype_o[17:9] = pe_vtype_i;
  assign operand_req_vl_o[2*LOG_VL-1:LOG_VL] = pe_vl_i;
  assign operand_req_vstart_o[2*LOG_VL-1:LOG_VL] = pe_vstart_i;
  assign operand_req_hazard_o[2*NrVInsn-1:NrVInsn] = pe_hazard_vs2_i;

  // Assign operand request outputs for Queue 2 (Mask or VD)
  assign operand_request_valid_o[2] = req2_valid;  // FIXED: removed && operand_request_ready_i[2]
  assign operand_req_id_o[11:8] = req2_id;
  assign operand_req_vs_o[14:10] = req2_vs;
  assign operand_req_scale_vl_o[2] = pe_scale_vl_i;
  assign operand_req_cvt_resize_o[5:4] = pe_cvt_resize_i;
  assign operand_req_is_reduct_o[2] = 1'b0;
  assign operand_req_is_slide_o[2] = 1'b0;
  assign operand_req_eew_o[8:6] = req2_eew;
  assign operand_req_conv_o[5:4] = req2_conv;
  assign operand_req_target_fu_o[8:6] = 3'b000;
  assign operand_req_vtype_o[26:18] = pe_vtype_i;
  assign operand_req_vl_o[3*LOG_VL-1:2*LOG_VL] = pe_vl_i;
  assign operand_req_vstart_o[3*LOG_VL-1:2*LOG_VL] = pe_vstart_i;
  assign operand_req_hazard_o[3*NrVInsn-1:2*NrVInsn] = pe_vm_i ? pe_hazard_vm_i : pe_hazard_vd_i;

  // Assign operand request outputs for Queue 3 (MASKU)
  assign operand_request_valid_o[3] = req3_valid;  // FIXED: removed && operand_request_ready_i[3]
  assign operand_req_id_o[15:12] = req3_id;
  assign operand_req_vs_o[19:15] = req3_vs;
  assign operand_req_scale_vl_o[3] = 1'b0;
  assign operand_req_cvt_resize_o[7:6] = 2'b00;
  assign operand_req_is_reduct_o[3] = 1'b0;
  assign operand_req_is_slide_o[3] = 1'b0;
  assign operand_req_eew_o[11:9] = req3_eew;
  assign operand_req_conv_o[7:6] = req3_conv;
  assign operand_req_target_fu_o[11:9] = 3'b010;
  assign operand_req_vtype_o[35:27] = pe_vtype_i;
  assign operand_req_vl_o[4*LOG_VL-1:3*LOG_VL] = pe_vl_i;
  assign operand_req_vstart_o[4*LOG_VL-1:3*LOG_VL] = pe_vstart_i;
  assign operand_req_hazard_o[4*NrVInsn-1:3*NrVInsn] = {NrVInsn{1'b0}};

  // MASKU vrgather request ready signal
  assign masku_vrgat_req_ready_o = operand_request_ready_i[3];

  // =========================================================================
  // Operand Request Pending State
  //
  // Latch vs1/vs2 register numbers when the instruction is accepted.
  // Hold req*_pending high until operand_request_ready_i fires (handshake).
  // After the handshake the operand requester owns the request and reads all
  // elements autonomously, so the sequencer can safely de-assert valid.
  // =========================================================================
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      req0_pending <= 1'b0;
      req1_pending <= 1'b0;
      pending_vs1  <= 5'b0;
      pending_vs2  <= 5'b0;
    end else begin
      // Latch register numbers and raise pending on instruction accept
      if (can_issue) begin
        if (pe_use_vs1_i) begin
          req0_pending <= 1'b1;
          pending_vs1  <= pe_vs1_i;
        end
        if (pe_use_vs2_i) begin
          req1_pending <= 1'b1;
          pending_vs2  <= pe_vs2_i;
        end
      end
      // Clear pending once the operand requester accepts (ready handshake)
      if (req0_pending && operand_request_ready_i[0]) req0_pending <= 1'b0;
      if (req1_pending && operand_request_ready_i[1]) req1_pending <= 1'b0;
    end
  end

  // =========================================================================
  // VFU Operation Dispatch Logic
  // =========================================================================

  // Priority: alternate between ALU and MFPU for round-robin dispatch
  // LATCH op_id ONLY on rising edge of valid (not every cycle it's high)
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vfu_dispatch_alu <= 1'b1;
      vfu_operation_valid_r <= 1'b0;
      vfu_op_id_latched <= 4'b0;  // FIXED: 4 bits, was 8
    end else begin
      // Store previous valid state for edge detection
      vfu_operation_valid_r <= vfu_operation_valid_o;
      
      // Only latch op_id on RISING EDGE of valid (transition from 0→1)
      if (vfu_operation_valid_o && !vfu_operation_valid_r) begin
        vfu_op_id_latched <= issue_window_id[dispatch_idx_w];
        vfu_dispatch_alu <= ~vfu_dispatch_alu;
      end
    end
  end

  // Find first valid instruction in issue window for dispatch
  wire [3:0] dispatch_idx_w;
  wire dispatch_found_w;
  
  // Explicitly check for any valid instruction (Verilator compatible)
  assign dispatch_found_w = issue_window_valid[0] || issue_window_valid[1] || issue_window_valid[2] ||
                            issue_window_valid[3] || issue_window_valid[4] || issue_window_valid[5] ||
                            issue_window_valid[6] || issue_window_valid[7] || issue_window_valid[8] ||
                            issue_window_valid[9] || issue_window_valid[10] || issue_window_valid[11] ||
                            issue_window_valid[12] || issue_window_valid[13] || issue_window_valid[14] ||
                            issue_window_valid[15];

  // Priority encoder for first valid instruction
  assign dispatch_idx_w = (issue_window_valid[0] ? 4'd0 :
                           issue_window_valid[1] ? 4'd1 :
                           issue_window_valid[2] ? 4'd2 :
                           issue_window_valid[3] ? 4'd3 :
                           issue_window_valid[4] ? 4'd4 :
                           issue_window_valid[5] ? 4'd5 :
                           issue_window_valid[6] ? 4'd6 :
                           issue_window_valid[7] ? 4'd7 :
                           issue_window_valid[8] ? 4'd8 :
                           issue_window_valid[9] ? 4'd9 :
                           issue_window_valid[10] ? 4'd10 :
                           issue_window_valid[11] ? 4'd11 :
                           issue_window_valid[12] ? 4'd12 :
                           issue_window_valid[13] ? 4'd13 :
                           issue_window_valid[14] ? 4'd14 :
                           issue_window_valid[15] ? 4'd15 : 4'd0);

  // Check if dispatchable - CRITICAL FIX #6: Check VFU type matches ready signal
  wire can_dispatch_alu = alu_ready_i && (issue_window_vfu[dispatch_idx_w] == 3'd0);  // ALU = 0
  wire can_dispatch_mfpu = mfpu_ready_i && (issue_window_vfu[dispatch_idx_w] == 3'd1); // MFPU = 1
  wire can_dispatch = dispatch_found_w && ((vfu_dispatch_alu && can_dispatch_alu) || 
                                           (!vfu_dispatch_alu && can_dispatch_mfpu));

  // VFU operation dispatch outputs - CRITICAL FIX #4, #5: Use stored window values, not pe_* inputs
  assign vfu_operation_valid_o = can_dispatch;
  assign vfu_op_id_o = vfu_op_id_latched;  // Use latched value for stability
  assign vfu_op_o = issue_window_op[dispatch_idx_w];
  assign vfu_vm_o = issue_window_vm[dispatch_idx_w];
  assign vfu_use_vs1_o = issue_window_use_vs1[dispatch_idx_w];  // FIXED: from window
  assign vfu_use_vs2_o = issue_window_use_vs2[dispatch_idx_w];  // FIXED: from window
  assign vfu_use_vd_op_o = issue_window_use_vd_op[dispatch_idx_w];  // FIXED: from window
  assign vfu_scalar_op_o = issue_window_scalar_op[dispatch_idx_w];  // FIXED: from window
  assign vfu_use_scalar_op_o = issue_window_use_scalar_op[dispatch_idx_w];  // FIXED: from window
  assign vfu_vfu_o = issue_window_vfu[dispatch_idx_w];
  assign vfu_vd_o = issue_window_vd[dispatch_idx_w];  // FIXED: from window
  assign vfu_use_vd_o = issue_window_use_vd[dispatch_idx_w];  // FIXED: from window
  assign vfu_swap_vs2_vd_op_o = issue_window_swap_vs2_vd_op[dispatch_idx_w];  // FIXED: from window
  assign vfu_fp_rm_o = issue_window_fp_rm[dispatch_idx_w];  // FIXED: from window
  assign vfu_wide_fp_imm_o = issue_window_wide_fp_imm[dispatch_idx_w];  // FIXED: from window
  assign vfu_cvt_resize_o = issue_window_cvt_resize[dispatch_idx_w];  // FIXED: from window
  assign vfu_vl_o = issue_window_vl[dispatch_idx_w];
  assign vfu_vstart_o = issue_window_vstart[dispatch_idx_w];
  assign vfu_vtype_o = issue_window_vtype[dispatch_idx_w];

  // =========================================================================
  // Completion and Response Logic
  // =========================================================================

  // Track which instruction IDs have completed
  genvar comp_idx;
  generate
    for (comp_idx = 0; comp_idx < NrVInsn; comp_idx = comp_idx + 1) begin : completion_tracking
      assign instr_done[comp_idx] = alu_vinsn_done_i[comp_idx] | mfpu_vinsn_done_i[comp_idx];
    end
  endgenerate

  // Find first completed instruction
  wire [3:0] completed_idx_w;
  wire completion_valid_w;

  assign completion_valid_w = |instr_done;

  assign completed_idx_w = (instr_done[0] ? 4'd0 :
                            instr_done[1] ? 4'd1 :
                            instr_done[2] ? 4'd2 :
                            instr_done[3] ? 4'd3 :
                            instr_done[4] ? 4'd4 :
                            instr_done[5] ? 4'd5 :
                            instr_done[6] ? 4'd6 :
                            instr_done[7] ? 4'd7 :
                            instr_done[8] ? 4'd8 :
                            instr_done[9] ? 4'd9 :
                            instr_done[10] ? 4'd10 :
                            instr_done[11] ? 4'd11 :
                            instr_done[12] ? 4'd12 :
                            instr_done[13] ? 4'd13 :
                            instr_done[14] ? 4'd14 :
                            instr_done[15] ? 4'd15 : 4'd0);

  // Latch completion response for stability - PROPER ready-valid handshake
  // CRITICAL: pe_resp_id_o must be held STABLE during pe_resp_valid_o pulse
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      completion_valid_r <= 1'b0;
      pe_resp_valid_latched <= 1'b0;
      pe_resp_id_latched <= 4'b0;
      resp_valid_was_pulsed <= 1'b0;
    end else begin
      // Track previous completion valid flag
      completion_valid_r <= completion_valid_w;
      
      // Track if we asserted valid in previous cycle (for one-cycle pulse)
      resp_valid_was_pulsed <= pe_resp_valid_latched;
      
      // STATE MACHINE for clean response handshake:
      
      // DETECT: Rising edge of completion signal
      if (completion_valid_w && !completion_valid_r) begin
        // Capture instruction ID and assert valid
        pe_resp_id_latched <= completed_idx_w;  // LATCH ID HERE
        pe_resp_valid_latched <= 1'b1;          // Create pulse
      end 
      // CLEAR: In the cycle AFTER we asserted valid, clear it (one-cycle pulse)
      else if (resp_valid_was_pulsed) begin
        pe_resp_valid_latched <= 1'b0;  // Clear pulse after one cycle
        // pe_resp_id_latched remains stable (do NOT change it)
      end
      // HOLD: Do nothing else - ID and valid stay as they are
      
    end
  end

  // Output the stable, latched response signals (NO combinational logic)
  assign pe_resp_valid_o = pe_resp_valid_latched;  // Registered: clean one-cycle pulse
  assign pe_resp_id_o = pe_resp_id_latched;         // Registered: stable throughout pulse

  // Forward ALU/MFPU done signals
  assign alu_vinsn_done_o = |alu_vinsn_done_i;
  assign mfpu_vinsn_done_o = |mfpu_vinsn_done_i;

  // LSU exception flush forwarding
  assign lsu_ex_flush_o = lsu_ex_flush_i;

  // =========================================================================
  // DEBUG MONITOR — Operand Request Generation
  // =========================================================================
  always @(posedge clk_i) begin
    // Show when a new instruction is accepted — register numbers are latched here
    if (can_issue) begin
      $display("[SEQ][ISSUE]  id=%0d  vs1=v%0d(use=%0b)  vs2=v%0d(use=%0b)  vd=v%0d  vl=%0d  slot=%0d",
               pe_id_i, pe_vs1_i, pe_use_vs1_i,
               pe_vs2_i, pe_use_vs2_i,
               pe_vd_i, pe_vl_i, free_slot);
    end
    // Show latched request outputs each cycle they are valid
    if (operand_request_valid_o[0]) begin
      $display("[SEQ][OPREQ0] pending_vs1=v%0d  ready_i=%0b",
               pending_vs1, operand_request_ready_i[0]);
    end
    if (operand_request_valid_o[1]) begin
      $display("[SEQ][OPREQ1] pending_vs2=v%0d  ready_i=%0b",
               pending_vs2, operand_request_ready_i[1]);
    end
    // Show when both queues go idle (both handshakes complete)
    if (!operand_request_valid_o[0] && !operand_request_valid_o[1] && rst_ni) begin
      $display("[SEQ][OPREQ]  both queues idle (req0_pending=%0b req1_pending=%0b)",
               req0_pending, req1_pending);
    end
  end

endmodule
