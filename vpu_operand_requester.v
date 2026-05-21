// =============================================================================
// VPU_operand_requester.v
// Module: operand_requester
//
// Description:
//   Manages all VRF read/write access arbitration for the single-bank per-lane
//   register file. Receives operand_request commands from the lane_sequencer,
//   arbitrates bank access cycles, and issues operand_queue_cmd_t to the
//   operand_queues_stage.
//
//   Also handles all write-back grant/response ports from:
//     ALU, MFPU, MASKU, SLDU (slide unit), LDU (load unit)
//   Each of these drives data into the VRF via this module.
// =============================================================================

module vpu_operand_requester #(
  parameter NrLanes         = 8,
  parameter NrBanks         = 1,    // Banks per lane (1 for single-bank)
  parameter NrOperandQueues = 4,
  parameter NrVInsn         = 16,
  parameter ELEM_W          = 64,
  parameter ADDR_W          = 8,   // VRF byte-address width per lane
  parameter LOG_VL          = 6
)(
  // -------------------------------------------------------------------------
  // Clock / Reset
  // -------------------------------------------------------------------------
  input  wire                           clk_i,
  input  wire                           rst_ni,

  // -------------------------------------------------------------------------
  // Global hazard table (from global sequencer)
  // -------------------------------------------------------------------------
  input  wire [NrVInsn-1:0]             global_hazard_table_i,

  // -------------------------------------------------------------------------
  // Operand Request Interface (from Lane Sequencer)
  // -------------------------------------------------------------------------
  input  wire [NrOperandQueues-1:0]     operand_request_valid_i,
  output wire [NrOperandQueues-1:0]     operand_request_ready_o,

  // Flattened operand_request_cmd_t fields
  input  wire [NrOperandQueues*4-1:0]   operand_req_id_i,
  input  wire [NrOperandQueues*5-1:0]   operand_req_vs_i,
  input  wire [NrOperandQueues-1:0]     operand_req_scale_vl_i,
  input  wire [NrOperandQueues*2-1:0]   operand_req_cvt_resize_i,
  input  wire [NrOperandQueues-1:0]     operand_req_is_reduct_i,
  input  wire [NrOperandQueues-1:0]     operand_req_is_slide_i,
  input  wire [NrOperandQueues*3-1:0]   operand_req_eew_i,
  input  wire [NrOperandQueues*2-1:0]   operand_req_conv_i,
  input  wire [NrOperandQueues*3-1:0]   operand_req_target_fu_i, //receives from lane seuquencer, tells the target fu of the current instruction
  input  wire [NrOperandQueues*9-1:0]   operand_req_vtype_i,
  input  wire [NrOperandQueues*LOG_VL-1:0] operand_req_vl_i,
  input  wire [NrOperandQueues*LOG_VL-1:0] operand_req_vstart_i,
  input  wire [NrOperandQueues*NrVInsn-1:0] operand_req_hazard_i,

  // -------------------------------------------------------------------------
  // LSU Exception Flush (pipeline kill)
  // -------------------------------------------------------------------------
  input  wire                           lsu_ex_flush_i,
  output wire                           lsu_ex_flush_o,    
  
     // forwarded to operand_queues_stage

  // -------------------------------------------------------------------------
  // VRF Interface (single bank, write mux output + read address)
  // -------------------------------------------------------------------------
  output wire                           vrf_req_o,
  output wire [ADDR_W-1:0]              vrf_addr_o,
  output wire                           vrf_wen_o,
  output wire [ELEM_W-1:0]              vrf_wdata_o,
  output wire [ELEM_W/8-1:0]            vrf_be_o,
  output wire [3:0]                     vrf_tgt_opqueue_o,    // opqueue_e

  // -------------------------------------------------------------------------
  // Operand Queue Command Interface (to Operand Queues Stage)
  // -------------------------------------------------------------------------
  output wire [NrOperandQueues-1:0]     operand_issued_o,
  input  wire [NrOperandQueues-1:0]     operand_queue_ready_i,

  // Flattened operand_queue_cmd_t fields
  output wire [NrOperandQueues*4-1:0]   opqueue_cmd_id_o,
  output wire [NrOperandQueues*3-1:0]   opqueue_cmd_eew_o,
  output wire [NrOperandQueues*LOG_VL-1:0] opqueue_cmd_elem_count_o,
  output wire [NrOperandQueues*2-1:0]   opqueue_cmd_conv_o,
  output wire [NrOperandQueues*2-1:0]   opqueue_cmd_ntr_red_o,
  output wire [NrOperandQueues-1:0]     opqueue_cmd_is_reduct_o,
  output wire [NrOperandQueues*3-1:0]   opqueue_cmd_target_fu_o,
  output wire [NrOperandQueues-1:0]     opqueue_cmd_valid_o,

  // -------------------------------------------------------------------------
  // ALU Writeback Interface
  // -------------------------------------------------------------------------
  input  wire                           alu_result_req_i,
  input  wire [3:0]                     alu_result_id_i,
  input  wire [ADDR_W-1:0]              alu_result_addr_i,
  input  wire [ELEM_W-1:0]              alu_result_wdata_i,
  input  wire [ELEM_W/8-1:0]            alu_result_be_i,
  output wire                           alu_result_gnt_o,

  // -------------------------------------------------------------------------
  // MFPU Writeback Interface
  // -------------------------------------------------------------------------
  input  wire                           mfpu_result_req_i,
  input  wire [3:0]                     mfpu_result_id_i,
  input  wire [ADDR_W-1:0]              mfpu_result_addr_i,
  input  wire [ELEM_W-1:0]              mfpu_result_wdata_i,
  input  wire [ELEM_W/8-1:0]            mfpu_result_be_i,
  output wire                           mfpu_result_gnt_o,

  // -------------------------------------------------------------------------
  // VFPU Writeback Interface
  // -------------------------------------------------------------------------
  input  wire                           vfpu_result_req_i,
  input  wire [3:0]                     vfpu_result_id_i,
  input  wire [ADDR_W-1:0]              vfpu_result_addr_i,
  input  wire [ELEM_W-1:0]              vfpu_result_wdata_i,
  input  wire [ELEM_W/8-1:0]            vfpu_result_be_i,
  output wire                           vfpu_result_gnt_o,

  // -------------------------------------------------------------------------
  // MASKU Writeback Interface
  // -------------------------------------------------------------------------
  input  wire                           masku_result_req_i,
  input  wire [4:0]                     masku_result_id_i,        // 5 bits (REG_W) for register IDs
  input  wire [ADDR_W-1:0]              masku_result_addr_i,
  input  wire [ELEM_W-1:0]              masku_result_wdata_i,
  input  wire [ELEM_W/8-1:0]            masku_result_be_i,
  output wire                           masku_result_gnt_o,
  output wire                           masku_result_final_gnt_o,

  // -------------------------------------------------------------------------
  // SLDU Writeback Interface
  // -------------------------------------------------------------------------
  input  wire                           sldu_result_req_i,
  input  wire [4:0]                     sldu_result_id_i,         // 5 bits (REG_W) for register IDs
  input  wire [ADDR_W-1:0]              sldu_result_addr_i,
  input  wire [ELEM_W-1:0]              sldu_result_wdata_i,
  input  wire [ELEM_W/8-1:0]            sldu_result_be_i,
  output wire                           sldu_result_gnt_o,
  output wire                           sldu_result_final_gnt_o,

  // -------------------------------------------------------------------------
  // LDU (Load Unit) Writeback Interface
  // -------------------------------------------------------------------------
  input  wire                           ldu_result_req_i,
  input  wire [3:0]                     ldu_result_id_i,          // 4 bits for NrVInsn=16 instruction IDs
  input  wire [ADDR_W-1:0]              ldu_result_addr_i,
  input  wire [ELEM_W-1:0]              ldu_result_wdata_i,
  input  wire [ELEM_W/8-1:0]            ldu_result_be_i,
  output wire                           ldu_result_gnt_o,
  output wire                           ldu_result_final_gnt_o
);

  // =========================================================================
  // 1. READ ARBITRATION (Round-robin across NrOperandQueues)
  // =========================================================================
  reg [2:0] read_rr_pointer;

  wire operand_any_request;

  // Round-robin arbitration using request vector rotation:
  //   1. Double the request vector so a sliding window always captures 4 bits
  //      starting at read_rr_pointer without wrapping logic.
  //   2. Priority-encode the rotated window (bit 0 = highest priority).
  //   3. Translate the rotated index back to the real queue index.
  wire [2*NrOperandQueues-1:0] req_doubled = {operand_request_valid_i,
                                               operand_request_valid_i};
  wire [NrOperandQueues-1:0]   req_rotated = req_doubled[read_rr_pointer +: NrOperandQueues];

  // Priority encode the rotated window (lowest bit wins)
  wire [2:0] rotated_sel = req_rotated[0] ? 3'd0 :
                           req_rotated[1] ? 3'd1 :
                           req_rotated[2] ? 3'd2 :
                           req_rotated[3] ? 3'd3 : 3'd0;

  // Translate back to actual queue index
  wire [2:0] selected_queue_index = (rotated_sel + read_rr_pointer) % NrOperandQueues;

  assign operand_any_request = |operand_request_valid_i;

  wire [NrOperandQueues-1:0] operand_selected = (1'b1 << selected_queue_index);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      read_rr_pointer <= 3'h0;
    end else begin
      if (operand_any_request) begin
        read_rr_pointer <= (selected_queue_index + 1) % NrOperandQueues;
      end
    end
  end

  // =========================================================================
  // 2. READ COMMAND EXTRACTION (Demux selected queue's operand request)
  // =========================================================================
  wire [3:0]   operand_req_id_selected;
  wire [4:0]   operand_req_vs_selected;
  wire         operand_req_scale_vl_selected;
  wire [1:0]   operand_req_cvt_resize_selected;
  wire         operand_req_is_reduct_selected;
  wire         operand_req_is_slide_selected;
  wire [2:0]   operand_req_eew_selected;
  wire [1:0]   operand_req_conv_selected;
  wire [2:0]   operand_req_target_fu_selected;
  wire [8:0]   operand_req_vtype_selected;
  wire [LOG_VL-1:0] operand_req_vl_selected;
  wire [LOG_VL-1:0] operand_req_vstart_selected;
  wire [NrVInsn-1:0] operand_req_hazard_selected;

  // Direct index into packed arrays using selected_queue_index.
  // Replaces the broken self-referential mux generate that caused X propagation.
  assign operand_req_id_selected        = operand_req_id_i       [selected_queue_index*4      +: 4];
  assign operand_req_vs_selected        = operand_req_vs_i       [selected_queue_index*5      +: 5];
  assign operand_req_scale_vl_selected  = operand_req_scale_vl_i [selected_queue_index];
  assign operand_req_cvt_resize_selected= operand_req_cvt_resize_i[selected_queue_index*2     +: 2];
  assign operand_req_is_reduct_selected = operand_req_is_reduct_i [selected_queue_index];
  assign operand_req_is_slide_selected  = operand_req_is_slide_i  [selected_queue_index];
  assign operand_req_eew_selected       = operand_req_eew_i       [selected_queue_index*3      +: 3];
  assign operand_req_conv_selected      = operand_req_conv_i      [selected_queue_index*2      +: 2];
  assign operand_req_target_fu_selected = operand_req_target_fu_i [selected_queue_index*3      +: 3];
  assign operand_req_vtype_selected     = operand_req_vtype_i     [selected_queue_index*9      +: 9];
  assign operand_req_vl_selected        = operand_req_vl_i        [selected_queue_index*LOG_VL +: LOG_VL];
  assign operand_req_vstart_selected    = operand_req_vstart_i    [selected_queue_index*LOG_VL +: LOG_VL];
  assign operand_req_hazard_selected    = operand_req_hazard_i    [selected_queue_index*NrVInsn+: NrVInsn];

  // =========================================================================
  // 3. WAW HAZARD CHECK (Check if destination register is in-flight)
  // =========================================================================
  wire waw_hazard_detected = |(global_hazard_table_i & operand_req_hazard_selected);

  // =========================================================================
  // 4. VRF ADDRESS GENERATION (Single bank, base + element offset)
  // =========================================================================
  wire [ADDR_W-1:0] vrf_read_addr = {operand_req_vs_selected, 3'b0};  // Base register address

  // =========================================================================
  // 5. READ PORT READY LOGIC
  // =========================================================================
  wire operand_can_issue = operand_any_request && !waw_hazard_detected;

  generate
    for (genvar i = 0; i < NrOperandQueues; i++) begin : gen_operand_ready
      assign operand_request_ready_o[i] = operand_selected[i] && operand_can_issue && 
                                          operand_queue_ready_i[i];
    end
  endgenerate

  // =========================================================================
  // 6. OPERAND QUEUE COMMAND OUTPUT (Dispatch to selected operand queue)
  // =========================================================================
  generate
    for (genvar i = 0; i < NrOperandQueues; i++) begin : gen_opqueue_cmd
      assign opqueue_cmd_id_o[i*4 +: 4] = operand_req_id_selected;
      assign opqueue_cmd_eew_o[i*3 +: 3] = operand_req_eew_selected;
      assign opqueue_cmd_elem_count_o[i*LOG_VL +: LOG_VL] = operand_req_vl_selected;
      assign opqueue_cmd_conv_o[i*2 +: 2] = operand_req_conv_selected;
      assign opqueue_cmd_ntr_red_o[i*2 +: 2] = operand_req_cvt_resize_selected;
      assign opqueue_cmd_is_reduct_o[i] = operand_req_is_reduct_selected;
      assign opqueue_cmd_target_fu_o[i*3 +: 3] = operand_req_target_fu_selected;
      assign opqueue_cmd_valid_o[i] = (selected_queue_index == i) && operand_can_issue && 
                                      operand_queue_ready_i[i];
      assign operand_issued_o[i] = (selected_queue_index == i) && operand_can_issue && 
                                   operand_queue_ready_i[i];
    end
  endgenerate

  // =========================================================================
  // 7. WRITE-BACK ARBITRATION (Priority: ALU > MFPU > VFPU > MASKU > SLDU > LDU)
  // =========================================================================
  reg [2:0] write_priority;
  localparam WB_ALU   = 3'h0;
  localparam WB_MFPU  = 3'h1;
  localparam WB_VFPU  = 3'h2;
  localparam WB_MASKU = 3'h3;
  localparam WB_SLDU  = 3'h4;
  localparam WB_LDU   = 3'h5;
  localparam WB_NONE  = 3'h7;

  // Priority mux: select which write-back source has priority
  always_comb begin
    if (alu_result_req_i) begin //based on which fu requests writeback
      write_priority = WB_ALU;
    end else if (mfpu_result_req_i) begin
      write_priority = WB_MFPU;
    end else if (vfpu_result_req_i) begin
      write_priority = WB_VFPU;
    end else if (masku_result_req_i) begin
      write_priority = WB_MASKU;
    end else if (sldu_result_req_i) begin
      write_priority = WB_SLDU;
    end else if (ldu_result_req_i) begin
      write_priority = WB_LDU;
    end else begin
      write_priority = WB_NONE;
    end
  end

  // =========================================================================
  // 8. VRF WRITE MUX (Select write data from prioritized source)
  // =========================================================================
  reg [3:0]   vrf_write_id;
  reg [ADDR_W-1:0] vrf_write_addr;
  reg [ELEM_W-1:0] vrf_write_data;
  reg [ELEM_W/8-1:0] vrf_write_be;
  reg [3:0]   vrf_tgt_opqueue;
  reg         write_valid;

  always_comb begin
    vrf_write_id = 4'h0;
    vrf_write_addr = {ADDR_W{1'b0}};
    vrf_write_data = {ELEM_W{1'b0}};
    vrf_write_be = {ELEM_W/8{1'b0}};
    vrf_tgt_opqueue = 4'h0;
    write_valid = 1'b0;

    case (write_priority)
      WB_ALU: begin
        vrf_write_addr = alu_result_addr_i;
        vrf_write_data = alu_result_wdata_i;
        vrf_write_be = alu_result_be_i;
        vrf_tgt_opqueue = 4'h0;  // ALU target opqueue (typically 0)
        write_valid = alu_result_req_i;
      end
      WB_MFPU: begin
        vrf_write_addr = mfpu_result_addr_i;
        vrf_write_data = mfpu_result_wdata_i;
        vrf_write_be = mfpu_result_be_i;
        vrf_tgt_opqueue = 4'h1;  // MFPU target opqueue
        write_valid = mfpu_result_req_i;
      end
      WB_VFPU: begin
        vrf_write_addr = vfpu_result_addr_i;
        vrf_write_data = vfpu_result_wdata_i;
        vrf_write_be = vfpu_result_be_i;
        vrf_tgt_opqueue = 4'h2;  // VFPU target opqueue
        write_valid = vfpu_result_req_i;
      end
      WB_MASKU: begin
        vrf_write_addr = masku_result_addr_i;
        vrf_write_data = masku_result_wdata_i;
        vrf_write_be = masku_result_be_i;
        vrf_tgt_opqueue = 4'h3;  // MASKU target opqueue
        write_valid = masku_result_req_i;
      end
      WB_SLDU: begin
        vrf_write_addr = sldu_result_addr_i;
        vrf_write_data = sldu_result_wdata_i;
        vrf_write_be = sldu_result_be_i;
        vrf_tgt_opqueue = 4'h4;  // SLDU target opqueue
        write_valid = sldu_result_req_i;
      end
      WB_LDU: begin
        vrf_write_addr = ldu_result_addr_i;
        vrf_write_data = ldu_result_wdata_i;
        vrf_write_be = ldu_result_be_i;
        vrf_tgt_opqueue = 4'h5;  // LDU target opqueue
        write_valid = ldu_result_req_i;
      end
      default: begin
        vrf_write_addr = {ADDR_W{1'b0}};
        vrf_write_data = {ELEM_W{1'b0}};
        vrf_write_be = {ELEM_W/8{1'b0}};
        vrf_tgt_opqueue = 4'h0;
        write_valid = 1'b0;
      end
    endcase
  end

  // =========================================================================
  // 9. VRF INTERFACE (Output mux for read vs write)
  // =========================================================================
  wire vrf_write_en = write_valid;

  assign vrf_req_o = operand_can_issue || write_valid;
  assign vrf_wen_o = vrf_write_en;
  assign vrf_addr_o = vrf_write_en ? vrf_write_addr : vrf_read_addr;
  assign vrf_wdata_o = vrf_write_data;
  assign vrf_be_o = vrf_write_be;
  assign vrf_tgt_opqueue_o = vrf_tgt_opqueue;

  // =========================================================================
  // 10. WRITE-BACK GRANT SIGNALS (Priority-encoded)
  // =========================================================================
  assign alu_result_gnt_o = (write_priority == WB_ALU) && write_valid;
  assign mfpu_result_gnt_o = (write_priority == WB_MFPU) && write_valid;
  assign vfpu_result_gnt_o = (write_priority == WB_VFPU) && write_valid;
  assign masku_result_gnt_o = (write_priority == WB_MASKU) && write_valid;
  assign sldu_result_gnt_o = (write_priority == WB_SLDU) && write_valid;
  assign ldu_result_gnt_o = (write_priority == WB_LDU) && write_valid;

  // =========================================================================
  // 11. FINAL_GNT SIGNALS (Delayed grant for commit tracking)
  // =========================================================================
  reg [2:0] final_gnt_valid_q;
  reg [3:0] final_gnt_id_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      final_gnt_valid_q <= 3'b0;
      final_gnt_id_q <= 4'h0;
    end else begin
      // Capture grant in previous cycle
      final_gnt_valid_q <= {final_gnt_valid_q[1:0], write_priority};
      final_gnt_id_q <= vrf_write_id;
    end
  end

  // Delayed final_gnt signals (one cycle after actual grant)
  assign masku_result_final_gnt_o = (final_gnt_valid_q[0] == WB_MASKU);
  assign sldu_result_final_gnt_o = (final_gnt_valid_q[0] == WB_SLDU);
  assign ldu_result_final_gnt_o = (final_gnt_valid_q[0] == WB_LDU);

  // =========================================================================
  // 12. EXCEPTION FLUSH (Forward LSU exception to operand queues)
  // =========================================================================
  assign lsu_ex_flush_o = lsu_ex_flush_i;

endmodule
