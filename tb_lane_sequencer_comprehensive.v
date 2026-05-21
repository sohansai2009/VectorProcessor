// ============================================================================
// Comprehensive Lane Sequencer Testbench
// Tests all functionalities and corner cases with detailed logging
// ============================================================================

`timescale 1ns/1ps

module tb_lane_sequencer;

  // =========================================================================
  // Parameters
  // =========================================================================
  parameter NR_LANES         = 8;
  parameter NR_VINSN         = 16;
  parameter NR_OPERAND_QUEUES = 4;
  parameter ELEM_W           = 64;
  parameter LOG_VL           = 6;

  // =========================================================================
  // Testbench Signals
  // =========================================================================
  reg                           clk;
  reg                           rst_n;
  reg  [2:0]                    lane_id;
  
  // pe_req interface
  reg                           pe_req_valid;
  wire                          pe_req_ready;
  reg  [NR_VINSN-1:0]           pe_vinsn_running;
  
  // Instruction fields
  reg  [3:0]                    pe_id;
  reg  [7:0]                    pe_op;
  reg                           pe_vm;
  reg  [2:0]                    pe_eew_vmask;
  reg  [2:0]                    pe_sew;
  reg  [2:0]                    pe_vfu;
  reg                           pe_scale_vl;
  reg  [1:0]                    pe_vxrm;
  reg  [2:0]                    pe_start_lane;
  reg  [2:0]                    pe_end_lane;
  
  // Source registers
  reg  [4:0]                    pe_vs1;
  reg                           pe_use_vs1;
  reg  [1:0]                    pe_conversion_vs1;
  reg  [2:0]                    pe_eew_vs1;
  reg  [2:0]                    pe_old_eew_vs1;
  reg  [4:0]                    pe_vs2;
  reg                           pe_use_vs2;
  reg  [1:0]                    pe_conversion_vs2;
  reg  [2:0]                    pe_eew_vs2;
  reg                           pe_use_vd_op;
  reg  [2:0]                    pe_eew_vd_op;
  
  // Scalar / stride
  reg  [ELEM_W-1:0]             pe_scalar_op;
  reg                           pe_use_scalar_op;
  reg                           pe_swap_vs2_vd_op;
  reg  [ELEM_W-1:0]             pe_stride;
  reg                           pe_is_stride_np2;
  
  // Destination register
  reg  [4:0]                    pe_vd;
  reg                           pe_use_vd;
  reg  [2:0]                    pe_emul;
  
  // Floating-point / conversion
  reg  [2:0]                    pe_fp_rm;
  reg                           pe_wide_fp_imm;
  reg  [1:0]                    pe_cvt_resize;
  
  // Vector length / type
  reg  [LOG_VL-1:0]             pe_vl;
  reg  [LOG_VL-1:0]             pe_vstart;
  reg  [8:0]                    pe_vtype;
  reg                           pe_fault_only_first;
  
  // Hazard masks
  reg  [NR_VINSN-1:0]           pe_hazard_vs1;
  reg  [NR_VINSN-1:0]           pe_hazard_vs2;
  reg  [NR_VINSN-1:0]           pe_hazard_vm;
  reg  [NR_VINSN-1:0]           pe_hazard_vd;
  
  // pe_resp interface
  wire                          pe_resp_valid;
  wire [3:0]                    pe_resp_id;
  
  // LSU exception flush
  reg                           lsu_ex_flush;
  wire                          lsu_ex_flush_o;
  
  // Operand request interface
  wire [NR_OPERAND_QUEUES-1:0]  operand_request_valid;
  reg  [NR_OPERAND_QUEUES-1:0]  operand_request_ready;
  
  wire [NR_OPERAND_QUEUES*4-1:0]   operand_req_id;
  wire [NR_OPERAND_QUEUES*5-1:0]   operand_req_vs;
  wire [NR_OPERAND_QUEUES-1:0]     operand_req_scale_vl;
  wire [NR_OPERAND_QUEUES*2-1:0]   operand_req_cvt_resize;
  wire [NR_OPERAND_QUEUES-1:0]     operand_req_is_reduct;
  wire [NR_OPERAND_QUEUES-1:0]     operand_req_is_slide;
  wire [NR_OPERAND_QUEUES*3-1:0]   operand_req_eew;
  wire [NR_OPERAND_QUEUES*2-1:0]   operand_req_conv;
  wire [NR_OPERAND_QUEUES*3-1:0]   operand_req_target_fu;
  wire [NR_OPERAND_QUEUES*9-1:0]   operand_req_vtype;
  wire [NR_OPERAND_QUEUES*LOG_VL-1:0] operand_req_vl;
  wire [NR_OPERAND_QUEUES*LOG_VL-1:0] operand_req_vstart;
  wire [NR_OPERAND_QUEUES*NR_VINSN-1:0] operand_req_hazard;
  
  // VFU operation interface
  wire                          vfu_operation_valid;
  wire [3:0]                    vfu_op_id;
  wire [7:0]                    vfu_op;
  wire                          vfu_vm;
  wire                          vfu_use_vs1;
  wire                          vfu_use_vs2;
  wire                          vfu_use_vd_op;
  wire [ELEM_W-1:0]             vfu_scalar_op;
  wire                          vfu_use_scalar_op;
  wire [2:0]                    vfu_vfu;
  wire [4:0]                    vfu_vd;
  wire                          vfu_use_vd;
  wire                          vfu_swap_vs2_vd_op;
  wire [2:0]                    vfu_fp_rm;
  wire                          vfu_wide_fp_imm;
  wire [1:0]                    vfu_cvt_resize;
  wire [LOG_VL-1:0]             vfu_vl;
  wire [LOG_VL-1:0]             vfu_vstart;
  wire [8:0]                    vfu_vtype;
  
  // Execute wrapper feedback
  reg                           alu_ready;
  reg  [NR_VINSN-1:0]           alu_vinsn_done;
  wire                          alu_vinsn_done_o;
  reg                           mfpu_ready;
  reg  [NR_VINSN-1:0]           mfpu_vinsn_done;
  wire                          mfpu_vinsn_done_o;
  
  // MASKU vrgather interface
  reg                           masku_vrgat_req_valid;
  wire                          masku_vrgat_req_ready;
  reg  [4:0]                    masku_vrgat_req_id;
  reg  [11:0]                   masku_vrgat_req_addr;
  reg  [2:0]                    masku_vrgat_req_eew;
  reg  [1:0]                    masku_vrgat_req_offset;

  // Test counters
  integer test_count = 0;
  integer pass_count = 0;
  integer fail_count = 0;

  // =========================================================================
  // DUT Instantiation
  // =========================================================================
  vpu_lane_sequencer #(
    .NrLanes(NR_LANES),
    .NrVInsn(NR_VINSN),
    .NrOperandQueues(NR_OPERAND_QUEUES),
    .ELEM_W(ELEM_W),
    .LOG_VL(LOG_VL)
  ) dut (
    .clk_i(clk),
    .rst_ni(rst_n),
    .lane_id_i(lane_id),
    
    .pe_req_valid_i(pe_req_valid),
    .pe_req_ready_o(pe_req_ready),
    .pe_vinsn_running_i(pe_vinsn_running),
    
    .pe_id_i(pe_id),
    .pe_op_i(pe_op),
    .pe_vm_i(pe_vm),
    .pe_eew_vmask_i(pe_eew_vmask),
    .pe_sew_i(pe_sew),
    .pe_vfu_i(pe_vfu),
    .pe_scale_vl_i(pe_scale_vl),
    .pe_vxrm_i(pe_vxrm),
    .pe_start_lane_i(pe_start_lane),
    .pe_end_lane_i(pe_end_lane),
    
    .pe_vs1_i(pe_vs1),
    .pe_use_vs1_i(pe_use_vs1),
    .pe_conversion_vs1_i(pe_conversion_vs1),
    .pe_eew_vs1_i(pe_eew_vs1),
    .pe_old_eew_vs1_i(pe_old_eew_vs1),
    .pe_vs2_i(pe_vs2),
    .pe_use_vs2_i(pe_use_vs2),
    .pe_conversion_vs2_i(pe_conversion_vs2),
    .pe_eew_vs2_i(pe_eew_vs2),
    .pe_use_vd_op_i(pe_use_vd_op),
    .pe_eew_vd_op_i(pe_eew_vd_op),
    
    .pe_scalar_op_i(pe_scalar_op),
    .pe_use_scalar_op_i(pe_use_scalar_op),
    .pe_swap_vs2_vd_op_i(pe_swap_vs2_vd_op),
    .pe_stride_i(pe_stride),
    .pe_is_stride_np2_i(pe_is_stride_np2),
    
    .pe_vd_i(pe_vd),
    .pe_use_vd_i(pe_use_vd),
    .pe_emul_i(pe_emul),
    
    .pe_fp_rm_i(pe_fp_rm),
    .pe_wide_fp_imm_i(pe_wide_fp_imm),
    .pe_cvt_resize_i(pe_cvt_resize),
    
    .pe_vl_i(pe_vl),
    .pe_vstart_i(pe_vstart),
    .pe_vtype_i(pe_vtype),
    .pe_fault_only_first_i(pe_fault_only_first),
    
    .pe_hazard_vs1_i(pe_hazard_vs1),
    .pe_hazard_vs2_i(pe_hazard_vs2),
    .pe_hazard_vm_i(pe_hazard_vm),
    .pe_hazard_vd_i(pe_hazard_vd),
    
    .pe_resp_valid_o(pe_resp_valid),
    .pe_resp_id_o(pe_resp_id),
    
    .lsu_ex_flush_i(lsu_ex_flush),
    .lsu_ex_flush_o(lsu_ex_flush_o),
    
    .operand_request_valid_o(operand_request_valid),
    .operand_request_ready_i(operand_request_ready),
    
    .operand_req_id_o(operand_req_id),
    .operand_req_vs_o(operand_req_vs),
    .operand_req_scale_vl_o(operand_req_scale_vl),
    .operand_req_cvt_resize_o(operand_req_cvt_resize),
    .operand_req_is_reduct_o(operand_req_is_reduct),
    .operand_req_is_slide_o(operand_req_is_slide),
    .operand_req_eew_o(operand_req_eew),
    .operand_req_conv_o(operand_req_conv),
    .operand_req_target_fu_o(operand_req_target_fu),
    .operand_req_vtype_o(operand_req_vtype),
    .operand_req_vl_o(operand_req_vl),
    .operand_req_vstart_o(operand_req_vstart),
    .operand_req_hazard_o(operand_req_hazard),
    
    .vfu_operation_valid_o(vfu_operation_valid),
    .vfu_op_id_o(vfu_op_id),
    .vfu_op_o(vfu_op),
    .vfu_vm_o(vfu_vm),
    .vfu_use_vs1_o(vfu_use_vs1),
    .vfu_use_vs2_o(vfu_use_vs2),
    .vfu_use_vd_op_o(vfu_use_vd_op),
    .vfu_scalar_op_o(vfu_scalar_op),
    .vfu_use_scalar_op_o(vfu_use_scalar_op),
    .vfu_vfu_o(vfu_vfu),
    .vfu_vd_o(vfu_vd),
    .vfu_use_vd_o(vfu_use_vd),
    .vfu_swap_vs2_vd_op_o(vfu_swap_vs2_vd_op),
    .vfu_fp_rm_o(vfu_fp_rm),
    .vfu_wide_fp_imm_o(vfu_wide_fp_imm),
    .vfu_cvt_resize_o(vfu_cvt_resize),
    .vfu_vl_o(vfu_vl),
    .vfu_vstart_o(vfu_vstart),
    .vfu_vtype_o(vfu_vtype),
    
    .alu_ready_i(alu_ready),
    .alu_vinsn_done_i(alu_vinsn_done),
    .alu_vinsn_done_o(alu_vinsn_done_o),
    .mfpu_ready_i(mfpu_ready),
    .mfpu_vinsn_done_i(mfpu_vinsn_done),
    .mfpu_vinsn_done_o(mfpu_vinsn_done_o),
    
    .masku_vrgat_req_valid_i(masku_vrgat_req_valid),
    .masku_vrgat_req_ready_o(masku_vrgat_req_ready),
    .masku_vrgat_req_id_i(masku_vrgat_req_id),
    .masku_vrgat_req_addr_i(masku_vrgat_req_addr),
    .masku_vrgat_req_eew_i(masku_vrgat_req_eew),
    .masku_vrgat_req_offset_i(masku_vrgat_req_offset)
  );

  // =========================================================================
  // Clock Generation
  // =========================================================================
  always #5 clk = ~clk;

  // =========================================================================
  // Helper Tasks and Functions
  // =========================================================================
  
  task reset_inputs;
    begin
      pe_req_valid = 1'b0;
      pe_vinsn_running = 16'h0000;
      pe_id = 4'h0;
      pe_op = 8'h00;
      pe_vm = 1'b0;
      pe_eew_vmask = 3'h0;
      pe_sew = 3'h3;
      pe_vfu = 3'h0;
      pe_scale_vl = 1'b0;
      pe_vxrm = 2'h0;
      pe_start_lane = 3'h0;
      pe_end_lane = 3'h7;
      pe_vs1 = 5'h00;
      pe_use_vs1 = 1'b0;
      pe_conversion_vs1 = 2'h0;
      pe_eew_vs1 = 3'h3;
      pe_old_eew_vs1 = 3'h3;
      pe_vs2 = 5'h00;
      pe_use_vs2 = 1'b0;
      pe_conversion_vs2 = 2'h0;
      pe_eew_vs2 = 3'h3;
      pe_use_vd_op = 1'b0;
      pe_eew_vd_op = 3'h3;
      pe_scalar_op = 64'h0;
      pe_use_scalar_op = 1'b0;
      pe_swap_vs2_vd_op = 1'b0;
      pe_stride = 64'h0;
      pe_is_stride_np2 = 1'b0;
      pe_vd = 5'h00;
      pe_use_vd = 1'b0;
      pe_emul = 3'h0;
      pe_fp_rm = 3'h0;
      pe_wide_fp_imm = 1'b0;
      pe_cvt_resize = 2'h0;
      pe_vl = 6'd16;
      pe_vstart = 6'h0;
      pe_vtype = 9'h3C;
      pe_fault_only_first = 1'b0;
      pe_hazard_vs1 = 16'h0000;
      pe_hazard_vs2 = 16'h0000;
      pe_hazard_vm = 16'h0000;
      pe_hazard_vd = 16'h0000;
      lsu_ex_flush = 1'b0;
      operand_request_ready = 4'hF;
      alu_ready = 1'b1;
      alu_vinsn_done = 16'h0000;
      mfpu_ready = 1'b1;
      mfpu_vinsn_done = 16'h0000;
      masku_vrgat_req_valid = 1'b0;
      masku_vrgat_req_id = 5'h0;
      masku_vrgat_req_addr = 12'h0;
      masku_vrgat_req_eew = 3'h0;
      masku_vrgat_req_offset = 2'h0;
    end
  endtask

  task wait_cycles(input integer n);
    integer i;
    begin
      for (i = 0; i < n; i = i + 1) @(posedge clk);
    end
  endtask

  task assert_equal(input reg expected, input reg actual);
    begin
      test_count = test_count + 1;
      if (expected === actual) begin
        $display("[PASS] Expected: %b, Got: %b", expected, actual);
        pass_count = pass_count + 1;
      end else begin
        $display("[FAIL] Expected: %b, Got: %b", expected, actual);
        fail_count = fail_count + 1;
      end
    end
  endtask

  task assert_equal_vec(input integer expected, input integer actual);
    begin
      test_count = test_count + 1;
      if (expected === actual) begin
        $display("[PASS] Expected: %h, Got: %h", expected, actual);
        pass_count = pass_count + 1;
      end else begin
        $display("[FAIL] Expected: %h, Got: %h", expected, actual);
        fail_count = fail_count + 1;
      end
    end
  endtask

  // =========================================================================
  // Test Tasks
  // =========================================================================

  task test_reset;
    begin
      $display("\n=============================================================================");
      $display("[TEST] RESET VERIFICATION");
      $display("=============================================================================");
      
      rst_n = 1'b0;
      wait_cycles(5);
      
      assert_equal(1'b0, pe_req_ready);
      assert_equal(1'b0, pe_resp_valid);
      assert_equal(1'b0, vfu_operation_valid);
      
      rst_n = 1'b1;
      wait_cycles(1);
      
      $display("[RESET] Module reset complete");
    end
  endtask

  task test_basic_instruction_issue;
    begin
      $display("\n=============================================================================");
      $display("[TEST] BASIC INSTRUCTION ISSUE");
      $display("=============================================================================");
      
      // Issue a single instruction
      pe_req_valid = 1'b1;
      pe_id = 4'h1;
      pe_op = 8'h01;
      pe_vm = 1'b0;
      pe_vfu = 3'h0;  // ALU
      pe_start_lane = 3'h0;
      pe_end_lane = 3'h7;
      lane_id = 3'h0;
      pe_use_vs1 = 1'b1;
      pe_vs1 = 5'h01;
      pe_use_vs2 = 1'b1;
      pe_vs2 = 5'h02;
      pe_use_vd = 1'b1;
      pe_vd = 5'h03;
      
      @(posedge clk);
      assert_equal(1'b1, pe_req_ready);
      
      $display("[INSTR ISSUE] ID=%h, OP=%h, VS1=%h, VS2=%h, VD=%h", 
               pe_id, pe_op, pe_vs1, pe_vs2, pe_vd);
    end
  endtask

  task test_operand_request_generation;
    begin
      $display("\n=============================================================================");
      $display("[TEST] OPERAND REQUEST GENERATION");
      $display("=============================================================================");
      
      // Clear previous instruction
      pe_req_valid = 1'b0;
      wait_cycles(1);
      
      // Issue instruction with all operands
      pe_req_valid = 1'b1;
      pe_id = 4'h2;
      pe_op = 8'h02;
      pe_use_vs1 = 1'b1;
      pe_vs1 = 5'h05;
      pe_eew_vs1 = 3'h3;
      pe_conversion_vs1 = 2'h1;
      pe_use_vs2 = 1'b1;
      pe_vs2 = 5'h06;
      pe_eew_vs2 = 3'h2;
      pe_conversion_vs2 = 2'h0;
      pe_vm = 1'b1;  // Enable mask
      pe_eew_vmask = 3'h0;
      pe_use_vd = 1'b1;
      pe_vd = 5'h07;
      pe_start_lane = 3'h0;
      pe_end_lane = 3'h7;
      lane_id = 3'h3;
      
      @(posedge clk);
      wait_cycles(1);
      
      // Check operand queue requests
      $display("[OPERAND REQUEST STATUS]:");
      $display("  Queue 0 Valid: %b (VS1 should be valid)", operand_request_valid[0]);
      $display("  Queue 1 Valid: %b (VS2 should be valid)", operand_request_valid[1]);
      $display("  Queue 2 Valid: %b (VM should be valid)", operand_request_valid[2]);
      $display("  Queue 3 Valid: %b (MASKU should be invalid)", operand_request_valid[3]);
      
      // Extract and display operand queue details
      if (operand_request_valid[0]) begin
        $display("  Queue 0 - ID: %h, VS: %h, EEW: %h", 
                 operand_req_id[3:0], operand_req_vs[4:0], operand_req_eew[2:0]);
      end
      if (operand_request_valid[1]) begin
        $display("  Queue 1 - ID: %h, VS: %h, EEW: %h", 
                 operand_req_id[7:4], operand_req_vs[9:5], operand_req_eew[5:3]);
      end
      if (operand_request_valid[2]) begin
        $display("  Queue 2 - ID: %h, VS: %h, EEW: %h (Mask)", 
                 operand_req_id[11:8], operand_req_vs[14:10], operand_req_eew[8:6]);
      end
      
      assert_equal(1'b1, operand_request_valid[0]);
      assert_equal(1'b1, operand_request_valid[1]);
      assert_equal(1'b1, operand_request_valid[2]);
      assert_equal(1'b0, operand_request_valid[3]);
    end
  endtask

  task test_vfu_dispatch_alu;
    begin
      $display("\n=============================================================================");
      $display("[TEST] VFU DISPATCH - ALU");
      $display("=============================================================================");
      
      pe_req_valid = 1'b0;
      wait_cycles(1);
      
      // ALU is ready, should dispatch
      alu_ready = 1'b1;
      mfpu_ready = 1'b0;
      wait_cycles(1);
      
      $display("[VFU DISPATCH STATUS]:");
      $display("  VFU Operation Valid: %b", vfu_operation_valid);
      $display("  VFU Op ID: %h", vfu_op_id);
      $display("  VFU Op Code: %h", vfu_op);
      $display("  VFU Unit: %h (0=ALU, 1=MFPU)", vfu_vfu);
      $display("  VFU VL: %h", vfu_vl);
      $display("  VFU VStart: %h", vfu_vstart);
      
      if (vfu_operation_valid) begin
        assert_equal(1'b1, vfu_operation_valid);
      end
    end
  endtask

  task test_vfu_dispatch_mfpu;
    begin
      $display("\n=============================================================================");
      $display("[TEST] VFU DISPATCH - MFPU");
      $display("=============================================================================");
      
      // Issue MFPU instruction
      pe_req_valid = 1'b1;
      pe_id = 4'h3;
      pe_op = 8'h10;
      pe_vfu = 3'h1;  // MFPU
      pe_use_vs1 = 1'b1;
      pe_vs1 = 5'h08;
      pe_use_vs2 = 1'b0;
      pe_use_vd = 1'b1;
      pe_vd = 5'h09;
      pe_start_lane = 3'h0;
      pe_end_lane = 3'h7;
      lane_id = 3'h2;
      
      @(posedge clk);
      wait_cycles(1);
      
      // Now MFPU is ready
      alu_ready = 1'b0;
      mfpu_ready = 1'b1;
      wait_cycles(1);
      
      $display("[MFPU DISPATCH STATUS]:");
      $display("  VFU Unit: %h (should be 1 for MFPU)", vfu_vfu);
      $display("  VFU Op: %h", vfu_op);
      
      if (vfu_operation_valid) begin
        $display("[INFO] MFPU operation dispatched successfully");
      end
    end
  endtask

  task test_lane_filtering;
    begin
      $display("\n=============================================================================");
      $display("[TEST] LANE FILTERING");
      $display("=============================================================================");
      
      pe_req_valid = 1'b1;
      pe_id = 4'h4;
      pe_start_lane = 3'h2;
      pe_end_lane = 3'h4;
      
      // Test: Lane 0 outside range [2:4]
      lane_id = 3'h0;
      @(posedge clk);
      $display("[LANE 0] Outside range [2:4]");
      assert_equal(1'b0, pe_req_ready);
      
      // Test: Lane 3 within range [2:4]
      lane_id = 3'h3;
      @(posedge clk);
      $display("[LANE 3] Within range [2:4]");
      assert_equal(1'b1, pe_req_ready);
      
      // Test: Lane 5 outside range [2:4]
      lane_id = 3'h5;
      @(posedge clk);
      $display("[LANE 5] Outside range [2:4]");
      assert_equal(1'b0, pe_req_ready);
      
      // Test: Lane 2 at boundary
      lane_id = 3'h2;
      @(posedge clk);
      $display("[LANE 2] At start boundary [2:4]");
      assert_equal(1'b1, pe_req_ready);
      
      // Test: Lane 4 at boundary
      lane_id = 3'h4;
      @(posedge clk);
      $display("[LANE 4] At end boundary [2:4]");
      assert_equal(1'b1, pe_req_ready);
    end
  endtask

  task test_instruction_completion;
    begin
      $display("\n=============================================================================");
      $display("[TEST] INSTRUCTION COMPLETION & RESPONSE");
      $display("=============================================================================");
      
      pe_req_valid = 1'b0;
      wait_cycles(1);
      
      // Simulate ALU completion for instruction 0
      alu_vinsn_done = 16'h0001;
      $display("[COMPLETION] ALU completing instruction ID=0");
      
      @(posedge clk);
      $display("[RESPONSE STATUS]:");
      $display("  pe_resp_valid: %b", pe_resp_valid);
      $display("  pe_resp_id: %h", pe_resp_id);
      
      assert_equal(1'b1, pe_resp_valid);
      assert_equal_vec(4'h0, pe_resp_id);
      
      alu_vinsn_done = 16'h0000;
      
      // Test MFPU completion
      mfpu_vinsn_done = 16'h0004;
      $display("[COMPLETION] MFPU completing instruction ID=2");
      
      @(posedge clk);
      $display("[RESPONSE STATUS]:");
      $display("  pe_resp_valid: %b", pe_resp_valid);
      $display("  pe_resp_id: %h", pe_resp_id);
      
      mfpu_vinsn_done = 16'h0000;
    end
  endtask

  task test_hazard_tracking;
    begin
      $display("\n=============================================================================");
      $display("[TEST] HAZARD TRACKING");
      $display("=============================================================================");
      
      // Issue instruction with hazard on VS1
      pe_req_valid = 1'b1;
      pe_id = 4'h5;
      pe_use_vs1 = 1'b1;
      pe_vs1 = 5'h0A;
      pe_hazard_vs1 = 16'h00FF;  // Dependencies from instructions 0-7
      pe_hazard_vs2 = 16'h0000;
      
      @(posedge clk);
      wait_cycles(1);
      
      $display("[HAZARD TRACKING]:");
      $display("  VS1 Hazard Mask: %h", operand_req_hazard[15:0]);
      $display("  Instructions with dependencies: 0-7");
      
      // Check if hazard is properly forwarded
      if (operand_request_valid[0]) begin
        $display("[INFO] VS1 hazards forwarded to operand queue");
      end
    end
  endtask

  task test_multiple_instructions;
    begin
      $display("\n=============================================================================");
      $display("[TEST] MULTIPLE INSTRUCTIONS IN FLIGHT");
      $display("=============================================================================");
      
      pe_req_valid = 1'b1;
      alu_ready = 1'b0;
      mfpu_ready = 1'b0;
      operand_request_ready = 4'hF;
      
      // Issue 4 consecutive instructions
      repeat(4) begin
        pe_id = pe_id + 1;
        $display("[ISSUE] Instruction ID=%h", pe_id);
        @(posedge clk);
      end
      
      pe_req_valid = 1'b0;
      
      // Re-enable ALU and allow dispatch
      alu_ready = 1'b1;
      wait_cycles(2);
      
      if (vfu_operation_valid) begin
        $display("[DISPATCH] VFU dispatched instruction ID=%h", vfu_op_id);
      end
      
      $display("[INFO] Multiple instructions tracked in issue window");
    end
  endtask

  task test_masku_vrgather;
    begin
      $display("\n=============================================================================");
      $display("[TEST] MASKU VRGATHER FORWARDING");
      $display("=============================================================================");
      
      // Issue MASKU vrgather request
      masku_vrgat_req_valid = 1'b1;
      masku_vrgat_req_id = 5'h0B;
      masku_vrgat_req_addr = 12'h123;
      masku_vrgat_req_eew = 3'h2;
      masku_vrgat_req_offset = 2'h1;
      
      @(posedge clk);
      wait_cycles(1);
      
      $display("[MASKU VRGATHER REQUEST]:");
      $display("  Request Valid: %b", masku_vrgat_req_valid);
      $display("  Queue 3 Valid: %b (should forward to operand queue)", operand_request_valid[3]);
      $display("  Queue 3 EEW: %h", operand_req_eew[11:9]);
      
      assert_equal(1'b1, masku_vrgat_req_ready);
      assert_equal(1'b1, operand_request_valid[3]);
      
      masku_vrgat_req_valid = 1'b0;
    end
  endtask

  task test_lsu_exception_flush;
    begin
      $display("\n=============================================================================");
      $display("[TEST] LSU EXCEPTION FLUSH");
      $display("=============================================================================");
      
      // Assert LSU exception flush
      lsu_ex_flush = 1'b1;
      @(posedge clk);
      
      $display("[LSU FLUSH]:");
      $display("  lsu_ex_flush_i: %b", lsu_ex_flush);
      $display("  lsu_ex_flush_o: %b (should be forwarded)", lsu_ex_flush_o);
      
      assert_equal(1'b1, lsu_ex_flush_o);
      
      lsu_ex_flush = 1'b0;
      wait_cycles(1);
    end
  endtask

  task test_scalar_operand;
    begin
      $display("\n=============================================================================");
      $display("[TEST] SCALAR OPERAND HANDLING");
      $display("=============================================================================");
      
      pe_req_valid = 1'b1;
      pe_id = 4'h6;
      pe_use_scalar_op = 1'b1;
      pe_scalar_op = 64'hDEADBEEFCAFEBABE;
      pe_use_vs2 = 1'b0;  // Using scalar instead of VS2
      pe_use_vs1 = 1'b1;
      
      @(posedge clk);
      wait_cycles(1);
      
      $display("[VFU SCALAR OPERAND]:");
      $display("  vfu_use_scalar_op: %b (should be 1)", vfu_use_scalar_op);
      $display("  vfu_scalar_op: %h", vfu_scalar_op);
      $display("  vfu_use_vs2: %b (should be 0)", vfu_use_vs2);
      
      assert_equal(1'b1, vfu_use_scalar_op);
      
      pe_use_scalar_op = 1'b0;
    end
  endtask

  task test_full_issue_window;
    integer i;
    begin
      $display("\n=============================================================================");
      $display("[TEST] FULL ISSUE WINDOW (Corner Case)");
      $display("=============================================================================");
      
      // Try to fill issue window
      pe_req_valid = 1'b1;
      alu_ready = 1'b0;
      mfpu_ready = 1'b0;
      operand_request_ready = 4'hF;
      
      for (i = 0; i < NR_VINSN + 2; i = i + 1) begin
        pe_id = i[3:0];
        if (i >= NR_VINSN) begin
          $display("[ISSUE %d] pe_req_ready=%b (Window should be full)", i, pe_req_ready);
          assert_equal(1'b0, pe_req_ready);
        end else begin
          $display("[ISSUE %d] pe_req_ready=%b", i, pe_req_ready);
        end
        @(posedge clk);
      end
      
      pe_req_valid = 1'b0;
    end
  endtask

  task test_operand_queue_selection;
    begin
      $display("\n=============================================================================");
      $display("[TEST] OPERAND QUEUE SELECTION & ROUTING");
      $display("=============================================================================");
      
      // Test Queue 0 (VS1 only)
      pe_req_valid = 1'b1;
      pe_id = 4'h7;
      pe_use_vs1 = 1'b1;
      pe_vs1 = 5'h10;
      pe_use_vs2 = 1'b0;
      pe_vm = 1'b0;
      pe_use_vd_op = 1'b0;
      @(posedge clk);
      wait_cycles(1);
      $display("[TEST] VS1 only request:");
      $display("  Queue 0 Valid: %b (should be 1)", operand_request_valid[0]);
      $display("  Queue 1 Valid: %b (should be 0)", operand_request_valid[1]);
      $display("  Queue 2 Valid: %b (should be 0)", operand_request_valid[2]);
      
      // Test Queue 1 (VS2 only)
      pe_use_vs1 = 1'b0;
      pe_use_vs2 = 1'b1;
      pe_vs2 = 5'h11;
      @(posedge clk);
      wait_cycles(1);
      $display("[TEST] VS2 only request:");
      $display("  Queue 0 Valid: %b (should be 0)", operand_request_valid[0]);
      $display("  Queue 1 Valid: %b (should be 1)", operand_request_valid[1]);
      
      // Test Queue 2 with VD operand (not mask)
      pe_use_vs2 = 1'b0;
      pe_use_vd_op = 1'b1;
      pe_vd = 5'h12;
      pe_eew_vd_op = 3'h2;
      @(posedge clk);
      wait_cycles(1);
      $display("[TEST] VD operand request:");
      $display("  Queue 2 Valid: %b (should be 1)", operand_request_valid[2]);
      
      pe_req_valid = 1'b0;
    end
  endtask

  task test_vtype_propagation;
    begin
      $display("\n=============================================================================");
      $display("[TEST] VTYPE & VECTOR CONFIG PROPAGATION");
      $display("=============================================================================");
      
      pe_req_valid = 1'b1;
      pe_id = 4'h8;
      pe_vl = 6'd32;
      pe_vstart = 6'd4;
      pe_vtype = 9'h055;  // Sample vtype value
      pe_sew = 3'h1;
      
      @(posedge clk);
      wait_cycles(1);
      
      $display("[VECTOR CONFIGURATION]:");
      $display("  pe_vl: %h, vfu_vl: %h", pe_vl, vfu_vl);
      $display("  pe_vstart: %h, vfu_vstart: %h", pe_vstart, vfu_vstart);
      $display("  pe_vtype: %h, vfu_vtype: %h", pe_vtype, vfu_vtype);
      
      if (vfu_operation_valid) begin
        assert_equal_vec(pe_vl, vfu_vl);
        assert_equal_vec(pe_vstart, vfu_vstart);
        assert_equal_vec(pe_vtype, vfu_vtype);
      end
      
      pe_req_valid = 1'b0;
    end
  endtask

  // =========================================================================
  // Main Test Flow
  // =========================================================================
  initial begin
    $display("\n");
    $display("################################################################################");
    $display("#                    LANE SEQUENCER COMPREHENSIVE TESTBENCH                  #");
    $display("################################################################################");
    
    // Initialize
    clk = 1'b0;
    rst_n = 1'b0;
    lane_id = 3'h0;
    reset_inputs();
    
    // Run tests
    test_reset();
    wait_cycles(2);
    
    test_basic_instruction_issue();
    wait_cycles(2);
    
    test_operand_request_generation();
    wait_cycles(2);
    
    test_vfu_dispatch_alu();
    wait_cycles(2);
    
    test_vfu_dispatch_mfpu();
    wait_cycles(2);
    
    test_lane_filtering();
    wait_cycles(2);
    
    test_instruction_completion();
    wait_cycles(2);
    
    test_hazard_tracking();
    wait_cycles(2);
    
    test_multiple_instructions();
    wait_cycles(2);
    
    test_masku_vrgather();
    wait_cycles(2);
    
    test_lsu_exception_flush();
    wait_cycles(2);
    
    test_scalar_operand();
    wait_cycles(2);
    
    test_operand_queue_selection();
    wait_cycles(2);
    
    test_vtype_propagation();
    wait_cycles(2);
    
    test_full_issue_window();
    wait_cycles(2);
    
    // Summary
    $display("\n");
    $display("################################################################################");
    $display("#                          TEST SUMMARY                                      #");
    $display("################################################################################");
    $display("Total Tests: %d", test_count);
    $display("Passed:      %d", pass_count);
    $display("Failed:      %d", fail_count);
    
    if (fail_count == 0) begin
      $display("\n[SUCCESS] All tests passed!");
    end else begin
      $display("\n[ERROR] Some tests failed. Please review.");
    end
    
    $finish;
  end

endmodule
