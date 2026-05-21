// =============================================================================
//  File: vpu_sldu.v
//  Description: Top-Level Wrapper and FSM for the Shuffle/Load Distribution Unit.
//               Matches the Ara 3-file architecture and Karthik's port list,
//               written in strict Verilog-2001.
// =============================================================================

module vpu_sldu #(
    parameter NrLanes = 8,
    parameter VLEN    = 512,
    parameter ELEM_W  = 64,
    parameter LOG_VL  = 6,
    parameter REG_W   = 5,
    parameter ADDR_W  = 8
)(
    // -- Global Ports (Matching Karthik's File Exactly) --
    input  wire                             clk_i,
    input  wire                             rst_ni,

    input  wire                             pe_req_valid_i,
    output reg                              pe_req_ready_o,
    input  wire [2:0]                       pe_opcode_i,
    input  wire [REG_W-1:0]                 pe_vd_i,
    input  wire [LOG_VL-1:0]                pe_vl_i,
    input  wire [LOG_VL-1:0]                pe_vstart_i,
    input  wire [2:0]                       pe_sew_i,
    input  wire                             pe_vm_i,
    input  wire [4:0]                       pe_vs1_i,
    input  wire                             pe_use_vs1_i,
    input  wire [2:0]                       pe_eew_vs1_i,
    input  wire [4:0]                       pe_vs2_i,
    input  wire                             pe_use_vs2_i,
    input  wire [2:0]                       pe_eew_vs2_i,
    input  wire [ELEM_W-1:0]                pe_scalar_op_i,
    input  wire [7:0]                       pe_hazard_vs1_i,
    input  wire [7:0]                       pe_hazard_vs2_i,

    output reg                              pe_resp_valid_o,
    output wire                             pe_resp_exception_o,

    input  wire [NrLanes*ELEM_W-1:0]        sldu_operand_i,
    input  wire [NrLanes-1:0]               sldu_operand_valid_i,
    output reg  [NrLanes-1:0]               sldu_operand_ready_o,

    output reg  [NrLanes-1:0]               sldu_result_req_o,
    output wire [NrLanes*REG_W-1:0]         sldu_result_id_o,
    output wire [NrLanes*ADDR_W-1:0]        sldu_result_addr_o,
    output wire [NrLanes*ELEM_W-1:0]        sldu_result_wdata_o, 
    output wire [NrLanes*(ELEM_W/8)-1:0]    sldu_result_be_o,

    input  wire [NrLanes-1:0]               sldu_result_gnt_i,
    input  wire [NrLanes-1:0]               sldu_result_final_gnt_i,

    // Advanced / Tied-off Ports
    output wire [1:0]                       sldu_mux_sel_o,
    output wire [NrLanes-1:0]               sldu_red_valid_o,
    input  wire [NrLanes*8-1:0]             mask_i,
    input  wire [NrLanes-1:0]               mask_valid_i,
    output wire                             mask_ready_o,
    input  wire [NrLanes-1:0]               sldu_alu_req_valid_i,
    output wire [NrLanes-1:0]               sldu_alu_valid_o,
    output wire [NrLanes-1:0]               sldu_alu_ready_o,
    input  wire [NrLanes-1:0]               sldu_alu_gnt_i,
    input  wire [NrLanes-1:0]               sldu_mfpu_req_valid_i,
    output wire [NrLanes-1:0]               sldu_mfpu_valid_o,
    output wire [NrLanes-1:0]               sldu_mfpu_ready_o,
    input  wire [NrLanes-1:0]               sldu_mfpu_gnt_i
);

    // -------------------------------------------------------------------------
    // TIE OFFS (Explicitly sized for Verilog compliance)
    // -------------------------------------------------------------------------
    assign pe_resp_exception_o = 1'b0;
    assign sldu_result_addr_o  = {(NrLanes*ADDR_W){1'b0}};
    assign sldu_result_be_o    = {(NrLanes*(ELEM_W/8)){1'b1}};
    assign sldu_mux_sel_o      = 2'b00;
    assign sldu_red_valid_o    = {NrLanes{1'b0}};
    assign mask_ready_o        = 1'b1;
    assign sldu_alu_valid_o    = {NrLanes{1'b0}};
    assign sldu_alu_ready_o    = {NrLanes{1'b1}};
    assign sldu_mfpu_valid_o   = {NrLanes{1'b0}};
    assign sldu_mfpu_ready_o   = {NrLanes{1'b1}};

    // Broadcast Target Register ID
    genvar g;
    generate
        for (g = 0; g < NrLanes; g = g + 1) begin : gen_vd
            assign sldu_result_id_o[g*REG_W +: REG_W] = latched_vd;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // INTERNAL REGISTERS & BUFFERS
    // -------------------------------------------------------------------------
    localparam ST_IDLE      = 2'b00;
    localparam ST_WAIT_OP   = 2'b01;
    localparam ST_WRITEBACK = 2'b10;

    reg [1:0]  state, next_state;
    reg [2:0]  latched_opcode;
    reg [REG_W-1:0] latched_vd;
    
    // The multi-cycle holding buffer
    reg  [NrLanes*ELEM_W-1:0] slide_buf_q; 
    wire [NrLanes*ELEM_W-1:0] slide_buf_d; 

    // -------------------------------------------------------------------------
    // SUB-MODULE INSTANTIATIONS
    // -------------------------------------------------------------------------
    wire [9:0] dp_bit_shift;

    // 1. Stride Generator
    vpu_sldu_stride_gen i_stride_gen (
        .pe_scalar_op_i (pe_scalar_op_i),
        .pe_sew_i       (pe_sew_i),
        .bit_shift_o    (dp_bit_shift)
    );

    // 2. The Datapath (Highway)
    vpu_sldu_datapath #(
        .DATAPATH_W (NrLanes * ELEM_W)
    ) i_datapath (
        .opcode_i    (latched_opcode),
        .operand_i   (sldu_operand_i),
        .slide_buf_i (slide_buf_q),
        .bit_shift_i (dp_bit_shift),
        .result_o    (sldu_result_wdata_o),
        .slide_buf_o (slide_buf_d)
    );

    // -------------------------------------------------------------------------
    // FSM LOGIC (Sequential & Combinational)
    // -------------------------------------------------------------------------
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            state          <= ST_IDLE;
            latched_opcode <= 3'd0;
            latched_vd     <= {REG_W{1'b0}};
            slide_buf_q    <= {(NrLanes*ELEM_W){1'b0}};
        end else begin
            state <= next_state;

            if (state == ST_IDLE && pe_req_valid_i) begin
                latched_opcode <= pe_opcode_i;
                latched_vd     <= pe_vd_i;
                slide_buf_q    <= {(NrLanes*ELEM_W){1'b0}}; // Clear buffer on new instruction
            end

            // Update the spillover buffer ONLY when we officially route data
            if (state == ST_WRITEBACK && (&sldu_result_gnt_i)) begin
                slide_buf_q <= slide_buf_d;
            end
        end
    end

    always @(*) begin
        next_state           = state;
        pe_req_ready_o       = 1'b0;
        pe_resp_valid_o      = 1'b0;
        sldu_operand_ready_o = {NrLanes{1'b0}};
        sldu_result_req_o    = {NrLanes{1'b0}};

        case (state)
            ST_IDLE: begin
                pe_req_ready_o = 1'b1;
                if (pe_req_valid_i) next_state = ST_WAIT_OP;
            end

            ST_WAIT_OP: begin
                sldu_operand_ready_o = {NrLanes{1'b1}};
                if (&sldu_operand_valid_i) next_state = ST_WRITEBACK;
            end

            ST_WRITEBACK: begin
                sldu_result_req_o = {NrLanes{1'b1}};
                if (&sldu_result_gnt_i) begin
                    pe_resp_valid_o = 1'b1; 
                    next_state = ST_IDLE;
                end
            end
            
            default: next_state = ST_IDLE;
        endcase
    end

endmodule