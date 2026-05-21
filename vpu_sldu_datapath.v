// =============================================================================
//  File: vpu_sldu_datapath.v
//  Description: The physical routing matrix. It shifts data across lanes using
//               a massive concatenating barrel shifter to support multi-cycle VSLIDE.
// =============================================================================



module vpu_sldu_datapath #(
    parameter DATAPATH_W = 512
)(
    input  wire [2:0]                opcode_i,      // 001=UP, 010=DOWN
    input  wire [DATAPATH_W-1:0]     operand_i,     // Current cycle data from 8 lanes
    input  wire [DATAPATH_W-1:0]     slide_buf_i,   // Spillover data from previous cycle
    input  wire [9:0]                bit_shift_i,   // Calculated from stride_gen
    
    output reg  [DATAPATH_W-1:0]     result_o,      // Routed data going to writeback
    output wire [DATAPATH_W-1:0]     slide_buf_o    // New spillover data for next cycle
);

    // Create a massive 1024-bit window to allow data to slide across cycle boundaries
    wire [(DATAPATH_W*2)-1:0] double_window;
    
    // For VSLIDEUP, older data (buffer) is at the bottom.
    // For VSLIDEDOWN, newer data (operand) is at the bottom.
    assign double_window = (opcode_i == 3'b001) ? {operand_i, slide_buf_i} : 
                                                  {slide_buf_i, operand_i};

    // Extract the correct 512-bit chunk based on the shift amount
    // Uses standard Verilog-2001 indexed part-select (+:)
    always @(*) begin
        case (opcode_i)
            // FIXED: Subtracting bit_shift pushes the data UP into higher lanes
            3'b001:  result_o = double_window[(DATAPATH_W - bit_shift_i) +: DATAPATH_W]; // VSLIDEUP
            
            // FIXED: Standard bit_shift pushes the data DOWN into lower lanes
            3'b010:  result_o = double_window[bit_shift_i +: DATAPATH_W]; // VSLIDEDOWN
            
            default: result_o = operand_i;
        endcase
    end

    // The current operand becomes the historical buffer for the next clock cycle
    assign slide_buf_o = operand_i;

endmodule