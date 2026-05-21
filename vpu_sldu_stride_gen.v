// Code your design here
// =============================================================================
//  File: vpu_sldu_stride_gen.v
//  Description: Calculates physical bit-shift offsets based on Standard Element 
//               Width (SEW) and the scalar stride value.
// =============================================================================

module vpu_sldu_stride_gen (
    input  wire [63:0] pe_scalar_op_i, // The slide amount (e.g., 2 elements)
    input  wire [2:0]  pe_sew_i,       // 000=8b, 001=16b, 010=32b, 011=64b
    output wire [9:0]  bit_shift_o     // The actual physical bits to shift (up to 1024)
);

    // SEW mapping in RISC-V:
    // 3'b000 -> 8 bits  (Shift left by 3)
    // 3'b001 -> 16 bits (Shift left by 4)
    // 3'b010 -> 32 bits (Shift left by 5)
    // 3'b011 -> 64 bits (Shift left by 6)
    
    wire [3:0] sew_shift_amt;
    assign sew_shift_amt = 4'd3 + {1'b0, pe_sew_i}; 

    // Calculate physical bit offset
    assign bit_shift_o = pe_scalar_op_i[6:0] << sew_shift_amt;

endmodule