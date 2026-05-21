// =============================================================================
// VPU_writeback_queue.v
// Module: writeback_queue
//
// Description:
//   Generic depth-2 FIFO for buffering FU writeback requests to the VRF.
//   Decouples FU write latency from VRF port availability.
//   Each writeback source (ALU, MFPU, MASKU, SLDU, LDU) gets one queue.
//
//   Writeback packet format:
//     - req: write request valid
//     - id: vector instruction ID
//     - addr: VRF byte address
//     - wdata: write data (element value)
//     - be: byte enables (which bytes to write)
//
//   Ready/valid handshake on both input and output sides.
// =============================================================================

module vpu_writeback_queue #(
  parameter ID_W      = 4,      // instruction ID width
  parameter ADDR_W    = 8,     // VRF address width
  parameter DATA_W    = 64,     // element width
  parameter DEPTH     = 2,      // FIFO depth (typically 2)
  parameter FU_ID     = 0       // 0=ALU  1=MFPU  2=VFPU
)
(
  // Clock / Reset
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // =========================================================================
  // Writeback Request Input (from Functional Unit)
  // =========================================================================
  input  wire                   writeback_req_i,      // write request valid
  input  wire [ID_W-1:0]        writeback_id_i,       // instruction ID
  input  wire [ADDR_W-1:0]      writeback_addr_i,     // VRF address
  input  wire [DATA_W-1:0]      writeback_wdata_i,    // write data
  input  wire [DATA_W/8-1:0]    writeback_be_i,       // byte enables
  output wire                   writeback_req_gnt_o,  // grant (queue not full)

  // =========================================================================
  // Writeback Request Output (to Operand Requester / VRF Arbiter)
  // =========================================================================
  output wire                   writeback_req_o,      // write request valid
  output wire [ID_W-1:0]        writeback_id_o,       // instruction ID
  output wire [ADDR_W-1:0]      writeback_addr_o,     // VRF address
  output wire [DATA_W-1:0]      writeback_wdata_o,    // write data
  output wire [DATA_W/8-1:0]    writeback_be_o,       // byte enables
  input  wire                   writeback_req_gnt_i   // grant from arbiter
);

  // =========================================================================
  // Writeback Queue Entry Structure
  // =========================================================================
  typedef struct packed {
    logic [ID_W-1:0]    id;
    logic [ADDR_W-1:0]  addr;
    logic [DATA_W-1:0]  wdata;
    logic [DATA_W/8-1:0] be;
  } wb_entry_t;

  // =========================================================================
  // Depth-2 FIFO Implementation (main slot + spill slot)
  // =========================================================================
  wb_entry_t main_slot_d, main_slot_q;
  wb_entry_t spill_slot_d, spill_slot_q;
  logic main_valid_d, main_valid_q;
  logic spill_valid_d, spill_valid_q;

  // writeback_req_gnt_o: grant FU whenever at least one slot is free now,
  // OR both slots are full but a grant is incoming (spill will open up this cycle)
  assign writeback_req_gnt_o = ~main_valid_q || ~spill_valid_q || writeback_req_gnt_i;
  // Output side: main slot has valid entry?
  assign writeback_req_o = main_valid_q;
  assign writeback_id_o = main_slot_q.id;
  assign writeback_addr_o = main_slot_q.addr;
  assign writeback_wdata_o = main_slot_q.wdata;
  assign writeback_be_o = main_slot_q.be;

  // =========================================================================
  // FIFO Logic — three sequential phases (combinatorial)
  //
  // Phase 1 — DRAIN  : if grant received, mark main slot as empty
  // Phase 2 — PROMOTE: if main is now empty and spill has data, move spill
  //                     into main immediately (no grant required).
  //                     This decouples promotion from the grant condition and
  //                     self-heals any stuck state (main=0, spill=1) in one cycle.
  // Phase 3 — ACCEPT : if FU is pushing a new result, place it in whichever
  //                     slot is free after phases 1-2.
  // =========================================================================
  always_comb begin
    main_slot_d  = main_slot_q;
    spill_slot_d = spill_slot_q;
    main_valid_d  = main_valid_q;
    spill_valid_d = spill_valid_q;

    // Phase 1 — DRAIN: grant pops the main slot
    if (writeback_req_gnt_i && main_valid_q) begin
      main_valid_d = 1'b0;
    end

    // Phase 2 — PROMOTE: whenever main is empty, pull spill up immediately
    if (~main_valid_d && spill_valid_d) begin
      main_slot_d  = spill_slot_q;
      main_valid_d  = 1'b1;
      spill_valid_d = 1'b0;
    end

    // Phase 3 — ACCEPT: place new FU result in the first free slot
    if (writeback_req_i) begin //if fu requests to write it's result into the writeback queue
      if (~main_valid_d) begin
        main_slot_d = '{
          id:    writeback_id_i,
          addr:  writeback_addr_i,
          wdata: writeback_wdata_i,
          be:    writeback_be_i
        };
        main_valid_d = 1'b1;
      end else if (~spill_valid_d) begin
        spill_slot_d = '{
          id:    writeback_id_i,
          addr:  writeback_addr_i,
          wdata: writeback_wdata_i,
          be:    writeback_be_i
        };
        spill_valid_d = 1'b1;
      end
    end
  end

  // =========================================================================
  // State Update on Clock Edge
  // =========================================================================
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      main_slot_q <= '{default: '0};
      spill_slot_q <= '{default: '0};
      main_valid_q <= 1'b0;
      spill_valid_q <= 1'b0;
    end else begin
      main_slot_q <= main_slot_d;
      spill_slot_q <= spill_slot_d;
      main_valid_q <= main_valid_d;
      spill_valid_q <= spill_valid_d;
    end
  end

  // =========================================================================
  // Debug Monitor (ALU=0, MFPU=1 only)
  // =========================================================================
  always_ff @(posedge clk_i) begin
    if (FU_ID == 0 || FU_ID == 1) begin
      $display("[WBQ][FU=%0d] main_v=%b main_addr=%0d main_data=0x%016h  spill_v=%b spill_addr=%0d spill_data=0x%016h  req_i=%b gnt_i=%b gnt_o=%b",
               FU_ID,
               main_valid_q, main_slot_q.addr, main_slot_q.wdata,
               spill_valid_q, spill_slot_q.addr, spill_slot_q.wdata,
               writeback_req_i, writeback_req_gnt_i, writeback_req_gnt_o);
    end
  end

endmodule
