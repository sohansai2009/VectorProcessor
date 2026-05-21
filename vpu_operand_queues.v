// =============================================================================
// VPU_operand_queues_stage.v
// Module: operand_queues_stage
//
// Description:
//   Receives raw element data from the VRF (two read ports: A and B) and
//   dispatches correctly-formatted operands to each functional unit:
//     - ALU  (2 operands: vs2 / vs1 or vd_op)
//     - MFPU (3 operands: vs2 / vs1 / vd_op for FMA)
//     - STU  (1 operand: vs3 store data)
//     - SLDU / ADDRGEN shared mux (1 operand + target_fu tag)
//     - MASKU (2 operands: [0] = vs2 data, [1] = mask register vs2 for
//              mask-producing ops)
//
//   Each queue implements:
//     - A depth-2 FIFO to decouple VRF read latency from FU consumption
//     - Operand type conversion (sign-extend, zero-extend, widening, narrowing)
//     - Reduction neutral-element insertion for the first beat of a reduction
//     - Element-count tracking and valid/ready handshake to consumer FUs
//
//   NrOperandQueues must equal the number of distinct read channels
//   (default 4: VS2-A, VS1-B, VD_OP-B, MASK-A).
// =============================================================================

module vpu_operand_queues #(
  parameter NrLanes         = 8,
  parameter NrOperandQueues = 4,
  parameter ELEM_W          = 64,
  parameter LOG_VL          = 6
)(
  // -------------------------------------------------------------------------
  // Clock / Reset
  // -------------------------------------------------------------------------
  input  wire                             clk_i,
  input  wire                             rst_ni,

  // -------------------------------------------------------------------------
  // Lane ID
  // -------------------------------------------------------------------------
  input  wire [2:0]                       lane_id_i,

  // -------------------------------------------------------------------------
  // VRF Read Data (from Vector Register File, both read ports merged)
  // Packed: operand_i[q*ELEM_W +: ELEM_W] = data for queue q
  // -------------------------------------------------------------------------
  input  wire [NrOperandQueues*ELEM_W-1:0]  operand_i,
  input  wire [NrOperandQueues-1:0]         operand_valid_i,

  // -------------------------------------------------------------------------
  // Operand Transfer Accounting (from Operand Requester)
  // operand_issued_i[q] pulses when requester issues a VRF read for queue q
  // -------------------------------------------------------------------------
  input  wire [NrOperandQueues-1:0]         operand_issued_i,
  output wire [NrOperandQueues-1:0]         operand_queue_ready_o,

  // -------------------------------------------------------------------------
  // Operand Queue Command Interface (from Operand Requester)
  // Flattened operand_queue_cmd_t, one set of fields per queue
  // -------------------------------------------------------------------------
  input  wire [NrOperandQueues*4-1:0]         opqueue_cmd_id_i,
  input  wire [NrOperandQueues*3-1:0]         opqueue_cmd_eew_i,
  input  wire [NrOperandQueues*LOG_VL-1:0]    opqueue_cmd_elem_count_i,
  input  wire [NrOperandQueues*2-1:0]         opqueue_cmd_conv_i,        // opqueue_conversion_e
  input  wire [NrOperandQueues*2-1:0]         opqueue_cmd_ntr_red_i,     // neutral element for reductions
  input  wire [NrOperandQueues-1:0]           opqueue_cmd_is_reduct_i,
  input  wire [NrOperandQueues*3-1:0]         opqueue_cmd_target_fu_i,   // target_fu_e  //from the operand_requester, this tells us to which FU's we need to send the operands.  
  input  wire [NrOperandQueues-1:0]           opqueue_cmd_valid_i,

  // -------------------------------------------------------------------------
  // LSU Exception Flush (kill in-flight entries)
  // -------------------------------------------------------------------------
  input  wire                               lsu_ex_flush_i,
  output wire                               lsu_ex_flush_o,

  // -------------------------------------------------------------------------
  // ALU Operand Output (2 operands)
  //   Packed: alu_operand_o[k*ELEM_W +: ELEM_W], k = {0=vs2, 1=vs1}
  // -------------------------------------------------------------------------
  output wire [2*ELEM_W-1:0]               alu_operand_o,
  output wire [1:0]                         alu_operand_valid_o,
  input  wire [1:0]                         alu_operand_ready_i,

  // -------------------------------------------------------------------------
  // MFPU Operand Output (3 operands)
  //   Packed: mfpu_operand_o[k*ELEM_W +: ELEM_W], k = {0=vs2, 1=vs1, 2=vd}
  // -------------------------------------------------------------------------
  output wire [3*ELEM_W-1:0]               mfpu_operand_o,
  output wire [2:0]                         mfpu_operand_valid_o,
  input  wire [2:0]                         mfpu_operand_ready_i,

  // -------------------------------------------------------------------------
  // VFPU Operand Output (3 operands)
  //   Packed: vfpu_operand_o[k*ELEM_W +: ELEM_W], k = {0=vs2, 1=vs1, 2=vd}
  // -------------------------------------------------------------------------
  output wire [3*ELEM_W-1:0]               vfpu_operand_o,
  output wire [2:0]                         vfpu_operand_valid_o,
  input  wire [2:0]                         vfpu_operand_ready_i,

  // -------------------------------------------------------------------------
  // Store Unit Operand Output
  // -------------------------------------------------------------------------
  output wire [ELEM_W-1:0]                  stu_operand_o,
  output wire                               stu_operand_valid_o,
  input  wire                               stu_operand_ready_i,

  // -------------------------------------------------------------------------
  // SLDU / ADDRGEN Shared Operand Output
  //   target_fu tag determines routing in downstream sldu_addrgen_mux
  // -------------------------------------------------------------------------
  output wire [ELEM_W-1:0]                  sldu_addrgen_operand_o,
  output wire [2:0]                         sldu_addrgen_operand_target_fu_o,   // target_fu_e
  output wire                               sldu_addrgen_operand_valid_o,
  input  wire                               sldu_addrgen_operand_ready_i,

  // -------------------------------------------------------------------------
  // Mask Unit Operand Output (2 operands from opqueues, indices [0:1])
  //   [0] = vs2 data (for mask-arithmetic src)
  //   [1] = mask register operand
  // -------------------------------------------------------------------------
  output wire [2*ELEM_W-1:0]               mask_operand_o,
  output wire [1:0]                         mask_operand_valid_o,
  input  wire [1:0]                         mask_operand_ready_i
);

  // =========================================================================
  // OPERAND QUEUES IMPLEMENTATION (4 Independent FIFOs)
  // =========================================================================

  // =========================================================================
  // 0. TYPE DEFINITIONS & PARAMETERS
  // =========================================================================
  localparam OPQUEUE_FIFO_DEPTH = 2;  // Decouple VRF latency
  localparam TARGET_FU_ALU = 3'd0;
  localparam TARGET_FU_MFPU = 3'd1;
  localparam TARGET_FU_VFPU = 3'd2;
  localparam TARGET_FU_MASK = 3'd3;
  localparam TARGET_FU_SLDU = 3'd4;
  localparam TARGET_FU_STU = 3'd5;

  localparam CONV_NONE = 2'd0;
  localparam CONV_ZEXT = 2'd1;     // Zero-extend (widening)
  localparam CONV_SEXT = 2'd2;     // Sign-extend (widening)
  localparam CONV_NARROW = 2'd3;   // Narrow (slice)

  typedef struct packed {
    logic [ELEM_W-1:0]   data;
    logic [3:0]          cmd_id;
    logic [2:0]          eew;
    logic [LOG_VL-1:0]   elem_count;
    logic [1:0]          conv;
    logic [1:0]          ntr_red;
    logic                is_reduct;
    logic [2:0]          target_fu;
    logic                first_beat;      // For reduction neutral element<<<<<<
  } operand_fifo_entry_t;

  // =========================================================================
  // 1. FIFO QUEUE STRUCTURES (Per operand queue)
  // =========================================================================

  // Per-queue dequeue enable: only pop when the target FU accepts the data.
  // Declared here (before the generate block) and assigned in section 6.
  //   Q0: VS2  → ALU[0], MFPU[0], VFPU[0], MASK[0]
  //   Q1: VS1  → ALU[1], MFPU[1], VFPU[1]
  //   Q2: VD   → MFPU[2], VFPU[2]
  //   Q3: MISC → STU, SLDU, MASK[1]
  wire [NrOperandQueues-1:0] per_queue_dequeue;

  operand_fifo_entry_t fifo_q[NrOperandQueues][OPQUEUE_FIFO_DEPTH];
  logic [NrOperandQueues-1:0] fifo_valid[OPQUEUE_FIFO_DEPTH];
  logic [NrOperandQueues-1:0] fifo_full;
  logic [NrOperandQueues-1:0] fifo_empty;

  // Write/Read pointers per queue
  logic [$clog2(OPQUEUE_FIFO_DEPTH)-1:0] fifo_wrptr[NrOperandQueues];
  logic [$clog2(OPQUEUE_FIFO_DEPTH)-1:0] fifo_rdptr[NrOperandQueues];

  // =========================================================================
  // 2. FIFO MANAGEMENT (Depth-2 FIFO per queue)
  // =========================================================================
  generate
    for (genvar q = 0; q < NrOperandQueues; q++) begin : gen_fifo_logic

      // -----------------------------------------------------------------------
      // CMD PIPELINE REGISTER (1-cycle delay to match VRF read latency)
      //
      // Cycle N:   operand_issued_i fires, cmd fields valid → register all of them
      //            VRF receives read address → begins 1-cycle read
      // Cycle N+1: VRF data arrives (vrf_valid=1) + registered cmd → enqueue fires
      //
      // Without this register, by cycle N+1 the requester may have already moved
      // to the next instruction's cmd fields, causing metadata corruption.
      // -----------------------------------------------------------------------
      logic               operand_issued_q;
      logic [3:0]         cmd_id_q;
      logic [2:0]         cmd_eew_q;
      logic [LOG_VL-1:0]  cmd_elem_count_q;
      logic [1:0]         cmd_conv_q;
      logic [1:0]         cmd_ntr_red_q;
      logic               cmd_is_reduct_q;
      logic [2:0]         cmd_target_fu_q;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          operand_issued_q  <= 1'b0;
          cmd_id_q          <= 4'h0;
          cmd_eew_q         <= 3'h0;
          cmd_elem_count_q  <= '0;
          cmd_conv_q        <= 2'h0;
          cmd_ntr_red_q     <= 2'h0;
          cmd_is_reduct_q   <= 1'b0;
          cmd_target_fu_q   <= 3'h0;
        end else begin
          operand_issued_q <= operand_issued_i[q];
          cmd_id_q         <= opqueue_cmd_id_i[q*4 +: 4];
          cmd_eew_q        <= opqueue_cmd_eew_i[q*3 +: 3];
          cmd_elem_count_q <= opqueue_cmd_elem_count_i[q*LOG_VL +: LOG_VL];
          cmd_conv_q       <= opqueue_cmd_conv_i[q*2 +: 2];
          cmd_ntr_red_q    <= opqueue_cmd_ntr_red_i[q*2 +: 2];
          cmd_is_reduct_q  <= opqueue_cmd_is_reduct_i[q];
          cmd_target_fu_q  <= opqueue_cmd_target_fu_i[q*3 +: 3];
        end
      end
`
      // VRF data arrives on cycle N+1 (1-cycle read latency)
      wire [ELEM_W-1:0] vrf_data = operand_i[q*ELEM_W +: ELEM_W];
      wire              vrf_valid = operand_valid_i[q];

      // FIFO occupancy
      assign fifo_full[q] = (fifo_wrptr[q] != fifo_rdptr[q]) &&
                           (fifo_wrptr[q] == ({~fifo_rdptr[q][$clog2(OPQUEUE_FIFO_DEPTH)-1],
                                              fifo_rdptr[q][$clog2(OPQUEUE_FIFO_DEPTH)-2:0]}));
      assign fifo_empty[q] = (fifo_wrptr[q] == fifo_rdptr[q]);

      // Enqueue on cycle N+1: registered issued aligns with VRF data
      wire enqueue = operand_issued_q && !fifo_full[q] && vrf_valid;
      // Dequeue only when the target FU has accepted this data (valid && ready).
      // per_queue_dequeue[q] is driven in section 6 based on which FU consumes Q[q].
      wire dequeue = per_queue_dequeue[q];

      // FIFO pointer updates
      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          fifo_wrptr[q] <= '0;
          fifo_rdptr[q] <= '0;
        end else begin
          if (lsu_ex_flush_i) begin
            fifo_wrptr[q] <= '0;
            fifo_rdptr[q] <= '0;
          end else begin
            if (enqueue) begin
              fifo_wrptr[q] <= fifo_wrptr[q] + 1;
            end
            if (dequeue) begin
              fifo_rdptr[q] <= fifo_rdptr[q] + 1;
            end
          end
        end
      end

      // Store command metadata when enqueuing
      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          for (int i = 0; i < OPQUEUE_FIFO_DEPTH; i++) begin
            fifo_q[q][i]      <= '0;
            fifo_valid[i][q]  <= 1'b0;  // depth=i, queue=q
          end
        end else begin
          if (lsu_ex_flush_i) begin
            for (int i = 0; i < OPQUEUE_FIFO_DEPTH; i++) begin
              fifo_valid[i][q] <= 1'b0;
            end
          end else begin
            // Enqueue new data (use registered cmd fields — aligned with VRF data)
            if (enqueue) begin
              fifo_q[q][fifo_wrptr[q]].data       <= vrf_data;
              fifo_q[q][fifo_wrptr[q]].cmd_id     <= cmd_id_q;
              fifo_q[q][fifo_wrptr[q]].eew        <= cmd_eew_q;
              fifo_q[q][fifo_wrptr[q]].elem_count <= cmd_elem_count_q;
              fifo_q[q][fifo_wrptr[q]].conv        <= cmd_conv_q;
              fifo_q[q][fifo_wrptr[q]].ntr_red     <= cmd_ntr_red_q;
              fifo_q[q][fifo_wrptr[q]].is_reduct   <= cmd_is_reduct_q;
              fifo_q[q][fifo_wrptr[q]].target_fu   <= cmd_target_fu_q;
              fifo_q[q][fifo_wrptr[q]].first_beat  <= 1'b1;
              fifo_valid[fifo_wrptr[q]][q]          <= 1'b1;  // depth=wrptr, queue=q
            end

            // Dequeue (clear valid)
            if (dequeue) begin
              fifo_valid[fifo_rdptr[q]][q] <= 1'b0;  // depth=rdptr, queue=q
            end
          end
        end
      end

      // -----------------------------------------------------------------------
      // PENDING BIT — tracks a cmd that is in the pipeline register (cycle N)
      // but has not yet committed to the FIFO (cycle N+1).
      // Without this, the requester could fire a second operand_issued_i on
      // cycle N+1 while the first cmd is still in-flight, and the FIFO would
      // appear to have space — causing the second cmd to overwrite the register.
      // -----------------------------------------------------------------------
      logic pending_q;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          pending_q <= 1'b0;
        end else begin
          if (lsu_ex_flush_i) begin
            pending_q <= 1'b0;
          end else if (operand_issued_i[q]) begin
            pending_q <= 1'b1;   // cmd entered pipeline register on cycle N
          end else if (enqueue) begin
            pending_q <= 1'b0;   // cmd committed to FIFO on cycle N+1
          end
        end
      end

      // Ready only when FIFO has space AND no cmd is already in-flight
      assign operand_queue_ready_o[q] = !fifo_full[q] && !pending_q;

      // -----------------------------------------------------------------------
      // DEBUG MONITOR — enqueue path for each queue
      // -----------------------------------------------------------------------
      always_ff @(posedge clk_i) begin
        if (enqueue)
          $display("[OPQUEUE][Q%0d][ENQUEUE] vrf_data=0x%016h  vrf_valid=%0b  issued_q=%0b  target_fu=%0d",
                   q, vrf_data, vrf_valid, operand_issued_q, cmd_target_fu_q);
        else if (operand_issued_q && !vrf_valid)
          $display("[OPQUEUE][Q%0d][STALL]   issued_q=1 but vrf_valid=0  (VRF data not ready)", q);
        else if (operand_issued_q && fifo_full[q])
          $display("[OPQUEUE][Q%0d][STALL]   issued_q=1 but fifo_full=1  (FIFO has no space)", q);
      end
    end
  endgenerate

  // =========================================================================
  // 3. DATA CONVERSION (EEW, Widening, Narrowing, Neutral Element)
  // =========================================================================
  generate
    for (genvar q = 0; q < NrOperandQueues; q++) begin : gen_conv_logic
      operand_fifo_entry_t current_entry = fifo_q[q][fifo_rdptr[q]];
      logic [ELEM_W-1:0] converted_data;

      always_comb begin
        converted_data = current_entry.data;

        // Apply conversion (EEW modifications)
        case (current_entry.conv)
          CONV_NONE: begin
            converted_data = current_entry.data;
          end
          CONV_ZEXT: begin
            // Zero-extend for widening: insert zeros in upper bits
            if (current_entry.eew == 3'd1) begin  // 8->16
              converted_data = {{8{1'b0}}, current_entry.data[7:0]};
            end else if (current_entry.eew == 3'd2) begin  // 16->32
              converted_data = {{16{1'b0}}, current_entry.data[15:0]};
            end else if (current_entry.eew == 3'd3) begin  // 32->64
              converted_data = {{32{1'b0}}, current_entry.data[31:0]};
            end
          end
          CONV_SEXT: begin
            // Sign-extend for widening: replicate sign bit
            if (current_entry.eew == 3'd1) begin  // 8->16
              converted_data = {{8{current_entry.data[7]}}, current_entry.data[7:0]};
            end else if (current_entry.eew == 3'd2) begin  // 16->32
              converted_data = {{16{current_entry.data[15]}}, current_entry.data[15:0]};
            end else if (current_entry.eew == 3'd3) begin  // 32->64
              converted_data = {{32{current_entry.data[31]}}, current_entry.data[31:0]};
            end
          end
          CONV_NARROW: begin
            // Narrow: slice lower bits
            if (current_entry.eew == 3'd0) begin  // 16->8
              converted_data = current_entry.data[7:0];
            end else if (current_entry.eew == 3'd1) begin  // 32->16
              converted_data = current_entry.data[15:0];
            end else if (current_entry.eew == 3'd2) begin  // 64->32
              converted_data = current_entry.data[31:0];
            end
          end
          default: converted_data = current_entry.data;
        endcase

        // Apply neutral element for first beat of reduction
        if (current_entry.is_reduct && current_entry.first_beat) begin
          case (current_entry.ntr_red)
            2'd0: converted_data = {ELEM_W{1'b0}};  // 0 for VREDSUM, VFREDSUM
            2'd1: converted_data = {1'b0, {(ELEM_W-1){1'b1}}};  // Max negative for VREDMAX
            2'd2: converted_data = {1'b1, {(ELEM_W-1){1'b0}}};  // Min positive for VREDMIN
            2'd3: converted_data = {ELEM_W{1'b1}};  // All 1s (unused)
            default: converted_data = {ELEM_W{1'b0}};
          endcase
        end
      end

      // =====================================================================
      // 4. OUTPUT ROUTING (Demux to target FU based on target_fu field)
      // =====================================================================
      logic [ELEM_W-1:0] queue_operand_data = converted_data;
      logic              queue_operand_valid = fifo_valid[fifo_rdptr[q]][q];  // depth=rdptr, queue=q

      // ALU: operands 0 (VS2) and 1 (VS1)
      logic alu_valid_q = queue_operand_valid && (current_entry.target_fu == TARGET_FU_ALU);
      logic alu_ready_q;

      // MFPU: operands 0 (VS2), 1 (VS1), 2 (VD_OP)
      logic mfpu_valid_q = queue_operand_valid && (current_entry.target_fu == TARGET_FU_MFPU);
      logic mfpu_ready_q;

      // VFPU: operands 0 (VS2), 1 (VS1), 2 (VD_OP)
      logic vfpu_valid_q = queue_operand_valid && (current_entry.target_fu == TARGET_FU_VFPU);
      logic vfpu_ready_q;

      // SLDU: operand with target_fu tag
      logic sldu_valid_q = queue_operand_valid && (current_entry.target_fu == TARGET_FU_SLDU);
      logic sldu_ready_q;

      // MASK: operand for mask unit
      logic mask_valid_q = queue_operand_valid && (current_entry.target_fu == TARGET_FU_MASK);
      logic mask_ready_q;

      // STU: operand for store unit
      logic stu_valid_q = queue_operand_valid && (current_entry.target_fu == TARGET_FU_STU);
      logic stu_ready_q;
    end
  endgenerate

  // =========================================================================
  // 5. OUTPUT MUX & HANDSHAKE LOGIC
  // =========================================================================
  
  // ALU output: operands [0] = VS2 (q0), [1] = VS1 (q1)
  wire alu_valid_0 = fifo_valid[fifo_rdptr[0]][0] &&
                     (fifo_q[0][fifo_rdptr[0]].target_fu == TARGET_FU_ALU);
  wire alu_valid_1 = fifo_valid[fifo_rdptr[1]][1] &&
                     (fifo_q[1][fifo_rdptr[1]].target_fu == TARGET_FU_ALU);

  assign alu_operand_o[ELEM_W-1:0]        = fifo_q[0][fifo_rdptr[0]].data;
  assign alu_operand_o[2*ELEM_W-1:ELEM_W] = fifo_q[1][fifo_rdptr[1]].data;
  assign alu_operand_valid_o[0] = alu_valid_0;
  assign alu_operand_valid_o[1] = alu_valid_1;

  // MFPU output: operands [0] = VS2 (q0), [1] = VS1 (q1), [2] = VD_OP (q2)
  wire mfpu_valid_0 = fifo_valid[fifo_rdptr[0]][0] &&
                      (fifo_q[0][fifo_rdptr[0]].target_fu == TARGET_FU_MFPU);
  wire mfpu_valid_1 = fifo_valid[fifo_rdptr[1]][1] &&
                      (fifo_q[1][fifo_rdptr[1]].target_fu == TARGET_FU_MFPU);
  wire mfpu_valid_2 = fifo_valid[fifo_rdptr[2]][2] &&
                      (fifo_q[2][fifo_rdptr[2]].target_fu == TARGET_FU_MFPU);

  assign mfpu_operand_o[ELEM_W-1:0]          = fifo_q[0][fifo_rdptr[0]].data;
  assign mfpu_operand_o[2*ELEM_W-1:ELEM_W]   = fifo_q[1][fifo_rdptr[1]].data;
  assign mfpu_operand_o[3*ELEM_W-1:2*ELEM_W] = fifo_q[2][fifo_rdptr[2]].data;
  assign mfpu_operand_valid_o[0] = mfpu_valid_0;
  assign mfpu_operand_valid_o[1] = mfpu_valid_1;
  assign mfpu_operand_valid_o[2] = mfpu_valid_2;

  // VFPU output: operands [0] = VS2 (q0), [1] = VS1 (q1), [2] = VD_OP (q2)
  wire vfpu_valid_0 = fifo_valid[fifo_rdptr[0]][0] &&
                      (fifo_q[0][fifo_rdptr[0]].target_fu == TARGET_FU_VFPU);
  wire vfpu_valid_1 = fifo_valid[fifo_rdptr[1]][1] &&
                      (fifo_q[1][fifo_rdptr[1]].target_fu == TARGET_FU_VFPU);
  wire vfpu_valid_2 = fifo_valid[fifo_rdptr[2]][2] &&
                      (fifo_q[2][fifo_rdptr[2]].target_fu == TARGET_FU_VFPU);

  assign vfpu_operand_o[ELEM_W-1:0]          = fifo_q[0][fifo_rdptr[0]].data;
  assign vfpu_operand_o[2*ELEM_W-1:ELEM_W]   = fifo_q[1][fifo_rdptr[1]].data;
  assign vfpu_operand_o[3*ELEM_W-1:2*ELEM_W] = fifo_q[2][fifo_rdptr[2]].data;
  assign vfpu_operand_valid_o[0] = vfpu_valid_0;
  assign vfpu_operand_valid_o[1] = vfpu_valid_1;
  assign vfpu_operand_valid_o[2] = vfpu_valid_2;

  // STU output: operand from q3 with STU target
  wire stu_valid = fifo_valid[fifo_rdptr[3]][3] &&
                   (fifo_q[3][fifo_rdptr[3]].target_fu == TARGET_FU_STU);

  assign stu_operand_o        = fifo_q[3][fifo_rdptr[3]].data;
  assign stu_operand_valid_o  = stu_valid;

  // SLDU/ADDRGEN output: operand from q3 with SLDU target
  wire sldu_valid = fifo_valid[fifo_rdptr[3]][3] &&
                    (fifo_q[3][fifo_rdptr[3]].target_fu == TARGET_FU_SLDU);

  assign sldu_addrgen_operand_o            = fifo_q[3][fifo_rdptr[3]].data;
  assign sldu_addrgen_operand_target_fu_o  = fifo_q[3][fifo_rdptr[3]].target_fu;
  assign sldu_addrgen_operand_valid_o      = sldu_valid;

  // MASK output: operands [0] = VS2 (q0), [1] = MASK (q3)
  wire mask_valid_0 = fifo_valid[fifo_rdptr[0]][0] &&
                      (fifo_q[0][fifo_rdptr[0]].target_fu == TARGET_FU_MASK);
  wire mask_valid_1 = fifo_valid[fifo_rdptr[3]][3] &&
                      (fifo_q[3][fifo_rdptr[3]].target_fu == TARGET_FU_MASK);

  assign mask_operand_o[ELEM_W-1:0] = fifo_q[0][fifo_rdptr[0]].data;
  assign mask_operand_o[2*ELEM_W-1:ELEM_W] = fifo_q[3][fifo_rdptr[3]].data;
  assign mask_operand_valid_o[0] = mask_valid_0;
  assign mask_operand_valid_o[1] = mask_valid_1;

  // =========================================================================
  // 6. CONSUMER READY SIGNALS (Gated dequeue)
  // =========================================================================
  // ALU ready when both operands are accepted
  wire alu_dequeue = alu_operand_valid_o[0] && alu_operand_ready_i[0] &&  //when alu ready to accept both the operands and the op_queues for both the operands have valid data, then, dequeue signal will be asserted
                     alu_operand_valid_o[1] && alu_operand_ready_i[1];

  // MFPU ready when both source operands (VS2=op0, VS1=op1) are accepted.
  // operand[2] is the VD accumulator used only by FMA-type instructions
  // (VMACC, VNMSAC, VMADD, VNMSUB); it does not gate the dequeue for
  // 2-operand instructions such as VMUL and VMULH.
  wire mfpu_dequeue = mfpu_operand_valid_o[0] && mfpu_operand_ready_i[0] &&
                      mfpu_operand_valid_o[1] && mfpu_operand_ready_i[1];

  // VFPU ready when both source operands (VS2=op0, VS1=op1) are accepted.
  // operand[2] is the VD accumulator used only by FMA-type instructions
  // (VFMADD, VFNMADD, VFMSUB, VFNMSUB); it does not gate the dequeue for
  // 2-operand instructions such as VFMIN and VFMAX.
  wire vfpu_dequeue = vfpu_operand_valid_o[0] && vfpu_operand_ready_i[0] &&
                      vfpu_operand_valid_o[1] && vfpu_operand_ready_i[1];

  // STU ready
  wire stu_dequeue = stu_operand_valid_o && stu_operand_ready_i;

  // SLDU ready
  wire sldu_dequeue = sldu_addrgen_operand_valid_o && sldu_addrgen_operand_ready_i;

  // MASK ready when both operands are accepted
  wire mask_dequeue = mask_operand_valid_o[0] && mask_operand_ready_i[0] &&
                      mask_operand_valid_o[1] && mask_operand_ready_i[1];

  // Per-queue dequeue: pop only when the FU that owns this queue entry accepts it.
  // Each queue serves specific FUs; only one target_fu tag can be active per entry.
  assign per_queue_dequeue[0] = alu_dequeue || mfpu_dequeue || vfpu_dequeue || mask_dequeue;
  assign per_queue_dequeue[1] = alu_dequeue || mfpu_dequeue || vfpu_dequeue;
  assign per_queue_dequeue[2] = mfpu_dequeue || vfpu_dequeue;
  assign per_queue_dequeue[3] = stu_dequeue  || sldu_dequeue || mask_dequeue;

  // =========================================================================
  // 7. EXCEPTION FLUSH
  // =========================================================================
  assign lsu_ex_flush_o = lsu_ex_flush_i;

  // =========================================================================
  // 8. DEBUG MONITOR — ALU dequeue (data leaving FIFO toward VALU)
  // =========================================================================
  always_ff @(posedge clk_i) begin
    if (alu_dequeue)
      $display("[OPQUEUE][ALU_DEQUEUE] vs2(q0)=0x%016h  vs1(q1)=0x%016h  valid0=%0b  valid1=%0b",
               fifo_q[0][fifo_rdptr[0]].data,
               fifo_q[1][fifo_rdptr[1]].data,
               alu_valid_0, alu_valid_1);
    else begin
      if (alu_valid_0 && !alu_operand_ready_i[0])
        $display("[OPQUEUE][ALU_WAIT]  q0 valid but VALU not ready (alu_operand_ready_i[0]=0)");
      if (alu_valid_1 && !alu_operand_ready_i[1])
        $display("[OPQUEUE][ALU_WAIT]  q1 valid but VALU not ready (alu_operand_ready_i[1]=0)");
    end
  end

endmodule
