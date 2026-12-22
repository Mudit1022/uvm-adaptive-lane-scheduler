// ============================================================================
// scheduler_buggy.sv - original design with ONLY the elaboration fixes.
// Still contains 3 functional bugs: dropped first item, tuner reads cleared counters, credit-reload deadlock.
// Changes vs. the original (functional behaviour intentionally NOT changed):
//  1. rule_based_weight_tuner : loop variables are now local (for (int i...)),
//     so always_comb and always_ff no longer share one 'i'.
//  2. weighted_rr_dispatcher  : shared 'i'/'k' removed (local loop variables);
//     lane_valid/lane_data and rr_ptr are now each driven by ONE always_ff.
//     Order inside that block: clear on handshake first, then set on dispatch.
//  3. top level               : fifo_occupancy zero-extended to the 16-bit port.
// ============================================================================

module simple_sync_fifo #(
    parameter int DATA_WIDTH = 32,
    parameter int DEPTH      = 16,
    parameter int ADDR_WIDTH = $clog2(DEPTH)
) (
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  wr_en,
    input  logic [DATA_WIDTH-1:0] wr_data,
    output logic                  full,
    input  logic                  rd_en,
    output logic [DATA_WIDTH-1:0] rd_data,
    output logic                  empty,
    output logic [ADDR_WIDTH:0]   occupancy
);
    logic [DATA_WIDTH-1:0] mem [0:DEPTH-1];
    logic [ADDR_WIDTH:0]   wr_ptr, rd_ptr;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr <= '0;
        end else if (wr_en && !full) begin
            mem[wr_ptr[ADDR_WIDTH-1:0]] <= wr_data;
            wr_ptr <= wr_ptr + 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            rd_ptr <= '0;
        end else if (rd_en && !empty) begin
            rd_ptr <= rd_ptr + 1'b1;
        end
    end

    assign rd_data    = mem[rd_ptr[ADDR_WIDTH-1:0]];
    assign empty      = (wr_ptr == rd_ptr);
    assign full       = ((wr_ptr[ADDR_WIDTH] != rd_ptr[ADDR_WIDTH]) &&
                         (wr_ptr[ADDR_WIDTH-1:0] == rd_ptr[ADDR_WIDTH-1:0]));
    assign occupancy  = wr_ptr - rd_ptr;
endmodule


module feature_monitor #(
    parameter int NUM_LANES     = 4,
    parameter int COUNTER_W     = 16,
    parameter int WINDOW_CYCLES = 256
) (
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic [NUM_LANES-1:0]     lane_valid,
    input  logic [NUM_LANES-1:0]     lane_ready,
    input  logic [15:0]              fifo_occupancy,
    output logic                     window_done,
    output logic [COUNTER_W-1:0]     busy_cnt   [NUM_LANES],
    output logic [COUNTER_W-1:0]     stall_cnt  [NUM_LANES],
    output logic [COUNTER_W-1:0]     serve_cnt  [NUM_LANES],
    output logic [COUNTER_W-1:0]     fifo_occ_avg
);
    logic [$clog2(WINDOW_CYCLES)-1:0] cycle_cnt;
    logic [COUNTER_W+15:0] fifo_occ_sum;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            cycle_cnt    <= '0;
            fifo_occ_sum <= '0;
            window_done   <= 1'b0;
            fifo_occ_avg  <= '0;
            for (int i = 0; i < NUM_LANES; i++) begin
                busy_cnt[i]  <= '0;
                stall_cnt[i] <= '0;
                serve_cnt[i] <= '0;
            end
        end else begin
            window_done   <= 1'b0;
            fifo_occ_sum  <= fifo_occ_sum + fifo_occupancy;

            for (int i = 0; i < NUM_LANES; i++) begin
                if (lane_valid[i]) busy_cnt[i] <= busy_cnt[i] + 1'b1;
                if (lane_valid[i] && !lane_ready[i]) stall_cnt[i] <= stall_cnt[i] + 1'b1;
                if (lane_valid[i] && lane_ready[i]) serve_cnt[i] <= serve_cnt[i] + 1'b1;
            end

            if (cycle_cnt == WINDOW_CYCLES-1) begin
                cycle_cnt    <= '0;
                window_done  <= 1'b1;
                fifo_occ_avg <= fifo_occ_sum / WINDOW_CYCLES;
                fifo_occ_sum <= '0;
                for (int i = 0; i < NUM_LANES; i++) begin
                    busy_cnt[i]  <= '0;
                    stall_cnt[i] <= '0;
                    serve_cnt[i] <= '0;
                end
            end else begin
                cycle_cnt <= cycle_cnt + 1'b1;
            end
        end
    end
endmodule


module rule_based_weight_tuner #(
    parameter int NUM_LANES  = 4,
    parameter int COUNTER_W  = 16,
    parameter int WEIGHT_W   = 4,
    parameter int MIN_WEIGHT = 1,
    parameter int MID_WEIGHT = 2,
    parameter int MAX_WEIGHT = 4,
    parameter int STALL_HIGH = 32,
    parameter int STALL_LOW  = 8,
    parameter int SERVE_HIGH = 32,
    parameter int SERVE_LOW  = 8,
    parameter int BUSY_HIGH  = 64,
    parameter int BUSY_LOW   = 16
) (
    input  logic                      clk,
    input  logic                      rst_n,
    input  logic                      update_en,
    input  logic [COUNTER_W-1:0]      busy_cnt   [NUM_LANES],
    input  logic [COUNTER_W-1:0]      stall_cnt  [NUM_LANES],
    input  logic [COUNTER_W-1:0]      serve_cnt  [NUM_LANES],
    output logic [WEIGHT_W-1:0]       lane_weight [NUM_LANES]
);
    logic [WEIGHT_W-1:0] next_weight [NUM_LANES];

    always_comb begin
        for (int i = 0; i < NUM_LANES; i++) begin
            if ((stall_cnt[i] > STALL_HIGH) && (serve_cnt[i] < SERVE_LOW))
                next_weight[i] = MIN_WEIGHT;
            else if ((serve_cnt[i] > SERVE_HIGH) && (stall_cnt[i] < STALL_LOW))
                next_weight[i] = MAX_WEIGHT;
            else
                next_weight[i] = MID_WEIGHT;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            for (int i = 0; i < NUM_LANES; i++) lane_weight[i] <= MID_WEIGHT;
        end else if (update_en) begin
            for (int i = 0; i < NUM_LANES; i++) lane_weight[i] <= next_weight[i];
        end
    end
endmodule


module weighted_rr_dispatcher #(
    parameter int NUM_LANES  = 4,
    parameter int DATA_WIDTH = 32,
    parameter int WEIGHT_W   = 4
) (
    input  logic                               clk,
    input  logic                               rst_n,
    input  logic                               fifo_empty,
    output logic                               fifo_rd_en,
    input  logic [DATA_WIDTH-1:0]              fifo_rd_data,
    input  logic [WEIGHT_W-1:0]                lane_weight [NUM_LANES],
    output logic [NUM_LANES-1:0]               lane_valid,
    input  logic [NUM_LANES-1:0]               lane_ready,
    output logic [NUM_LANES-1:0][DATA_WIDTH-1:0] lane_data
);
    logic [$clog2(NUM_LANES)-1:0] rr_ptr;
    logic [WEIGHT_W-1:0] credit [NUM_LANES];
    logic [NUM_LANES-1:0] lane_free;
    logic [NUM_LANES-1:0] grant, grant_d;
    logic any_grant, rd_en_d;

    assign lane_free = ~lane_valid;

    // lane_valid / lane_data / rr_ptr: single driver
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            lane_valid <= '0;
            lane_data  <= '0;
            rr_ptr     <= '0;
        end else begin
            for (int g = 0; g < NUM_LANES; g++)
                if (lane_valid[g] && lane_ready[g]) lane_valid[g] <= 1'b0;

            if (rd_en_d) begin
                for (int k = 0; k < NUM_LANES; k++) begin
                    if (grant_d[k]) begin
                        lane_data[k]  <= fifo_rd_data;
                        lane_valid[k] <= 1'b1;
                        rr_ptr        <= (k + 1) % NUM_LANES;
                    end
                end
            end
        end
    end

    always_comb begin
        grant     = '0;
        any_grant = 1'b0;
        if (!fifo_empty) begin
            for (int i = 0; i < NUM_LANES; i++) begin
                int idx;
                idx = (rr_ptr + i) % NUM_LANES;
                if (!any_grant && lane_free[idx] && (credit[idx] != 0)) begin
                    grant[idx] = 1'b1;
                    any_grant  = 1'b1;
                end
            end
        end
    end

    logic all_credit_zero;
    always_comb begin
        all_credit_zero = 1'b1;
        for (int j = 0; j < NUM_LANES; j++) begin
            if (credit[j] != '0) all_credit_zero = 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            fifo_rd_en <= 1'b0;
            for (int c = 0; c < NUM_LANES; c++) credit[c] <= 1;
        end else begin
            fifo_rd_en <= any_grant && !fifo_empty;

            if (all_credit_zero) begin
                for (int c = 0; c < NUM_LANES; c++) credit[c] <= lane_weight[c];
            end else if (any_grant) begin
                for (int c = 0; c < NUM_LANES; c++) begin
                    if (grant[c] && credit[c] != 0) credit[c] <= credit[c] - 1'b1;
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            grant_d <= '0;
            rd_en_d <= 1'b0;
        end else begin
            grant_d <= grant;
            rd_en_d <= fifo_rd_en;
        end
    end
endmodule


module adaptive_dynamic_lane_scheduler #(
    parameter int NUM_LANES     = 4,
    parameter int DATA_WIDTH    = 32,
    parameter int QUEUE_DEPTH   = 16,
    parameter int COUNTER_W     = 16,
    parameter int WEIGHT_W      = 4,
    parameter int WINDOW_CYCLES = 256
) (
    input  logic                                clk,
    input  logic                                rst_n,
    input  logic                                in_valid,
    output logic                                in_ready,
    input  logic [DATA_WIDTH-1:0]               in_data,
    output logic [NUM_LANES-1:0]                lane_valid,
    input  logic [NUM_LANES-1:0]                lane_ready,
    output logic [NUM_LANES-1:0][DATA_WIDTH-1:0] lane_data
);
    logic fifo_full, fifo_empty, fifo_rd_en;
    logic [DATA_WIDTH-1:0] fifo_rd_data;
    logic [$clog2(QUEUE_DEPTH):0] fifo_occupancy;
    logic fifo_wr_en;

    logic window_done;
    logic [COUNTER_W-1:0] busy_cnt   [NUM_LANES];
    logic [COUNTER_W-1:0] stall_cnt  [NUM_LANES];
    logic [COUNTER_W-1:0] serve_cnt  [NUM_LANES];
    logic [COUNTER_W-1:0] fifo_occ_avg;
    logic [WEIGHT_W-1:0] lane_weight [NUM_LANES];

    assign in_ready   = !fifo_full;
    assign fifo_wr_en = in_valid && in_ready;

    simple_sync_fifo #(.DATA_WIDTH(DATA_WIDTH), .DEPTH(QUEUE_DEPTH)) u_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en(fifo_wr_en), .wr_data(in_data), .full(fifo_full),
        .rd_en(fifo_rd_en), .rd_data(fifo_rd_data), .empty(fifo_empty),
        .occupancy(fifo_occupancy)
    );

    feature_monitor #(.NUM_LANES(NUM_LANES), .COUNTER_W(COUNTER_W), .WINDOW_CYCLES(WINDOW_CYCLES)) u_monitor (
        .clk(clk), .rst_n(rst_n),
        .lane_valid(lane_valid), .lane_ready(lane_ready),
        .fifo_occupancy({{(16-($clog2(QUEUE_DEPTH)+1)){1'b0}}, fifo_occupancy}),
        .window_done(window_done),
        .busy_cnt(busy_cnt), .stall_cnt(stall_cnt), .serve_cnt(serve_cnt),
        .fifo_occ_avg(fifo_occ_avg)
    );

    rule_based_weight_tuner #(.NUM_LANES(NUM_LANES), .COUNTER_W(COUNTER_W), .WEIGHT_W(WEIGHT_W)) u_tuner (
        .clk(clk), .rst_n(rst_n), .update_en(window_done),
        .busy_cnt(busy_cnt), .stall_cnt(stall_cnt), .serve_cnt(serve_cnt),
        .lane_weight(lane_weight)
    );

    weighted_rr_dispatcher #(.NUM_LANES(NUM_LANES), .DATA_WIDTH(DATA_WIDTH), .WEIGHT_W(WEIGHT_W)) u_dispatch (
        .clk(clk), .rst_n(rst_n),
        .fifo_empty(fifo_empty), .fifo_rd_en(fifo_rd_en), .fifo_rd_data(fifo_rd_data),
        .lane_weight(lane_weight),
        .lane_valid(lane_valid), .lane_ready(lane_ready), .lane_data(lane_data)
    );
endmodule
