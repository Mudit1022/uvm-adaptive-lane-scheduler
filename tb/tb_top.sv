`timescale 1ns/1ps

// Checks the weight tuner against its stated rules, with margins so the
// window alignment of this checker does not cause false failures.
module tuner_chk(sched_if vif);
  import uvm_pkg::*;
  import sched_defs_pkg::*;
  localparam int MIN_W = 1;
  localparam int MAX_W = 4;
  int serve [NUM_LANES];
  int stall [NUM_LANES];
  int exp_w [NUM_LANES];
  bit pending;

  always @(posedge vif.clk) begin
    if (!vif.rst_n) begin
      pending = 0;
      for (int i = 0; i < NUM_LANES; i++) begin serve[i] = 0; stall[i] = 0; exp_w[i] = 0; end
    end else begin
      if (pending) begin
        for (int i = 0; i < NUM_LANES; i++)
          if (exp_w[i] != 0 && vif.lane_weight[i] !== exp_w[i])
            uvm_report_error("TUNER", $sformatf("lane %0d weight=%0d, expected %0d from window counters", i, vif.lane_weight[i], exp_w[i]));
        pending = 0;
      end
      if (vif.window_done) begin
        for (int i = 0; i < NUM_LANES; i++) begin
          exp_w[i] = 0;
          if      (stall[i] > 48 && serve[i] < 4) exp_w[i] = MIN_W;
          else if (serve[i] > 48 && stall[i] < 4) exp_w[i] = MAX_W;
          serve[i] = 0; stall[i] = 0;
        end
        pending = 1;
      end
      for (int i = 0; i < NUM_LANES; i++) begin
        if (vif.lane_valid[i] && vif.lane_ready[i])       serve[i]++;
        else if (vif.lane_valid[i] && !vif.lane_ready[i]) stall[i]++;
      end
    end
  end
endmodule

module tb_top;
  import uvm_pkg::*;
  `include "uvm_macros.svh"
  import sched_defs_pkg::*;
  import sched_pkg::*;

  logic clk = 0;
  always #5 clk = ~clk;

  sched_if vif(clk);

  adaptive_dynamic_lane_scheduler #(
    .NUM_LANES(NUM_LANES), .DATA_WIDTH(DATA_WIDTH), .QUEUE_DEPTH(QUEUE_DEPTH),
    .COUNTER_W(COUNTER_W), .WEIGHT_W(WEIGHT_W), .WINDOW_CYCLES(WINDOW_CYCLES)
  ) dut (
    .clk(clk), .rst_n(vif.rst_n),
    .in_valid(vif.in_valid), .in_ready(vif.in_ready), .in_data(vif.in_data),
    .lane_valid(vif.lane_valid), .lane_ready(vif.lane_ready), .lane_data(vif.lane_data)
  );

  assign vif.window_done = dut.window_done;
  generate
    for (genvar g = 0; g < NUM_LANES; g++) begin : g_probe
      assign vif.lane_weight[g] = dut.lane_weight[g];
    end
  endgenerate

  tuner_chk u_tuner_chk(vif);

  initial begin
    vif.rst_n = 0;
    repeat (5) @(posedge clk);
    #1 vif.rst_n = 1;
  end

  initial begin
    uvm_config_db#(virtual sched_if)::set(null, "*", "vif", vif);
    run_test();
  end

  initial begin
    #20ms;
    `uvm_fatal("TIMEOUT", "simulation timeout: DUT likely hung")
  end

  initial begin
    $dumpfile("sched.vcd");
    $dumpvars(0, tb_top);
  end
endmodule
