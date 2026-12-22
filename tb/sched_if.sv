interface sched_if(input logic clk);
  import uvm_pkg::*;
  import sched_defs_pkg::*;

  logic rst_n;
  logic                                        in_valid;
  logic                                        in_ready;
  logic [DATA_WIDTH-1:0]                       in_data;
  logic [NUM_LANES-1:0]                        lane_valid;
  logic [NUM_LANES-1:0]                        lane_ready;
  logic [NUM_LANES-1:0][DATA_WIDTH-1:0]        lane_data;

  // probes into the DUT (assigned in tb_top)
  logic                                        window_done;
  logic [WEIGHT_W-1:0]                         lane_weight [NUM_LANES];

  clocking drv_cb @(posedge clk);
    default input #1step output #1;
    output in_valid, in_data, lane_ready;
    input  in_ready, lane_valid, lane_data;
  endclocking

  clocking mon_cb @(posedge clk);
    default input #1step;
    input in_valid, in_ready, in_data, lane_valid, lane_ready, lane_data;
  endclocking

  genvar g;
  generate
    for (g = 0; g < NUM_LANES; g++) begin : g_chk
      // valid/data must hold until the lane accepts
      a_hold: assert property (@(posedge clk) disable iff (!rst_n)
        (lane_valid[g] && !lane_ready[g]) |=> (lane_valid[g] && $stable(lane_data[g])))
        else uvm_report_error("SVA", $sformatf("lane %0d: valid dropped or data changed before ready", g));
      // no X data on a valid lane
      a_known: assert property (@(posedge clk) disable iff (!rst_n)
        lane_valid[g] |-> !$isunknown(lane_data[g]))
        else uvm_report_error("SVA", $sformatf("lane %0d: X/Z data while valid", g));
    end
  endgenerate

  a_valid_known: assert property (@(posedge clk) disable iff (!rst_n) !$isunknown(lane_valid))
    else uvm_report_error("SVA", "lane_valid is X/Z");
  a_ready_known: assert property (@(posedge clk) disable iff (!rst_n) !$isunknown(in_ready))
    else uvm_report_error("SVA", "in_ready is X/Z");
endinterface
