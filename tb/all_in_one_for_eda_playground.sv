package sched_defs_pkg;
  localparam int NUM_LANES     = 4;
  localparam int DATA_WIDTH    = 32;
  localparam int QUEUE_DEPTH   = 16;
  localparam int COUNTER_W     = 16;
  localparam int WEIGHT_W      = 4;
  localparam int WINDOW_CYCLES = 256;
endpackage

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

package sched_pkg;
  import uvm_pkg::*;
  `include "uvm_macros.svh"
  import sched_defs_pkg::*;

  `uvm_analysis_imp_decl(_in)
  `uvm_analysis_imp_decl(_lane)
  `uvm_analysis_imp_decl(_cin)
  `uvm_analysis_imp_decl(_clane)

  localparam int DRAIN_CYCLES = 3000;

  typedef enum {LANE_DISPATCH, LANE_CONSUME} lane_kind_e;

  // ---------------------------------------------------------------- items
  class in_item extends uvm_sequence_item;
    rand bit [DATA_WIDTH-1:0] data;
    rand int unsigned         gap;
    int unsigned              stall_cycles;
    constraint c_gap { gap dist {0 := 60, [1:3] := 30, [4:10] := 10}; }
    `uvm_object_utils(in_item)
    function new(string name = "in_item"); super.new(name); endfunction
  endclass

  class lane_item extends uvm_sequence_item;
    lane_kind_e              kind;
    int unsigned             lane;
    bit [DATA_WIDTH-1:0]     data;
    `uvm_object_utils(lane_item)
    function new(string name = "lane_item"); super.new(name); endfunction
  endclass

  class sched_cfg extends uvm_object;
    `uvm_object_utils(sched_cfg)
    int unsigned ready_pct [NUM_LANES];   // % of cycles each lane is ready
    function new(string name = "sched_cfg");
      super.new(name);
      foreach (ready_pct[i]) ready_pct[i] = 70;
    endfunction
  endclass

  // ------------------------------------------------------------- sequence
  class in_seq extends uvm_sequence #(in_item);
    `uvm_object_utils(in_seq)
    int unsigned n     = 100;
    bit          burst = 0;
    static int unsigned uid = 0;
    function new(string name = "in_seq"); super.new(name); endfunction
    task body();
      repeat (n) begin
        req = in_item::type_id::create("req");
        start_item(req);
        if (!req.randomize() with { if (local::burst) gap == 0; })
          `uvm_fatal("RAND", "randomize failed")
        req.data[15:0] = uid[15:0];   // unique tag so loss/reorder is visible
        uid++;
        finish_item(req);
      end
    endtask
  endclass

  // --------------------------------------------------------- input agent
  class in_driver extends uvm_driver #(in_item);
    `uvm_component_utils(in_driver)
    virtual sched_if vif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual sched_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "vif not set")
    endfunction
    task run_phase(uvm_phase phase);
      in_item      cur  = null;
      int unsigned gap_left = 0;
      bit          busy = 0;
      vif.drv_cb.in_valid <= 0;
      vif.drv_cb.in_data  <= '0;
      wait (vif.rst_n === 1'b1);
      forever begin
        @(vif.drv_cb);                       // every decision is made on a clock edge
        if (busy && vif.drv_cb.in_ready === 1'b1) begin
          busy = 0;                          // handshake completed on this edge
          seq_item_port.item_done();
          cur = null;
        end
        if (cur == null) begin
          seq_item_port.try_next_item(cur);  // null when the sequence has nothing yet
          if (cur != null) gap_left = cur.gap;
        end
        if (cur == null) begin
          vif.drv_cb.in_valid <= 0;
        end else if (!busy) begin
          if (gap_left > 0) begin
            gap_left--;
            vif.drv_cb.in_valid <= 0;
          end else begin
            vif.drv_cb.in_valid <= 1;
            vif.drv_cb.in_data  <= cur.data;
            busy = 1;
          end
        end
      end
    endtask
  endclass

  class in_monitor extends uvm_monitor;
    `uvm_component_utils(in_monitor)
    virtual sched_if vif;
    uvm_analysis_port #(in_item) ap;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      ap = new("ap", this);
      if (!uvm_config_db#(virtual sched_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "vif not set")
    endfunction
    task run_phase(uvm_phase phase);
      int unsigned stalls = 0;
      forever begin
        @(vif.mon_cb);
        if (vif.rst_n !== 1'b1) begin stalls = 0; continue; end
        if (vif.mon_cb.in_valid === 1'b1) begin
          if (vif.mon_cb.in_ready === 1'b1) begin
            in_item t = in_item::type_id::create("t");
            t.data = vif.mon_cb.in_data;
            t.stall_cycles = stalls;
            stalls = 0;
            ap.write(t);
          end else stalls++;
        end
      end
    endtask
  endclass

  class in_agent extends uvm_agent;
    `uvm_component_utils(in_agent)
    uvm_sequencer #(in_item) sqr;
    in_driver  drv;
    in_monitor mon;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      sqr = uvm_sequencer#(in_item)::type_id::create("sqr", this);
      drv = in_driver::type_id::create("drv", this);
      mon = in_monitor::type_id::create("mon", this);
    endfunction
    function void connect_phase(uvm_phase phase);
      drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction
  endclass

  // --------------------------------------------------------- lane agent
  class lane_driver extends uvm_component;
    `uvm_component_utils(lane_driver)
    virtual sched_if vif;
    sched_cfg cfg;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual sched_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "vif not set")
      if (!uvm_config_db#(sched_cfg)::get(this, "", "cfg", cfg))
        `uvm_fatal("NOCFG", "cfg not set")
    endfunction
    task run_phase(uvm_phase phase);
      logic [NUM_LANES-1:0] rdy;
      vif.drv_cb.lane_ready <= '0;
      forever begin
        @(vif.drv_cb);
        for (int i = 0; i < NUM_LANES; i++)
          rdy[i] = ($urandom_range(99) < cfg.ready_pct[i]);
        vif.drv_cb.lane_ready <= rdy;
      end
    endtask
  endclass

  class lane_monitor extends uvm_monitor;
    `uvm_component_utils(lane_monitor)
    virtual sched_if vif;
    uvm_analysis_port #(lane_item) ap;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      ap = new("ap", this);
      if (!uvm_config_db#(virtual sched_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "vif not set")
    endfunction
    task run_phase(uvm_phase phase);
      bit [NUM_LANES-1:0] prev_valid = '0;
      bit [NUM_LANES-1:0] prev_hs    = '0;
      forever begin
        @(vif.mon_cb);
        if (vif.rst_n !== 1'b1) begin prev_valid = '0; prev_hs = '0; continue; end
        for (int i = 0; i < NUM_LANES; i++) begin
          bit lv = (vif.mon_cb.lane_valid[i] === 1'b1);
          bit hs = lv && (vif.mon_cb.lane_ready[i] === 1'b1);
          if (lv && (!prev_valid[i] || prev_hs[i])) begin
            lane_item d = lane_item::type_id::create("d");
            d.kind = LANE_DISPATCH; d.lane = i; d.data = vif.mon_cb.lane_data[i];
            ap.write(d);
          end
          if (hs) begin
            lane_item c = lane_item::type_id::create("c");
            c.kind = LANE_CONSUME; c.lane = i; c.data = vif.mon_cb.lane_data[i];
            ap.write(c);
          end
          prev_valid[i] = lv;
          prev_hs[i]    = hs;
        end
      end
    endtask
  endclass

  class lane_agent extends uvm_agent;
    `uvm_component_utils(lane_agent)
    lane_driver  drv;
    lane_monitor mon;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      drv = lane_driver::type_id::create("drv", this);
      mon = lane_monitor::type_id::create("mon", this);
    endfunction
  endclass

  // --------------------------------------------------------- scoreboard
  class sched_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(sched_scoreboard)
    uvm_analysis_imp_in   #(in_item,   sched_scoreboard) in_imp;
    uvm_analysis_imp_lane #(lane_item, sched_scoreboard) lane_imp;

    bit [DATA_WIDTH-1:0] exp_q [$];
    bit [NUM_LANES-1:0]  lane_held;
    int unsigned n_in, n_disp, n_cons;
    int unsigned per_lane_disp [NUM_LANES];

    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      in_imp   = new("in_imp", this);
      lane_imp = new("lane_imp", this);
    endfunction

    function void write_in(in_item t);
      exp_q.push_back(t.data);
      n_in++;
    endfunction

    function void write_lane(lane_item t);
      if (t.kind == LANE_DISPATCH) begin
        n_disp++;
        per_lane_disp[t.lane]++;
        if (lane_held[t.lane])
          `uvm_error("OVERWRITE", $sformatf("lane %0d got a new dispatch while still holding an item", t.lane))
        lane_held[t.lane] = 1;
        if (exp_q.size() == 0)
          `uvm_error("PHANTOM", $sformatf("lane %0d dispatched data 0x%08h but nothing was outstanding", t.lane, t.data))
        else begin
          bit [DATA_WIDTH-1:0] exp_d = exp_q.pop_front();
          if (exp_d !== t.data) begin
            int found = -1;
            foreach (exp_q[j]) if (found < 0 && exp_q[j] === t.data) found = j;
            if (found >= 0) begin
              `uvm_error("DROPPED", $sformatf("lane %0d: %0d item(s) skipped (first skipped 0x%08h) before delivering 0x%08h", t.lane, found+1, exp_d, t.data))
              repeat (found + 1) void'(exp_q.pop_front());
            end else
              `uvm_error("DATA", $sformatf("lane %0d: expected 0x%08h (FIFO order) got 0x%08h, which is not outstanding", t.lane, exp_d, t.data))
          end
        end
      end else begin
        n_cons++;
        if (!lane_held[t.lane])
          `uvm_error("CONSUME", $sformatf("lane %0d completed with no item held", t.lane))
        lane_held[t.lane] = 0;
      end
    endfunction

    task run_phase(uvm_phase phase);
      int unsigned last_disp;
      forever begin
        last_disp = n_disp;
        #20us;
        if (exp_q.size() > 0 && n_disp == last_disp && lane_held != {NUM_LANES{1'b1}})
          `uvm_fatal("HANG", $sformatf("%0d item(s) waiting, no dispatch for 20us although a lane is free (held=%b)", exp_q.size(), lane_held))
      end
    endtask

    function void check_phase(uvm_phase phase);
      if (exp_q.size() != 0)
        `uvm_error("LOST", $sformatf("%0d accepted item(s) never dispatched (first lost: 0x%08h)", exp_q.size(), exp_q[0]))
      if (lane_held != '0)
        `uvm_error("STUCK", $sformatf("lanes still holding data at end of test: %b", lane_held))
    endfunction

    function void report_phase(uvm_phase phase);
      `uvm_info("SB", $sformatf("accepted=%0d dispatched=%0d completed=%0d per-lane=%p",
                n_in, n_disp, n_cons, per_lane_disp), UVM_NONE)
    endfunction
  endclass

  // ----------------------------------------------------------- coverage
  class sched_cov extends uvm_component;
    `uvm_component_utils(sched_cov)
    uvm_analysis_imp_cin   #(in_item,   sched_cov) in_imp;
    uvm_analysis_imp_clane #(lane_item, sched_cov) lane_imp;
    bit [NUM_LANES-1:0] busy;

    covergroup cg_disp with function sample(int unsigned lane, int unsigned others);
      cp_lane   : coverpoint lane   { bins l[] = {[0:NUM_LANES-1]}; }
      cp_others : coverpoint others { bins none = {0};
                                      bins some = {[1:NUM_LANES-2]};
                                      bins all_but_one = {NUM_LANES-1}; }
      x_lane_others : cross cp_lane, cp_others;
    endgroup

    covergroup cg_in with function sample(int unsigned stall);
      cp_stall : coverpoint stall { bins no_stall    = {0};
                                    bins brief_stall = {[1:3]};
                                    bins long_stall  = {[4:$]}; }
    endgroup

    function new(string name, uvm_component parent);
      super.new(name, parent);
      cg_disp = new();
      cg_in   = new();
    endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      in_imp   = new("in_imp", this);
      lane_imp = new("lane_imp", this);
    endfunction
    function void write_cin(in_item t);
      cg_in.sample(t.stall_cycles);
    endfunction
    function void write_clane(lane_item t);
      if (t.kind == LANE_DISPATCH) begin
        cg_disp.sample(t.lane, $countones(busy));
        busy[t.lane] = 1;
      end else busy[t.lane] = 0;
    endfunction
  endclass

  // ---------------------------------------------------------------- env
  class sched_env extends uvm_env;
    `uvm_component_utils(sched_env)
    in_agent         ia;
    lane_agent       la;
    sched_scoreboard sb;
    sched_cov        cov;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      ia  = in_agent::type_id::create("ia", this);
      la  = lane_agent::type_id::create("la", this);
      sb  = sched_scoreboard::type_id::create("sb", this);
      cov = sched_cov::type_id::create("cov", this);
    endfunction
    function void connect_phase(uvm_phase phase);
      ia.mon.ap.connect(sb.in_imp);
      ia.mon.ap.connect(cov.in_imp);
      la.mon.ap.connect(sb.lane_imp);
      la.mon.ap.connect(cov.lane_imp);
    endfunction
  endclass

  // -------------------------------------------------------------- tests
  class sched_base_test extends uvm_test;
    `uvm_component_utils(sched_base_test)
    sched_env env;
    sched_cfg cfg;
    virtual sched_if vif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      uvm_report_server::get_server().set_max_quit_count(25);
      cfg = sched_cfg::type_id::create("cfg");
      uvm_config_db#(sched_cfg)::set(this, "env.*", "cfg", cfg);
      env = sched_env::type_id::create("env", this);
      if (!uvm_config_db#(virtual sched_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "vif not set")
    endfunction
    function void set_ready(int unsigned pct);
      foreach (cfg.ready_pct[i]) cfg.ready_pct[i] = pct;
    endfunction
    task wait_clks(int unsigned n);
      repeat (n) @(posedge vif.clk);
    endtask
    task drive(int unsigned n, bit burst = 0);
      in_seq s = in_seq::type_id::create("s");
      s.n = n; s.burst = burst;
      s.start(env.ia.sqr);
    endtask
    task drain();
      set_ready(100);
      wait_clks(DRAIN_CYCLES);
    endtask
  endclass

  // 1) Four back-to-back items, all lanes ready: first thing to debug
  class sched_smoke_test extends sched_base_test;
    `uvm_component_utils(sched_smoke_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
      phase.raise_objection(this);
      set_ready(100);
      wait_clks(10);
      drive(4, 1);
      drain();
      phase.drop_objection(this);
    endtask
  endclass

  // 2) Constrained-random traffic, random per-lane readiness
  class sched_rand_test extends sched_base_test;
    `uvm_component_utils(sched_rand_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
      phase.raise_objection(this);
      foreach (cfg.ready_pct[i]) cfg.ready_pct[i] = $urandom_range(30, 100);
      wait_clks(10);
      drive(500, 0);
      drain();
      phase.drop_objection(this);
    endtask
  endclass

  // 3) All lanes blocked: FIFO fills, in_ready drops, then release
  class sched_backpressure_test extends sched_base_test;
    `uvm_component_utils(sched_backpressure_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
      phase.raise_objection(this);
      set_ready(0);
      wait_clks(10);
      fork
        drive(100, 1);
        begin wait_clks(300); set_ready(100); end
      join
      drain();
      phase.drop_objection(this);
    endtask
  endclass

  // 4) Lane 0 never ready: the tuner should push its weight to MIN over a few windows
  class sched_slow_lane_test extends sched_base_test;
    `uvm_component_utils(sched_slow_lane_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
      phase.raise_objection(this);
      set_ready(100);
      cfg.ready_pct[0] = 0;
      wait_clks(10);
      drive(2000, 1);
      wait_clks(2 * WINDOW_CYCLES);
      drain();
      phase.drop_objection(this);
    endtask
  endclass
endpackage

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
