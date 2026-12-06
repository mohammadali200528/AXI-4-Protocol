// Combined AXI4 Full DESIGN file for EDA Playground
// Contains design modules only; testbenches are separate.


// ============================================================
// FILE: axi4_master.v
// ============================================================
// Simple AXI4 burst master (in-order, one write and one read outstanding).
// A user-side command interface starts a burst; write data is streamed in
// through win_*; read beats appear on rd_*. Write and read run independently.
module axi4_master #(
    parameter DATA_W = 32,
    parameter ADDR_W = 32,
    parameter ID_W   = 4
)(
    input  wire                   aclk,
    input  wire                   aresetn,
    // ---- user command interface ----
    input  wire                   start_wr,
    input  wire                   start_rd,
    input  wire [ADDR_W-1:0]      cmd_addr,
    input  wire [7:0]             cmd_len,      // beats - 1
    input  wire [2:0]             cmd_size,
    input  wire [1:0]             cmd_burst,    // 0 FIXED, 1 INCR, 2 WRAP
    input  wire [ID_W-1:0]        cmd_id,
    input  wire                   cmd_lock,
    input  wire [3:0]             cmd_cache,
    input  wire [2:0]             cmd_prot,
    input  wire [3:0]             cmd_qos,
    input  wire [3:0]             cmd_region,
    // ---- user write-data stream ----
    input  wire                   win_valid,
    input  wire [DATA_W-1:0]      win_data,
    input  wire [DATA_W/8-1:0]    win_strb,
    output wire                   win_ready,
    // ---- user status / read results ----
    output reg                    wr_done,      // stays 1 until next start_wr
    output reg  [ID_W-1:0]        wr_id,
    output reg  [1:0]             wr_resp,
    output wire                   rd_valid,
    output wire [DATA_W-1:0]      rd_data,
    output wire                   rd_last,
    output wire [ID_W-1:0]        rd_id,
    output wire [1:0]             rd_resp,
    output reg                    rd_done,      // stays 1 until next start_rd
    // ---- AXI4 master ports ----
    output wire [ID_W-1:0]        awid,
    output wire [ADDR_W-1:0]      awaddr,
    output wire [7:0]             awlen,
    output wire [2:0]             awsize,
    output wire [1:0]             awburst,
    output wire                   awlock,
    output wire [3:0]             awcache,
    output wire [2:0]             awprot,
    output wire [3:0]             awqos,
    output wire [3:0]             awregion,
    output wire                   awvalid,
    input  wire                   awready,
    output wire [DATA_W-1:0]      wdata,
    output wire [DATA_W/8-1:0]    wstrb,
    output wire                   wlast,
    output wire                   wvalid,
    input  wire                   wready,
    input  wire [ID_W-1:0]        bid,
    input  wire [1:0]             bresp,
    input  wire                   bvalid,
    output wire                   bready,
    output wire [ID_W-1:0]        arid,
    output wire [ADDR_W-1:0]      araddr,
    output wire [7:0]             arlen,
    output wire [2:0]             arsize,
    output wire [1:0]             arburst,
    output wire                   arlock,
    output wire [3:0]             arcache,
    output wire [2:0]             arprot,
    output wire [3:0]             arqos,
    output wire [3:0]             arregion,
    output wire                   arvalid,
    input  wire                   arready,
    input  wire [ID_W-1:0]        rid,
    input  wire [DATA_W-1:0]      rdata,
    input  wire [1:0]             rresp,
    input  wire                   rlast,
    input  wire                   rvalid,
    output wire                   rready
);
    // ------------------------------------------------------------- write FSM
    localparam WS_IDLE = 2'd0, WS_AW = 2'd1, WS_DATA = 2'd2, WS_RESP = 2'd3;
    reg [1:0]        wst;
    reg [ADDR_W-1:0] aw_addr_r;
    reg [7:0]        aw_len_r;
    wire [7:0]       wcnt;
    wire             wlast_c;
    reg [2:0]        aw_size_r;
    reg [1:0]        aw_burst_r;
    reg [ID_W-1:0]   aw_id_r;
    reg              aw_lock_r;
    reg [3:0]        aw_cache_r, aw_qos_r, aw_region_r;
    reg [2:0]        aw_prot_r;

    assign awid     = aw_id_r;     assign awaddr  = aw_addr_r;
    assign awlen    = aw_len_r;    assign awsize  = aw_size_r;
    assign awburst  = aw_burst_r;  assign awlock  = aw_lock_r;
    assign awcache  = aw_cache_r;  assign awprot  = aw_prot_r;
    assign awqos    = aw_qos_r;    assign awregion = aw_region_r;
    assign awvalid  = (wst == WS_AW);

    assign wvalid    = (wst == WS_DATA) & win_valid;
    assign wdata     = win_data;
    assign wstrb     = win_strb;
    assign wlast     = wlast_c;
    assign win_ready = (wst == WS_DATA) & wready;
    assign bready    = (wst == WS_RESP);

    beat_counter u_wcnt (.clk(aclk), .aresetn(aresetn), .clear(wst == WS_IDLE),
                         .inc(wvalid & wready), .len(aw_len_r), .count(wcnt), .last(wlast_c));

    always @(posedge aclk) begin
        if (!aresetn) begin
            wst     <= WS_IDLE;
            wr_done <= 1'b0;
            wr_id   <= {ID_W{1'b0}};
            wr_resp <= 2'b00;
        end else begin
            case (wst)
                WS_IDLE: if (start_wr) begin
                    aw_addr_r   <= cmd_addr;   aw_len_r    <= cmd_len;
                    aw_size_r   <= cmd_size;   aw_burst_r  <= cmd_burst;
                    aw_id_r     <= cmd_id;     aw_lock_r   <= cmd_lock;
                    aw_cache_r  <= cmd_cache;  aw_prot_r   <= cmd_prot;
                    aw_qos_r    <= cmd_qos;    aw_region_r <= cmd_region;
                    wr_done     <= 1'b0;
                    wst         <= WS_AW;
                end
                WS_AW:   if (awready) wst <= WS_DATA;
                WS_DATA: if (wvalid && wready && wlast) wst <= WS_RESP;
                WS_RESP: if (bvalid) begin
                    wr_done <= 1'b1;
                    wr_id   <= bid;
                    wr_resp <= bresp;
                    wst     <= WS_IDLE;
                end
            endcase
        end
    end

    // -------------------------------------------------------------- read FSM
    localparam RS_IDLE = 2'd0, RS_AR = 2'd1, RS_DATA = 2'd2;
    reg [1:0]        rst_s;
    reg [ADDR_W-1:0] ar_addr_r;
    reg [7:0]        ar_len_r;
    reg [2:0]        ar_size_r;
    reg [1:0]        ar_burst_r;
    reg [ID_W-1:0]   ar_id_r;
    reg              ar_lock_r;
    reg [3:0]        ar_cache_r, ar_qos_r, ar_region_r;
    reg [2:0]        ar_prot_r;

    assign arid     = ar_id_r;     assign araddr  = ar_addr_r;
    assign arlen    = ar_len_r;    assign arsize  = ar_size_r;
    assign arburst  = ar_burst_r;  assign arlock  = ar_lock_r;
    assign arcache  = ar_cache_r;  assign arprot  = ar_prot_r;
    assign arqos    = ar_qos_r;    assign arregion = ar_region_r;
    assign arvalid  = (rst_s == RS_AR);
    assign rready   = (rst_s == RS_DATA);

    assign rd_valid = (rst_s == RS_DATA) & rvalid;
    assign rd_data  = rdata;
    assign rd_last  = rlast;
    assign rd_id    = rid;
    assign rd_resp  = rresp;

    always @(posedge aclk) begin
        if (!aresetn) begin
            rst_s   <= RS_IDLE;
            rd_done <= 1'b0;
        end else begin
            case (rst_s)
                RS_IDLE: if (start_rd) begin
                    ar_addr_r   <= cmd_addr;   ar_len_r    <= cmd_len;
                    ar_size_r   <= cmd_size;   ar_burst_r  <= cmd_burst;
                    ar_id_r     <= cmd_id;     ar_lock_r   <= cmd_lock;
                    ar_cache_r  <= cmd_cache;  ar_prot_r   <= cmd_prot;
                    ar_qos_r    <= cmd_qos;    ar_region_r <= cmd_region;
                    rd_done     <= 1'b0;
                    rst_s       <= RS_AR;
                end
                RS_AR:   if (arready) rst_s <= RS_DATA;
                RS_DATA: if (rvalid && rlast) begin
                    rd_done <= 1'b1;
                    rst_s   <= RS_IDLE;
                end
                default: rst_s <= RS_IDLE;
            endcase
        end
    end
endmodule


// ============================================================
// FILE: axi4_slave.v
// ============================================================
// AXI4 slave (in-order, one write and one read transaction at a time).
// Built from: internal memory, burst_addr_gen (x2), beat_counter (x2).
//   write side: IDLE -> DATA (until WLAST) -> RESP
//   read  side: IDLE -> DATA (until beat == LEN)
module axi4_slave #(
    parameter DATA_W    = 32,
    parameter ADDR_W    = 32,
    parameter ID_W      = 4,
    parameter MEM_BYTES = 128,
    parameter BASE_ADDR = 0
)(
    input  wire                   aclk,
    input  wire                   aresetn,
    // write address
    input  wire [ID_W-1:0]        awid,
    input  wire [ADDR_W-1:0]      awaddr,
    input  wire [7:0]             awlen,
    input  wire [2:0]             awsize,
    input  wire [1:0]             awburst,
    input  wire                   awvalid,
    output wire                   awready,
    // write data
    input  wire [DATA_W-1:0]      wdata,
    input  wire [DATA_W/8-1:0]    wstrb,
    input  wire                   wlast,
    input  wire                   wvalid,
    output wire                   wready,
    // write response
    output wire [ID_W-1:0]        bid,
    output wire [1:0]             bresp,
    output wire                   bvalid,
    input  wire                   bready,
    // read address
    input  wire [ID_W-1:0]        arid,
    input  wire [ADDR_W-1:0]      araddr,
    input  wire [7:0]             arlen,
    input  wire [2:0]             arsize,
    input  wire [1:0]             arburst,
    input  wire                   arvalid,
    output wire                   arready,
    // read data
    output wire [ID_W-1:0]        rid,
    output wire [DATA_W-1:0]      rdata,
    output wire [1:0]             rresp,
    output wire                   rlast,
    output wire                   rvalid,
    input  wire                   rready
);
    // ---------------- write side ----------------
    localparam W_IDLE = 2'd0, W_DATA = 2'd1, W_RESP = 2'd2;
    reg [1:0]        wst;
    reg [ID_W-1:0]   w_id;
    reg [ADDR_W-1:0] w_start;
    reg [7:0]        w_len;
    reg [2:0]        w_size;
    reg [1:0]        w_burst;
    reg              w_err;

    wire [7:0]        w_beat;
    wire [ADDR_W-1:0] w_addr;
    wire              w_hs  = (wst == W_DATA) & wvalid;     // a write beat is accepted
    reg               w_oob;

    assign awready = (wst == W_IDLE);
    assign wready  = (wst == W_DATA);
    assign bvalid  = (wst == W_RESP);
    assign bid     = w_id;
    assign bresp   = w_err ? 2'b10 : 2'b00;

    beat_counter u_wcnt (.clk(aclk), .aresetn(aresetn), .clear(wst == W_IDLE),
                         .inc(w_hs), .len(w_len), .count(w_beat), .last());
    burst_addr_gen #(.ADDR_W(ADDR_W)) u_waddr (.start_addr(w_start), .len(w_len), .size(w_size),
                         .burst(w_burst), .beat(w_beat), .addr(w_addr));

    always @(posedge aclk) begin
        if (!aresetn) begin
            wst   <= W_IDLE;
            w_err <= 1'b0;
        end else case (wst)
            W_IDLE: if (awvalid) begin
                w_id    <= awid;
                w_start <= awaddr;
                w_len   <= awlen;
                w_size  <= awsize;
                w_burst <= awburst;
                w_err   <= 1'b0;
                wst     <= W_DATA;
            end
            W_DATA: if (wvalid) begin
                if (w_oob) w_err <= 1'b1;
                if (wlast) wst <= W_RESP;
            end
            W_RESP: if (bready) wst <= W_IDLE;
            default: wst <= W_IDLE;
        endcase
    end

    // ---------------- read side ----------------
    localparam R_IDLE = 1'b0, R_DATA = 1'b1;
    reg              rst_s;
    reg [ID_W-1:0]   r_id;
    reg [ADDR_W-1:0] r_start;
    reg [7:0]        r_len;
    reg [2:0]        r_size;
    reg [1:0]        r_burst;

    wire [7:0]        r_beat;
    wire [ADDR_W-1:0] r_addr;
    wire              r_last_c;
    reg               r_oob;
    wire              r_hs = (rst_s == R_DATA) & rready;

    assign arready = (rst_s == R_IDLE);
    assign rvalid  = (rst_s == R_DATA);
    assign rid     = r_id;
    assign rresp   = r_oob ? 2'b10 : 2'b00;
    assign rlast   = rvalid & r_last_c;

    beat_counter u_rcnt (.clk(aclk), .aresetn(aresetn), .clear(rst_s == R_IDLE),
                         .inc(r_hs), .len(r_len), .count(r_beat), .last(r_last_c));
    burst_addr_gen #(.ADDR_W(ADDR_W)) u_raddr (.start_addr(r_start), .len(r_len), .size(r_size),
                         .burst(r_burst), .beat(r_beat), .addr(r_addr));

    always @(posedge aclk) begin
        if (!aresetn) rst_s <= R_IDLE;
        else case (rst_s)
            R_IDLE: if (arvalid) begin
                r_id    <= arid;
                r_start <= araddr;
                r_len   <= arlen;
                r_size  <= arsize;
                r_burst <= arburst;
                rst_s   <= R_DATA;
            end
            R_DATA: if (rready && r_last_c) rst_s <= R_IDLE;
        endcase
    end

    // ---------------- memory ----------------
    localparam STRB_W = DATA_W/8;

    reg [7:0] mem [0:MEM_BYTES-1];
    integer k;
    initial for (k = 0; k < MEM_BYTES; k = k + 1) mem[k] = 8'h00;

    // ---- write (synchronous) ----
    integer wi, widx;
    reg [ADDR_W-1:0] wbase;
    always @(posedge aclk) begin
        if (w_hs) begin
            wbase = (w_addr / STRB_W) * STRB_W;
            for (wi = 0; wi < STRB_W; wi = wi + 1)
                if (wstrb[wi]) begin
                    widx = wbase - BASE_ADDR + wi;
                    if (widx >= 0 && widx < MEM_BYTES) mem[widx] <= wdata[8*wi +: 8];
                end
        end
    end

    // ---- write error check (combinational) ----
    integer ei, eidx;
    reg [ADDR_W-1:0] ebase;
    always @* begin
        ebase = (w_addr / STRB_W) * STRB_W;
        w_oob  = 1'b0;
        for (ei = 0; ei < STRB_W; ei = ei + 1)
            if (wstrb[ei]) begin
                eidx = ebase - BASE_ADDR + ei;
                if (!(eidx >= 0 && eidx < MEM_BYTES)) w_oob = 1'b1;
            end
    end

    // ---- read (combinational) ----
    reg [DATA_W-1:0] rdata_c;
    assign rdata = rdata_c;
    integer rj, ridx;
    reg [ADDR_W-1:0] rbase;
    always @* begin
        rbase = (r_addr / STRB_W) * STRB_W;
        r_oob  = 1'b0;
        rdata_c = {DATA_W{1'b0}};
        for (rj = 0; rj < STRB_W; rj = rj + 1) begin
            ridx = rbase - BASE_ADDR + rj;
            if (ridx >= 0 && ridx < MEM_BYTES) rdata_c[8*rj +: 8] = mem[ridx];
            else r_oob = 1'b1;
        end
    end
endmodule


// ============================================================
// FILE: axi4_top.v
// ============================================================
// Top level: 1 AXI4 master -> 2 AXI4 slaves  (same idea as your AXI4-Lite top)
//   slave 0: 0x00-0x7F    slave 1: 0x80-0xFF   (decoded on addr[7])
// Address decode and the response muxes live here (no separate interconnect).
module axi4_top #(
    parameter DATA_W    = 32,
    parameter ADDR_W    = 32,
    parameter ID_W      = 4,
    parameter MEM_BYTES = 128
)(
    input  wire                   aclk,
    input  wire                   aresetn,
    // user command interface
    input  wire                   start_wr,
    input  wire                   start_rd,
    input  wire [ADDR_W-1:0]      cmd_addr,
    input  wire [7:0]             cmd_len,
    input  wire [2:0]             cmd_size,
    input  wire [1:0]             cmd_burst,
    input  wire [ID_W-1:0]        cmd_id,
    input  wire                   cmd_lock,
    input  wire [3:0]             cmd_cache,
    input  wire [2:0]             cmd_prot,
    input  wire [3:0]             cmd_qos,
    input  wire [3:0]             cmd_region,
    // user write-data stream
    input  wire                   win_valid,
    input  wire [DATA_W-1:0]      win_data,
    input  wire [DATA_W/8-1:0]    win_strb,
    output wire                   win_ready,
    // user status / read results
    output wire                   wr_done,
    output wire [ID_W-1:0]        wr_id,
    output wire [1:0]             wr_resp,
    output wire                   rd_valid,
    output wire [DATA_W-1:0]      rd_data,
    output wire                   rd_last,
    output wire [ID_W-1:0]        rd_id,
    output wire [1:0]             rd_resp,
    output wire                   rd_done
);
    // ---------------- master-side AXI wires ----------------
    wire [ID_W-1:0]     awid, arid, bid, rid;
    wire [ADDR_W-1:0]   awaddr, araddr;
    wire [7:0]          awlen, arlen;
    wire [2:0]          awsize, arsize;
    wire [1:0]          awburst, arburst, bresp, rresp;
    wire                awvalid, awready, arvalid, arready;
    wire [DATA_W-1:0]   wdata, rdata;
    wire [DATA_W/8-1:0] wstrb;
    wire                wlast, wvalid, wready, bvalid, bready, rlast, rvalid, rready;

    axi4_master #(.DATA_W(DATA_W), .ADDR_W(ADDR_W), .ID_W(ID_W)) u_master (
        .aclk(aclk), .aresetn(aresetn),
        .start_wr(start_wr), .start_rd(start_rd),
        .cmd_addr(cmd_addr), .cmd_len(cmd_len), .cmd_size(cmd_size), .cmd_burst(cmd_burst),
        .cmd_id(cmd_id), .cmd_lock(cmd_lock), .cmd_cache(cmd_cache), .cmd_prot(cmd_prot),
        .cmd_qos(cmd_qos), .cmd_region(cmd_region),
        .win_valid(win_valid), .win_data(win_data), .win_strb(win_strb), .win_ready(win_ready),
        .wr_done(wr_done), .wr_id(wr_id), .wr_resp(wr_resp),
        .rd_valid(rd_valid), .rd_data(rd_data), .rd_last(rd_last), .rd_id(rd_id),
        .rd_resp(rd_resp), .rd_done(rd_done),
        .awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize), .awburst(awburst),
        .awlock(), .awcache(), .awprot(), .awqos(), .awregion(),
        .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(wstrb), .wlast(wlast), .wvalid(wvalid), .wready(wready),
        .bid(bid), .bresp(bresp), .bvalid(bvalid), .bready(bready),
        .arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize), .arburst(arburst),
        .arlock(), .arcache(), .arprot(), .arqos(), .arregion(),
        .arvalid(arvalid), .arready(arready),
        .rid(rid), .rdata(rdata), .rresp(rresp), .rlast(rlast), .rvalid(rvalid), .rready(rready)
    );

    // ---------------- slave-side wires ----------------
    wire s0_awvalid, s0_awready, s0_wvalid, s0_wready, s0_bvalid, s0_bready;
    wire s0_arvalid, s0_arready, s0_rlast, s0_rvalid, s0_rready;
    wire [ID_W-1:0] s0_bid, s0_rid;  wire [1:0] s0_bresp, s0_rresp;  wire [DATA_W-1:0] s0_rdata;
    wire s1_awvalid, s1_awready, s1_wvalid, s1_wready, s1_bvalid, s1_bready;
    wire s1_arvalid, s1_arready, s1_rlast, s1_rvalid, s1_rready;
    wire [ID_W-1:0] s1_bid, s1_rid;  wire [1:0] s1_bresp, s1_rresp;  wire [DATA_W-1:0] s1_rdata;

    axi4_slave #(.DATA_W(DATA_W), .ADDR_W(ADDR_W), .ID_W(ID_W), .MEM_BYTES(MEM_BYTES), .BASE_ADDR(0)) u_slave0 (
        .aclk(aclk), .aresetn(aresetn),
        .awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize), .awburst(awburst),
        .awvalid(s0_awvalid), .awready(s0_awready),
        .wdata(wdata), .wstrb(wstrb), .wlast(wlast), .wvalid(s0_wvalid), .wready(s0_wready),
        .bid(s0_bid), .bresp(s0_bresp), .bvalid(s0_bvalid), .bready(s0_bready),
        .arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize), .arburst(arburst),
        .arvalid(s0_arvalid), .arready(s0_arready),
        .rid(s0_rid), .rdata(s0_rdata), .rresp(s0_rresp), .rlast(s0_rlast),
        .rvalid(s0_rvalid), .rready(s0_rready)
    );

    axi4_slave #(.DATA_W(DATA_W), .ADDR_W(ADDR_W), .ID_W(ID_W), .MEM_BYTES(MEM_BYTES), .BASE_ADDR(128)) u_slave1 (
        .aclk(aclk), .aresetn(aresetn),
        .awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize), .awburst(awburst),
        .awvalid(s1_awvalid), .awready(s1_awready),
        .wdata(wdata), .wstrb(wstrb), .wlast(wlast), .wvalid(s1_wvalid), .wready(s1_wready),
        .bid(s1_bid), .bresp(s1_bresp), .bvalid(s1_bvalid), .bready(s1_bready),
        .arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize), .arburst(arburst),
        .arvalid(s1_arvalid), .arready(s1_arready),
        .rid(s1_rid), .rdata(s1_rdata), .rresp(s1_rresp), .rlast(s1_rlast),
        .rvalid(s1_rvalid), .rready(s1_rready)
    );

    // ---------------- write routing ----------------
    // select is taken at the AW handshake and held until the B handshake
    wire aw_sel = awaddr[7];
    reg  w_active, w_sel;
    always @(posedge aclk) begin
        if (!aresetn) begin
            w_active <= 1'b0;
            w_sel    <= 1'b0;
        end else if (awvalid & awready) begin
            w_active <= 1'b1;
            w_sel    <= aw_sel;
        end else if (bvalid & bready) begin
            w_active <= 1'b0;
        end
    end

    assign s0_awvalid = awvalid & ~aw_sel & ~w_active;
    assign s1_awvalid = awvalid &  aw_sel & ~w_active;
    assign awready    = ~w_active & (aw_sel ? s1_awready : s0_awready);

    assign s0_wvalid  = wvalid & w_active & ~w_sel;
    assign s1_wvalid  = wvalid & w_active &  w_sel;
    assign wready     = w_active & (w_sel ? s1_wready : s0_wready);

    assign bid        = w_sel ? s1_bid   : s0_bid;
    assign bresp      = w_sel ? s1_bresp : s0_bresp;
    assign bvalid     = w_active & (w_sel ? s1_bvalid : s0_bvalid);
    assign s0_bready  = bready & w_active & ~w_sel;
    assign s1_bready  = bready & w_active &  w_sel;

    // ---------------- read routing ----------------
    wire ar_sel = araddr[7];
    reg  r_active, r_sel;
    always @(posedge aclk) begin
        if (!aresetn) begin
            r_active <= 1'b0;
            r_sel    <= 1'b0;
        end else if (arvalid & arready) begin
            r_active <= 1'b1;
            r_sel    <= ar_sel;
        end else if (rvalid & rready & rlast) begin
            r_active <= 1'b0;
        end
    end

    assign s0_arvalid = arvalid & ~ar_sel & ~r_active;
    assign s1_arvalid = arvalid &  ar_sel & ~r_active;
    assign arready    = ~r_active & (ar_sel ? s1_arready : s0_arready);

    assign rid        = r_sel ? s1_rid   : s0_rid;
    assign rdata      = r_sel ? s1_rdata : s0_rdata;
    assign rresp      = r_sel ? s1_rresp : s0_rresp;
    assign rlast      = r_sel ? s1_rlast : s0_rlast;
    assign rvalid     = r_active & (r_sel ? s1_rvalid : s0_rvalid);
    assign s0_rready  = rready & r_active & ~r_sel;
    assign s1_rready  = rready & r_active &  r_sel;
endmodule


// ============================================================
// FILE: beat_counter.v
// ============================================================
// Beat counter: counts accepted beats of a burst and flags the last one.
module beat_counter (
    input  wire       clk,
    input  wire       aresetn,
    input  wire       clear,     // synchronous clear (start of a new burst)
    input  wire       inc,       // one beat was transferred
    input  wire [7:0] len,       // beats - 1
    output reg  [7:0] count,
    output wire       last       // count == len
);
    assign last = (count == len);

    always @(posedge clk) begin
        if (!aresetn || clear) count <= 8'd0;
        else if (inc)          count <= count + 8'd1;
    end
endmodule


// ============================================================
// FILE: burst_addr_gen.v
// ============================================================
// Burst address generator (combinational, no clock).
// Given the burst start address, LEN, SIZE, BURST type and the beat number
// (0, 1, 2, ...), it returns the address of that beat.
//   FIXED : always the start address
//   INCR  : aligned start + beat * bytes_per_beat
//   WRAP  : like INCR, but wraps inside a block of (LEN+1)*bytes_per_beat bytes
module burst_addr_gen #(
    parameter ADDR_W = 32
)(
    input  wire [ADDR_W-1:0] start_addr,
    input  wire [7:0]        len,        // beats - 1
    input  wire [2:0]        size,       // bytes per beat = 2^size
    input  wire [1:0]        burst,      // 0 FIXED, 1 INCR, 2 WRAP
    input  wire [7:0]        beat,       // beat number, 0 = first
    output wire [ADDR_W-1:0] addr
);
    localparam FIXED = 2'b00, WRAP = 2'b10;

    wire [ADDR_W-1:0] aligned = (start_addr >> size) << size;

    wire [15:0]       offset16 = {8'd0, beat} << size;           // beat * bytes
    wire [ADDR_W-1:0] sum      = aligned + offset16[ADDR_W-1:0];

    wire [15:0]       wbytes16 = ({8'd0, len} + 16'd1) << size;  // burst size in bytes
    wire [ADDR_W-1:0] wmask    = wbytes16[ADDR_W-1:0] - 1'b1;    // wrap mask
    wire [ADDR_W-1:0] wrapped  = (aligned & ~wmask) | (sum & wmask);

    assign addr = (burst == FIXED || beat == 8'd0) ? start_addr :
                  (burst == WRAP)                  ? wrapped    :
                                                     sum;
endmodule

