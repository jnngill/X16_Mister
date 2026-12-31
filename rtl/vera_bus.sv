//============================================================================
// vera_bus.sv -- CPU side of the VERA registers ($9F20-$9F3F).
//
// Every committed CPU access becomes one event {read, register, data} in a
// 4-entry queue and is replayed in order in VERA's clock as a do_read or
// do_write pulse.  Accesses on consecutive clocks (16-bit stores on the
// 65C816) stay separate, as on the real bus.
//
// READS cost no wait state unless VERA is still working on an earlier access:
// the value was prefetched, so it is there as soon as the address is.  After
// each event the reads wait for `settle` cycles, long enough for the slowest
// chain (queue, address update, VRAM fetch): 9 VERA clocks = 360 ns at most.
//
// VERA FX's helpers (FX_CTRL addr1 mode not 0) take longer: affine mode looks
// up a tile before it can fetch the pixel, 14 clocks = 560 ns.  In those modes
// reads wait for that, and a write waits until the fetches before it are done.
//
// Registers that change on their own (interrupt status, raster line, audio
// FIFO flags, field) are sampled into a register first: one wait state, and
// no half-changed value reaches the CPU.
//
// `ready` depends on the address, rwn and registers only, never on the CPU's
// rdy: the same rule as every other wait source in x16.sv.
//============================================================================
module vera_bus (
    // ---- cpu_clk ----
    input  wire       clk,
    input  wire       reset_n,
    input  wire [1:0] turbo,        // cycles of 0: 120 ns or longer, 1: 80 ns, 2: 60 ns
    input  wire       cs,
    input  wire       rwn,
    input  wire       commit,       // this cycle completes at the next edge
    input  wire [4:0] a,
    input  wire [7:0] di,
    output wire [7:0] do_o,
    output wire       ready,

    // ---- VERA ----
    input  wire       pix_clk,
    output reg        ev_rd,
    output reg        ev_wr,
    output reg  [4:0] ev_a,
    output reg  [7:0] ev_d,
    input  wire [7:0] rddata        // register `a`, straight from VERA's mux
);
    // ---------------------------------------------------------- cpu side ----
    reg [13:0] q [0:3];             // {read, a, d}: stable while its event crosses
    reg  [3:0] q_tgl;               // one toggle per entry
    reg  [1:0] wp;
    reg  [3:0] settle;
    // shadow of DCSEL and FX_CTRL's addr1 mode.  Not reset: VERA is not either.
    reg  [5:0] dcsel = 6'd0;
    reg        fx    = 1'b0;
    reg        vol_ok;
    reg  [7:0] vol_q;

    wire push = cs & commit;
    wire rd   = cs & rwn;
    wire vol  = (a == 5'h06) | (a == 5'h07) | (a == 5'h08) | (a == 5'h09) | (a == 5'h1B);
    // (the write that selects a mode can itself start the slow chain)
    wire fx_w = push & ~rwn & a == 5'h09 & dcsel == 6'd2;
    wire fx_n = fx_w ? (di[1:0] != 2'd0) : fx;
    wire idle = (settle == 4'd0);
    wire wr_ok = ~fx | (settle <= (turbo != 2'd0 ? 4'd2 : 4'd1));
    wire [3:0] t_norm = turbo[1] ? 4'd5 : turbo[0] ? 4'd4 : 4'd2;   // 360 ns
    wire [3:0] t_fx   = turbo[1] ? 4'd9 : turbo[0] ? 4'd7 : 4'd4;   // 560 ns

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            q_tgl <= 4'd0; wp <= 2'd0; settle <= 4'd0; vol_ok <= 1'b0;
        end else begin
            if (push) begin
                q_tgl[wp] <= ~q_tgl[wp];
                wp        <= wp + 2'd1;
                settle    <= (fx | fx_n) ? t_fx : t_norm;
            end else if (!idle) settle <= settle - 4'd1;
            vol_ok <= rd & vol & idle & ~vol_ok;
        end
    end
    always @(posedge clk) begin
        if (push) q[wp] <= {rwn, a, di};
        vol_q <= rddata;
        if (push & ~rwn & a == 5'h05) dcsel <= di[6:1];
        fx <= fx_n;
    end

    assign ready = ~cs | (rwn ? (idle & (~vol | vol_ok)) : wr_ok);
    assign do_o  = vol ? vol_q : rddata;

    // --------------------------------------------------------- VERA side ----
    // At most two events arrive back to back, and they leave 3 clocks apart,
    // which is as close as VERA's own strobe synchronizer ever let them get.
    reg [1:0] rst_s = 2'b00;
    always @(posedge pix_clk or negedge reset_n)
        if (!reset_n) rst_s <= 2'b00;
        else          rst_s <= {rst_s[0], 1'b1};

    reg [3:0] t1, t2, seen;
    reg [1:0] rp, gap;
    wire      go = (t2[rp] != seen[rp]) & (gap == 2'd0);
    always @(posedge pix_clk or negedge rst_s[1]) begin
        if (!rst_s[1]) begin
            t1 <= 4'd0; t2 <= 4'd0; seen <= 4'd0; rp <= 2'd0; gap <= 2'd0;
            ev_rd <= 1'b0; ev_wr <= 1'b0; ev_a <= 5'd0; ev_d <= 8'd0;
        end else begin
            t1 <= q_tgl; t2 <= t1;
            ev_rd <= go &  q[rp][13];
            ev_wr <= go & ~q[rp][13];
            if (gap != 2'd0) gap <= gap - 2'd1;
            if (go) begin
                {ev_a, ev_d} <= q[rp][12:0];
                seen[rp] <= t2[rp];
                rp  <= rp + 2'd1;
                gap <= 2'd2;
            end
        end
    end
endmodule
