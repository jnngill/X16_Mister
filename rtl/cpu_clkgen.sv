//============================================================================
// cpu_clkgen.sv -- cpu_clk from the 100 MHz clock: 8, 12.5 or 16.7 MHz.
//
// cpu_clk is a register, so it never glitches and the speed can change at any
// time.  8 MHz is 12.5 clocks: cycles alternate between 12 and 13 (8.000 MHz
// on average).  12.5 MHz is 8 clocks and 16.7 MHz is 6.  x16.sdc constrains
// cpu_clk at 16.7 MHz.
//
// `tick8` is an enable on cpu_clk that is high 8,000,000 times a second at
// any speed (always at 8 MHz, 16 cycles in 25 at 12.5 MHz, 12 at 16.7 MHz).  Everything
// that keeps time (VIA timers, RTC, key repeat) counts it.
//
// `turbo` (0 = 8, 1 = 12.5, 2 = 16.7 MHz) is for logic whose cycle counts depend
// on the speed.  A change between the two fast speeds goes through 8 MHz.  It is set
// 8 cycles before the first fast one, so that waits counted in slow cycles have
// run out by then, and it is still set in the last fast one.
//============================================================================
module cpu_clkgen (
    input  wire clk100,
    input  wire [1:0] turbo_req, // 0, 1, 2 as `turbo`; clk100 domain, quasi-static (OSD)
    output reg  cpu_clk,
    output wire [1:0] turbo,    // cpu_clk domain
    output reg  tick8           // cpu_clk domain
);
    reg [3:0] cnt     = 4'd0;
    reg       odd     = 1'b0;
    reg       fast    = 1'b0;
    reg       turbo_m = 1'b0;
    reg       on      = 1'b0;    // turbo != 0
    reg [1:0] sel     = 2'd0;    // which fast speed: only changes long after `on` went off
    reg [7:0] quiet   = 8'd0;
    reg [7:0] lead    = 8'd0;    // `turbo`, 8 cycles later
    reg [1:0] turbo_b = 2'b00;   // lead's end, back in clk100
    reg       want    = 1'b0;    // go | fast, registered: no glitch into turbo_m
    reg [4:0] acc     = 5'd0;
    initial begin cpu_clk = 1'b0; tick8 = 1'b1; end

    assign     turbo = on ? sel : 2'd0;
    wire       go   = (turbo_req != 2'd0) & (turbo_req == sel);
    wire [3:0] last = fast ? (sel[1] ? 4'd5 : 4'd7) : odd ? 4'd12 : 4'd11;
    wire [3:0] half = fast ? (sel[1] ? 4'd2 : 4'd3) : 4'd5;

    always @(posedge clk100) begin
        turbo_b <= {turbo_b[0], lead[7]};
        want    <= go | fast;
        quiet   <= want ? 8'd0 : (quiet == 8'hFF) ? quiet : quiet + 8'd1;
        if (quiet == 8'hFF & ~want & ~go) sel <= turbo_req;
        if (cnt == last) begin
            cnt     <= 4'd0;
            cpu_clk <= 1'b1;
            odd     <= ~odd;
            fast    <= go & turbo_b[1];
        end else begin
            cnt <= cnt + 4'd1;
            if (cnt == half) cpu_clk <= 1'b0;
        end
    end

    // 16/25 of the cycles at 12.5 MHz, 12/25 at 16.7 MHz
    wire [5:0] acc_n = {1'b0, acc} + (sel[1] ? 6'd12 : 6'd16);
    always @(posedge cpu_clk) begin
        turbo_m <= want;
        on      <= turbo_m;
        lead    <= on ? {lead[6:0], 1'b1} : 8'd0;
        if (!on) begin
            tick8 <= 1'b1;
            acc   <= 5'd0;
        end else begin
            tick8 <= (acc_n >= 6'd25);
            acc   <= (acc_n >= 6'd25) ? acc_n - 6'd25 : acc_n[4:0];
        end
    end
endmodule
