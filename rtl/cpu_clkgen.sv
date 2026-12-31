//============================================================================
// cpu_clkgen.sv -- cpu_clk from the 100 MHz clock: 8 MHz, or 12.5 MHz Turbo.
//
// cpu_clk is a register, so it never glitches and the speed can change at any
// time.  8 MHz is 12.5 clocks: cycles alternate between 12 and 13 (8.000 MHz
// on average).  12.5 MHz is 8 clocks.  x16.sdc constrains cpu_clk at 12.5 MHz.
//
// `tick8` is an enable on cpu_clk that is high 8,000,000 times a second at
// either speed (always at 8 MHz, 16 cycles in 25 at 12.5 MHz).  Everything
// that keeps time (VIA timers, RTC, key repeat) counts it.
//
// `turbo` is for logic whose cycle counts depend on the speed.  It is set
// 8 cycles before the first fast one, so that waits counted in slow cycles have
// run out by then, and it is still set in the last fast one.
//============================================================================
module cpu_clkgen (
    input  wire clk100,
    input  wire turbo_req,      // clk100 domain, quasi-static (OSD)
    output reg  cpu_clk,
    output reg  turbo,          // cpu_clk domain
    output reg  tick8           // cpu_clk domain
);
    reg [3:0] cnt     = 4'd0;
    reg       odd     = 1'b0;
    reg       fast    = 1'b0;
    reg       turbo_m = 1'b0;
    reg [7:0] lead    = 8'd0;    // `turbo`, 8 cycles later
    reg [1:0] turbo_b = 2'b00;   // lead's end, back in clk100
    reg       want    = 1'b0;    // turbo_req | fast, registered: no glitch into turbo_m
    reg [4:0] acc     = 5'd0;
    initial begin cpu_clk = 1'b0; turbo = 1'b0; tick8 = 1'b1; end

    wire [3:0] last = fast ? 4'd7 : odd ? 4'd12 : 4'd11;
    wire [3:0] half = fast ? 4'd3 : 4'd5;

    always @(posedge clk100) begin
        turbo_b <= {turbo_b[0], lead[7]};
        want    <= turbo_req | fast;
        if (cnt == last) begin
            cnt     <= 4'd0;
            cpu_clk <= 1'b1;
            odd     <= ~odd;
            fast    <= turbo_req & turbo_b[1];
        end else begin
            cnt <= cnt + 4'd1;
            if (cnt == half) cpu_clk <= 1'b0;
        end
    end

    // 16/25 of the cycles at 12.5 MHz
    wire [5:0] acc_n = {1'b0, acc} + 6'd16;
    always @(posedge cpu_clk) begin
        turbo_m <= want;
        turbo   <= turbo_m;
        lead    <= turbo ? {lead[6:0], 1'b1} : 8'd0;
        if (!turbo) begin
            tick8 <= 1'b1;
            acc   <= 5'd0;
        end else begin
            tick8 <= (acc_n >= 6'd25);
            acc   <= (acc_n >= 6'd25) ? acc_n - 6'd25 : acc_n[4:0];
        end
    end
endmodule
