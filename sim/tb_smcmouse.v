`timescale 1ns/1ps
// ============================================================================
// tb_smcmouse.v -- no lost mouse input in smc_x16 (2026-12-30).
//
// The KERNAL reads one mouse packet per frame; MiSTer Main sends movement
// slightly faster than that, and button changes at once.  Every pixel of
// movement and every press/release must reach the KERNAL, in order, however
// the packets fall against the reads.  Directed cases, then random traffic
// checked against the totals sent.
// ============================================================================
module tb_smcmouse;
    integer errors = 0;
    reg clk = 0; always #62.5 clk = ~clk;          // 8 MHz cpu_clk
    reg reset_n = 0;
    reg  m_sda = 1, m_scl = 1;
    wire s_sda_low;
    wire sda_bus = m_sda & ~s_sda_low;
    reg  [7:0] ub = 0;
    reg        ubv = 0;

    smc_x16 u_smc (
        .clk(clk), .reset_n(reset_n), .sda_bus(sda_bus), .scl_bus(m_scl),
        .sda_drive_low(s_sda_low), .uart_byte(ub), .uart_byte_valid(ubv),
        .power_off_req(), .reset_req(), .nmi_req(), .act_led_r(),
        .dbg_kbd_count(), .dbg_saw_start(), .dbg_saw_addr_match(), .dbg_saw_byte(),
        .dbg_saw_repeat(), .dbg_saw_stop(), .dbg_saw_tx(),
        .dbg_last_cmd(), .dbg_last_addr_byte(), .dbg_kbd_pop(), .dbg_tx_byte()
    );

    localparam integer H = 20;
    task hold; repeat (H) @(posedge clk); endtask
    task send(input [7:0] b); begin
        @(posedge clk); ub <= b; ubv <= 1;
        @(posedge clk); ubv <= 0;
    end endtask

    // ---- what was sent -----------------------------------------------------
    integer sx = 0, sy = 0, sw = 0, sedges = 0;
    reg [2:0] sbtn = 0;
    task mouse(input [2:0] btn, input integer dx, input integer dy, input integer dw);
        reg [8:0] x, y;
    begin
        x = dx; y = dy;
        send(8'hFF); send({2'b00, y[8], x[8], 1'b1, btn});
        send(x[7:0]); send(y[7:0]); send({4'h0, dw[3:0]});
        sx = sx + dx; sy = sy + dy; sw = sw + dw;
        if (btn != sbtn) sedges = sedges + 1;
        sbtn = btn;
    end endtask

    // ---- I2C master, like the KERNAL ---------------------------------------
    task i2c_start; begin m_sda=1; m_scl=1; hold; m_sda=0; hold; m_scl=0; hold; end endtask
    task i2c_stop;  begin m_sda=0; hold; m_scl=1; hold; m_sda=1; hold; hold; end endtask
    task wbyte(input [7:0] b); integer i; begin
        for (i = 7; i >= 0; i = i - 1) begin m_sda = b[i]; hold; m_scl = 1; hold; m_scl = 0; end
        m_sda = 1; hold; m_scl = 1; hold; m_scl = 0; hold;
    end endtask
    task rbyte(input last, output [7:0] b); integer i; begin
        m_sda = 1;
        for (i = 7; i >= 0; i = i - 1) begin hold; m_scl = 1; hold; b[i] = sda_bus; m_scl = 0; end
        m_sda = last; hold; m_scl = 1; hold; m_scl = 0; hold; m_sda = 1;
    end endtask
    task set_default(input [7:0] c); begin
        i2c_start; wbyte(8'h84); wbyte(8'h40); wbyte(c); i2c_stop;
    end endtask

    // ---- one KERNAL poll (ps2data_fetch, 4-byte mouse), and what it got ----
    integer gx = 0, gy = 0, gw = 0, gedges = 0;
    reg [2:0] gbtn = 0;
    reg       got;                                  // a mouse packet was read
    reg [7:0] key, p0, p1, p2, p3;
    task poll; begin
        i2c_start; wbyte(8'h85);
        rbyte(0, key); rbyte(0, p0);
        got = (p0 != 0);
        if (!got) rbyte(1, p1);
        else begin
            rbyte(0, p1); rbyte(0, p2); rbyte(1, p3);
            gx = gx + $signed({p0[4], p1});
            gy = gy + $signed({p0[5], p2});
            gw = gw + $signed(p3[3:0]);
            if (p0[2:0] != gbtn) gedges = gedges + 1;
            gbtn = p0[2:0];
        end
        i2c_stop;
    end endtask
    task drain; integer n; begin
        got = 1;
        for (n = 0; n < 40 && got; n = n + 1) poll;
        if (got) begin $display("[MQ] FAIL: queue never empties"); errors = errors + 1; end
    end endtask
    task check(input integer g, input integer e, input [319:0] what); begin
        if (g !== e) begin
            $display("[MQ] FAIL %0s: got %0d exp %0d", what, g, e); errors = errors + 1;
        end
    end endtask
    task totals(input [319:0] what); begin
        drain;
        check(gx, sx, {what, " x"}); check(gy, sy, {what, " y"});
        check(gw, sw, {what, " wheel"}); check(gbtn, sbtn, {what, " buttons"});
        gx = sx; gy = sy; gw = sw; gbtn = sbtn; gedges = sedges;  // resync
    end endtask

    integer i, k, seed, clocks;
    reg [2:0] b;
    reg       sending = 1;
    initial begin
        repeat (10) @(posedge clk); reset_n = 1; repeat (10) @(posedge clk);

        // movement made while the mouse is off must not appear at MOUSE ON
        mouse(1, 50, 50, 0); mouse(0, 50, 50, 0);
        set_default(8'h43); poll;
        check(got, 0, "stale input after mouse on");
        sx = 0; sy = 0; sedges = 0;
        // ...but setting it again must not throw anything away
        mouse(0, 3, 4, 0); set_default(8'h43); totals("re-enable");

        // two packets between reads: summed, in one read
        mouse(0, 10, -7, 1); mouse(0, 5, -3, 1); poll;
        check($signed({p0[4],p1}), 15, "sum dx"); check($signed({p0[5],p2}), -10, "sum dy");
        totals("sum");

        // a click with no read in between: press, then release
        mouse(1, 2, 0, 0); mouse(0, 0, 0, 0);
        poll; check(p0[2:0], 1, "press first"); poll; check(p0[2:0], 0, "then release");
        check(gedges, sedges, "click edges"); totals("click");

        // more than one packet can hold, both ways, and the wheel
        for (i = 0; i < 5; i = i + 1) mouse(0,  200, -250,  5);
        totals("large +x");
        for (i = 0; i < 5; i = i + 1) mouse(0, -255,  255, -8);
        totals("large -x");

        // a packet landing anywhere within a read (every 37 clocks of it)
        for (i = 0; i < 60; i = i + 1) begin
            mouse(i[0], 7, -9, 0);
            fork
                poll;
                begin repeat (i * 37) @(posedge clk); mouse(i[1], -300 / 3 + i, i, 0); end
            join
        end
        drain; check(gedges, sedges, "mid-read edges"); totals("mid-read");

        // more button changes than the queue holds: movement still complete
        // and the final button state right
        for (i = 0; i < 20; i = i + 1) mouse(~i[0], 3, 1, 0);
        totals("queue full");

        // reads through command $21, one byte sequence per command
        mouse(0, 100, -100, 0); mouse(2, 1, 1, 0);
        for (i = 0; i < 2; i = i + 1) begin
            i2c_start; wbyte(8'h84); wbyte(8'h21); i2c_stop;
            i2c_start; wbyte(8'h85); rbyte(0,p0); rbyte(0,p1); rbyte(0,p2); rbyte(1,p3); i2c_stop;
            gx = gx + $signed({p0[4],p1}); gy = gy + $signed({p0[5],p2}); gbtn = p0[2:0];
        end
        totals("$21");
        mouse(0, 0, 0, 0); totals("$21 release");

        // random traffic: 1500 packets against free-running reads, with
        // keys mixed in and the poll sometimes held off
        seed = 32'h1630; b = 0;
        fork
            begin for (k = 0; k < 1500; k = k + 1) begin
                clocks = 200 + ($random(seed) & 16'h3FFF);
                repeat (clocks) @(posedge clk);
                if (($random(seed) & 7) == 0) b = b ^ 3'b001;
                if (($random(seed) & 31) == 0) b = b ^ 3'b010;
                mouse(b, ($random(seed) % 60), ($random(seed) % 60), ($random(seed) % 3));
                if (($random(seed) & 7) == 0) begin send(8'h1C); send(8'hF0); send(8'h1C); end
            end sending = 0; end
            for (i = 0; sending; i = i + 1) begin
                poll;
                if (i % 97 == 0) repeat (20000) @(posedge clk);
            end
        join
        drain; check(gedges, sedges, "random edges"); totals("random");

        if (errors == 0) $display("[MQ] ALL TESTS PASS");
        else             $display("[MQ] %0d ERRORS", errors);
        $finish;
    end
    initial begin #20_000_000_000.0; $display("[MQ] TIMEOUT"); $finish; end
endmodule
