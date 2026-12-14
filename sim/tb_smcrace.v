`timescale 1ns/1ps
// ============================================================================
// tb_smcrace.v -- SMC read/pop race (2026-12-13).
//
// The KERNAL polls the SMC over bit-banged I2C.  smc_x16 picks the byte to
// send when the read starts and pops the FIFO when the master ACKs/NACKs it.
// A key (or mouse packet) arriving between those two moments must NOT be
// popped: the master was sent $00, so the event has to wait for the next
// read.  Before the fix it was popped and lost -- the dropped keystrokes
// seen when typing into the core.
//
// An I2C master here drives the bus like the KERNAL (a full STOP between
// the command write and the read) and injects events on the smc's host
// byte stream in the middle of a data byte.
// ============================================================================
module tb_smcrace;
    integer errors = 0;

    reg clk = 0; always #62.5 clk = ~clk;          // 8 MHz cpu_clk
    reg reset_n = 0;

    reg  m_sda = 1, m_scl = 1;                      // master drives (1 = released)
    wire s_sda_low;
    wire sda_bus = m_sda & ~s_sda_low;

    reg  [7:0] ub = 0;
    reg        ubv = 0;
    wire [4:0] kcount;

    smc_x16 u_smc (
        .clk            (clk),
        .reset_n        (reset_n),
        .sda_bus        (sda_bus),
        .scl_bus        (m_scl),
        .sda_drive_low  (s_sda_low),
        .uart_byte      (ub),
        .uart_byte_valid(ubv),
        .power_off_req  (), .reset_req(), .nmi_req(), .act_led_r(),
        .dbg_kbd_count  (kcount),
        .dbg_saw_start(), .dbg_saw_addr_match(), .dbg_saw_byte(),
        .dbg_saw_repeat(), .dbg_saw_stop(), .dbg_saw_tx(),
        .dbg_last_cmd(), .dbg_last_addr_byte(),
        .dbg_kbd_pop(), .dbg_tx_byte()
    );

    localparam integer H = 20;                      // half bit, in clocks
    task hold; repeat (H) @(posedge clk); endtask

    // one host byte (bridge-style single-cycle valid)
    task send(input [7:0] b); begin
        @(posedge clk); ub <= b; ubv <= 1;
        @(posedge clk); ubv <= 0;
    end endtask

    // what to inject during the next data byte (at its bit 3)
    reg [2:0] inj = 0;                              // 0 none, 1 key, 2 mouse
    task inject; begin
        case (inj)
            1: send(8'h1C);                         // 'A' make
            2: begin send(8'hFF); send(8'h09); send(8'h05);
                     send(8'h03); send(8'h00); end  // button 1, dx 5, dy 3
            default: ;
        endcase
        inj = 0;
    end endtask

    task i2c_start; begin
        m_sda = 1; m_scl = 1; hold;
        m_sda = 0; hold;
        m_scl = 0; hold;
    end endtask
    task i2c_stop; begin
        m_sda = 0; hold;
        m_scl = 1; hold;
        m_sda = 1; hold; hold;
    end endtask
    task wbyte(input [7:0] b, output ack); integer i; begin
        for (i = 7; i >= 0; i = i - 1) begin
            m_sda = b[i]; hold; m_scl = 1; hold; m_scl = 0;
        end
        m_sda = 1; hold; m_scl = 1; hold; ack = ~sda_bus; m_scl = 0; hold;
    end endtask
    integer inj_at = 0;                             // which byte of the read
    task rbyte(input doinj, input last, output [7:0] b); integer i; begin
        m_sda = 1;
        for (i = 7; i >= 0; i = i - 1) begin
            hold; m_scl = 1; hold; b[i] = sda_bus; m_scl = 0;
            if (i == 4 && doinj) inject;                     // mid-byte arrival
        end
        m_sda = last; hold; m_scl = 1; hold; m_scl = 0; hold; m_sda = 1;
    end endtask

    // read n bytes after "write cmd, STOP" (cmd 0 = default request $41)
    reg [7:0] rd [0:4];
    task smc_read(input [7:0] cmd, input integer n); reg a; integer k; begin
        if (cmd != 0) begin
            i2c_start; wbyte({7'h42, 1'b0}, a); wbyte(cmd, a); i2c_stop;
        end
        i2c_start; wbyte({7'h42, 1'b1}, a);
        if (!a) begin $display("[RACE] FAIL: no address ACK"); errors = errors + 1; end
        for (k = 0; k < n; k = k + 1) rbyte(k == inj_at, k == n - 1, rd[k]);
        inj_at = 0;
        i2c_stop;
    end endtask

    task check(input [7:0] got, input [7:0] exp, input [255:0] what); begin
        if (got !== exp) begin
            $display("[RACE] FAIL %0s: got %02h exp %02h", what, got, exp);
            errors = errors + 1;
        end
    end endtask

    reg [7:0] key_a;
    initial begin
        repeat (10) @(posedge clk); reset_n = 1; repeat (10) @(posedge clk);

        // reference: the keycode for 'A' through a normal read
        send(8'h1C); smc_read(8'h00, 1); key_a = rd[0];
        if (key_a == 8'h00) begin $display("[RACE] FAIL: no keycode"); errors = errors + 1; end
        check({3'b0, kcount}, 0, "FIFO after a normal read");

        // $41 (default read): key arrives while $00 is being sent
        inj = 1; smc_read(8'h00, 1);
        check(rd[0], 8'h00, "$41 racing read returns 0");
        check({3'b0, kcount}, 1, "$41 race: key still queued");
        smc_read(8'h00, 1);
        check(rd[0], key_a, "$41 next read delivers the key");
        check({3'b0, kcount}, 0, "$41 FIFO empty after");

        // $07: same race through the command form
        inj = 1; smc_read(8'h07, 1);
        check(rd[0], 8'h00, "$07 racing read returns 0");
        smc_read(8'h07, 1);
        check(rd[0], key_a, "$07 next read delivers the key");

        // $43 (keycode + mouse): key arrives during byte 0
        inj = 1; smc_read(8'h43, 5);
        check(rd[0], 8'h00, "$43 racing byte 0 is 0");
        smc_read(8'h43, 5);
        check(rd[0], key_a, "$43 next read delivers the key");

        // $21 (mouse): a packet arrives during byte 0 -> all four 0, kept
        inj = 2; smc_read(8'h21, 4);
        check(rd[0], 8'h00, "$21 racing byte 0");
        check(rd[1], 8'h00, "$21 racing byte 1");
        check(rd[3], 8'h00, "$21 racing byte 3");
        smc_read(8'h21, 4);
        check(rd[0], 8'h09, "$21 next read: status");
        check(rd[1], 8'h05, "$21 next read: dx");
        check(rd[2], 8'h03, "$21 next read: dy");
        smc_read(8'h21, 4);
        check(rd[0], 8'h00, "$21 packet popped once");

        // $43: a packet arriving during the keycode byte is there when the
        // mouse bytes start, so this read delivers it
        send(8'h1C);
        inj = 2; smc_read(8'h43, 5);
        check(rd[0], key_a, "$43 byte 0 key");
        check(rd[1], 8'h09, "$43 early packet: status");
        check(rd[2], 8'h05, "$43 early packet: dx");
        smc_read(8'h43, 5);
        check(rd[1], 8'h00, "$43 early packet popped once");

        // $43: a packet arriving during mouse byte 0 waits for the next read
        inj = 2; inj_at = 1; smc_read(8'h43, 5);
        check(rd[1], 8'h00, "$43 racing mouse byte 0");
        check(rd[2], 8'h00, "$43 racing mouse byte 1");
        smc_read(8'h43, 5);
        check(rd[1], 8'h09, "$43 next read: status");
        check(rd[2], 8'h05, "$43 next read: dx");

        // $21: a packet arriving during byte 2 of an empty read waits
        inj = 2; inj_at = 2; smc_read(8'h21, 4);
        check(rd[3], 8'h00, "$21 late packet: byte 3");
        smc_read(8'h21, 4);
        check(rd[0], 8'h09, "$21 late packet delivered next");

        if (errors == 0) $display("[RACE] ALL TESTS PASS");
        else             $display("[RACE] %0d ERRORS", errors);
        $finish;
    end

    initial begin
        #50_000_000;
        $display("[RACE] TIMEOUT");
        $finish;
    end
endmodule
