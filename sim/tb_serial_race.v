`timescale 1ns/1ps
// tb_serial_race.v -- x16_serial_card: the CPU reads the receive FIFO (and
// writes the transmit FIFO) in the very clock in which the line adds (takes)
// a byte.  Every phase is tried; the byte counts must stay right.
module tb_serial_race #(parameter integer TURBO = 0);
    localparam integer B = TURBO == 2 ? 145 : TURBO ? 108 : 69;          // clocks per bit at 115200
    reg clk = 0; always #(TURBO == 2 ? 30.0 : TURBO ? 40.0 : 62.5) clk = ~clk;
    reg reset_n = 0, cs = 0, rwn = 1; reg [2:0] addr = 0; reg [7:0] di = 0;
    wire [7:0] do_o; reg rxd = 1; wire txd, rts, dtr;
    x16_serial_card dut (.clk(clk), .reset_n(reset_n), .turbo(TURBO[1:0]), .cs(cs), .rwn(rwn), .enable(1'b1),
        .addr(addr), .di(di), .do_o(do_o), .uart_rxd(rxd), .uart_cts(1'b0), .uart_dsr(1'b0),
        .uart_ri(1'b0), .uart_txd(txd), .uart_rts(rts), .uart_dtr(dtr));
    task wr(input [2:0] a, input [7:0] d); begin
        @(posedge clk); cs <= 1; rwn <= 0; addr <= a; di <= d; @(posedge clk); cs <= 0; rwn <= 1; end endtask
    reg [7:0] q;
    task rdr(input [2:0] a); begin
        @(posedge clk); cs <= 1; rwn <= 1; addr <= a; @(negedge clk); q = do_o; @(posedge clk); cs <= 0; @(posedge clk); end endtask
    integer b;
    task send(input [7:0] c); begin
        @(posedge clk); rxd = 0; repeat (B) @(posedge clk);
        for (b = 0; b < 8; b = b + 1) begin rxd = c[b]; repeat (B) @(posedge clk); end
        rxd = 1; repeat (B) @(posedge clk); end endtask
    integer dv, k2, b2, g, to; real hb, t0, t1, err; reg [7:0] c2;
    integer ph, bad_rx = 0, bad_tx = 0, n, txn, k; reg [7:0] rb;
    // what comes out of the transmitter
    reg [7:0] tq[0:15];
    initial forever begin
        @(negedge txd); #(8750*1.5); for (k = 0; k < 8; k = k + 1) begin rb[k] = txd; #8750; end
        tq[txn[3:0]] = rb; txn = txn + 1;
    end
    initial begin
        txn = 0; #1000; reset_n = 1; #1000;
        wr(3, 8'h83); wr(0, 8); wr(1, 0); wr(3, 8'h03); wr(4, 8'h03);
        for (ph = 0; ph < B + 21; ph = ph + 1) begin
            wr(2, 8'h07); send(8'h11); send(8'h22);
            fork
                send(8'h33);
                begin repeat (B*9 + ph) @(posedge clk); rdr(0); if (q !== 8'h11) bad_rx = bad_rx + 1; end
            join
            n = 0; rdr(5);
            while (q[0] && n < 20) begin
                rdr(0); if (q !== (n == 0 ? 8'h22 : 8'h33)) bad_rx = bad_rx + 1;
                n = n + 1; rdr(5);
            end
            if (n != 2) bad_rx = bad_rx + 1;
        end
        $display("[RACE] receive, all phases: %0d wrong: %0s", bad_rx, bad_rx ? "*** FAIL ***" : "PASS");
        for (ph = 0; ph < B + 21; ph = ph + 1) begin
            wr(2, 8'h07); #200000; txn = 0;
            wr(0, 8'hA1); wr(0, 8'hB2); repeat (B*10 - 20 + ph) @(posedge clk); wr(0, 8'hC3);
            #400000;
            if (txn != 3 || tq[0] !== 8'hA1 || tq[1] !== 8'hB2 || tq[2] !== 8'hC3) bad_tx = bad_tx + 1;
        end
        $display("[RACE] transmit, all phases: %0d wrong: %0s", bad_tx, bad_tx ? "*** FAIL ***" : "PASS");
        for (n = 0; n < 5; n = n + 1) begin
            // divisor, and the HPS UART's bit time (100 MHz / 16 / whole number)
            case (n) 0: begin dv = 16; hb = 17440; end 1: begin dv = 8; hb = 8640; end 2: begin dv = 4; hb = 4320; end
                     3: begin dv = 2; hb = 2240; end default: begin dv = 1; hb = 1120; end endcase
            wr(3, 8'h83); wr(0, dv); wr(1, 0); wr(3, 8'h03); wr(2, 8'h07); #50000; bad_rx = 0; bad_tx = 0;
            fork
                for (k2 = 0; k2 < 200; k2 = k2 + 1) begin
                    c2 = k2 * 8'd37 + 8'd5; rxd = 0; #hb;
                    for (b2 = 0; b2 < 8; b2 = b2 + 1) begin rxd = c2[b2]; #hb; end
                    rxd = 1; #hb; end
                for (g = 0; g < 200; g = g + 1) begin
                    rdr(5); to = 0; while (!q[0] && to < 5000) begin rdr(5); to = to + 1; end
                    rdr(0); if (q !== ((g * 8'd37 + 8'd5) & 8'hFF)) bad_rx = bad_rx + 1; end
            join
            wr(0, 8'h55); @(negedge txd); t0 = $realtime; repeat (4) @(negedge txd); t1 = $realtime;   // 8 bits
            err = ((t1 - t0) / 8.0) / (1.0e9 / (921600.0 / dv)) * 100.0 - 100.0;
            $display("[RATE] %0d baud: %0d of 200 received wrong, sends %0.2f%% off: %0s", 921600 / dv, bad_rx, err,
                     (bad_rx == 0 && err < 1.0 && err > -1.0) ? "PASS" : "*** FAIL ***");
            #400000;
        end
        $finish;
    end
endmodule
