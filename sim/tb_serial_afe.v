`timescale 1ns/1ps
// tb_serial_afe.v -- x16_serial_card auto-RTS.  A sender that behaves like the
// HPS UART (stops for CTS, but only between bytes, and one byte late) streams
// 600 bytes at 115200 while the CPU takes breaks of up to 4 ms.
module tb_serial_afe;
    reg clk = 0; always #62.5 clk = ~clk;
    reg reset_n = 0, cs = 0, rwn = 1; reg [2:0] addr = 0; reg [7:0] di = 0;
    wire [7:0] do_o; reg rxd = 1; wire txd, rts, dtr;
    x16_serial_card dut (.clk(clk), .reset_n(reset_n), .turbo(2'd0), .cs(cs), .rwn(rwn), .enable(1'b1),
        .addr(addr), .di(di), .do_o(do_o), .uart_rxd(rxd), .uart_cts(1'b0), .uart_dsr(1'b0),
        .uart_ri(1'b0), .uart_txd(txd), .uart_rts(rts), .uart_dtr(dtr));

    task wr(input [2:0] a, input [7:0] d); begin
        @(posedge clk); cs <= 1; rwn <= 0; addr <= a; di <= d; @(posedge clk); cs <= 0; rwn <= 1; end endtask
    reg [7:0] q;
    task rdr(input [2:0] a); begin
        @(posedge clk); cs <= 1; rwn <= 1; addr <= a; @(negedge clk); q = do_o; @(posedge clk); cs <= 0;
        repeat (8) @(posedge clk); end endtask

    // sender: samples RTS one byte ahead, so one more byte follows a stop
    integer sent, b; reg go, go_next; reg run = 0; reg [7:0] ch;
    initial begin
        go = 0; go_next = 0; sent = 0;
        forever begin
            if (run && go && sent < 600) begin
                ch = sent[7:0] ^ 8'h35; rxd = 0; #8680;
                for (b = 0; b < 8; b = b + 1) begin rxd = ch[b]; #8680; end
                rxd = 1; #8680; sent = sent + 1;
            end else #1000;
            go = go_next; go_next = ~rts;
        end
    end

    integer got, bad, overruns, idle, seed;
    task pass(input [7:0] m, input [7:0] f, input expect_ok);
        begin
            run = 0; #200000; sent = 0; got = 0; bad = 0; overruns = 0; idle = 0;
            wr(3, 8'h83); wr(0, 8); wr(1, 0); wr(3, 8'h03); wr(2, f); wr(4, m); run = 1;
            while (idle < 3000) begin
                rdr(5); if (q[1]) overruns = overruns + 1;
                if (q[0]) begin
                    rdr(0); if (q !== (got[7:0] ^ 8'h35)) bad = bad + 1; got = got + 1; idle = 0;
                    if ({$random(seed)} % 40 == 0) #({$random(seed)} % 4000000);   // busy CPU
                end else idle = idle + 1;
            end
            $display("[SER ] MCR=%02x FCR=%02x: got %0d of 600, wrong %0d, overruns %0d: %0s", m, f, got, bad, overruns,
                     ((got == 600 && bad == 0 && overruns == 0) == expect_ok) ? "as expected" : "*** FAIL ***");
        end
    endtask
    initial begin
        seed = 1; #1000; reset_n = 1;
        pass(8'h23, 8'hC7, 1); pass(8'h23, 8'h87, 1); pass(8'h23, 8'h47, 1); pass(8'h23, 8'h07, 1);
        pass(8'h03, 8'hC7, 0);                                  // no auto-RTS: bytes are lost
        wr(4, 8'h00); #1000; $display("[SER ] RTS off: %0s", rts ? "PASS" : "*** FAIL ***");
        wr(4, 8'h02); #1000; $display("[SER ] RTS on: %0s", !rts ? "PASS" : "*** FAIL ***");
        $finish;
    end
endmodule
