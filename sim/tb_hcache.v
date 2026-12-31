`timescale 1ns/1ps
// ============================================================================
// tb_hcache.v -- ext_ram_sdram with the read cache (CACHE=1), checked against
// a plain memory model.  Bus semantics are the P65C816's / mj65c02's: the CPU
// freezes while ready=0.
//   1. speed: sequential, looped and copy traffic, wait states per read
//   2. random reads/writes over a few conflicting lines, banks and the cart
//      window, with uncached (high-plane) accesses, single-byte fills and
//      framebuffer streaming mixed in
//   3. CPU reset: the loader rewrites SDRAM, stale bytes must be gone
// Run with -gCACHE=0 for the speed of the uncached path.
// ============================================================================
module tb_hcache #(parameter integer CACHE = 1, parameter integer OPS = 200000,
                   parameter integer SEED = 1, parameter integer HALF = 625);
    reg clk  = 0; always #(HALF/10.0) clk = ~clk;       // 62.5 ns = 8 MHz, 40 = Turbo
    reg fclk = 0; initial #3.3 forever #5 fclk = ~fclk;
    reg res_n = 0, flush = 1, fill_one = 0;
    reg cs = 0, we = 0; reg [24:0] ba = 0; reg [7:0] wd = 0;
    wire [7:0] rd; wire ready;
    reg ld_wr = 0; reg [24:0] ld_addr = 0; reg [7:0] ld_data = 0; wire ld_busy;
    reg fb_go = 0; wire fb_valid, fb_done; wire [15:0] fb_word;

    ext_ram_sdram #(.CACHE(CACHE)) dut (
        .clk(clk), .sdram_clk(fclk), .reset_n(res_n),
        .flush(flush), .fill_one(fill_one),
        .cs(cs), .we(we), .byte_addr(ba), .wr_data(wd), .rd_data(rd), .ready(ready),
        .ld_wr(ld_wr), .ld_addr(ld_addr), .ld_data(ld_data), .ld_busy(ld_busy),
        .bk_rd(1'b0), .bk_addr(25'd0), .bk_rdata(), .bk_ack(),
        .wr_snoop(), .wr_snoop_addr(),
        .fb_go(fb_go), .fb_base(24'h700000), .fb_len(11'd320),
        .fb_valid(fb_valid), .fb_word(fb_word), .fb_done(fb_done),
        .blit_start(1'b0), .blit_src(20'd0), .blit_dst(20'd0), .blit_len(20'd0), .blit_done(),
        .SDRAM_A(), .SDRAM_DQ(), .SDRAM_BA(), .SDRAM_nCS(), .SDRAM_nWE(),
        .SDRAM_nRAS(), .SDRAM_nCAS(), .SDRAM_CKE(), .SDRAM_CLK(),
        .SDRAM_DQML(), .SDRAM_DQMH());

    reg [7:0] ref_m [0:33554431];
    integer waits = 0, reads = 0, maxw = 0, errors = 0, w;
    integer t0, i, j, k, op, r, seed;
    reg [7:0] got; reg [24:0] a;

    task rdc(input [24:0] ad);
        begin
            cs <= 1; we <= 0; ba <= ad; w = 0;
            @(negedge clk) #1;
            while (!ready) begin
                w = w + 1; @(negedge clk) #1;
                if (w > 2000) begin $display("[HC  ] FAIL: read stuck @%07x", ad); $finish; end
            end
            got = rd; @(posedge clk);
            waits = waits + w; reads = reads + 1; if (w > maxw) maxw = w;
            if (got !== ref_m[ad]) begin
                errors = errors + 1;
                if (errors < 10) $display("[HC  ] MISMATCH @%07x got %02x want %02x t=%0t", ad, got, ref_m[ad], $time);
            end
        end
    endtask
    task wrc(input [24:0] ad, input [7:0] d);
        begin
            cs <= 1; we <= 1; ba <= ad; wd <= d; w = 0;
            @(negedge clk) #1;
            while (!ready) begin
                w = w + 1; @(negedge clk) #1;
                if (w > 2000) begin $display("[HC  ] FAIL: write stuck @%07x", ad); $finish; end
            end
            @(posedge clk); ref_m[ad] = d;
        end
    endtask
    // cycles elsewhere: address is junk, ready only drops for a full FIFO
    task idle(input integer n);
        integer q;
        for (q = 0; q < n; q = q + 1) begin
            cs <= 0; we <= 0; ba <= $random;
            @(negedge clk) #1; while (!ready) @(negedge clk) #1;
            @(posedge clk);
        end
    endtask
    task ld(input [24:0] ad, input [7:0] d);
        begin
            while (ld_busy) @(posedge fclk);
            @(posedge fclk); ld_wr <= 1; ld_addr <= ad; ld_data <= d;
            @(posedge fclk); ld_wr <= 0; ref_m[ad] = d;
        end
    endtask
    task speed(input [8*28:1] name);
        begin
            $display("[HC  ] %0s: %0d.%02d wait states per read (max %0d)", name,
                     waits/reads, (waits*100/reads)%100, maxw);
            waits = 0; reads = 0; maxw = 0;
        end
    endtask
    function [24:0] pick(input integer x);
        // 4 banks x 4 pages that share index bits, plus a cart bank
        case (x & 7)
            6:       pick = 25'h480000 + ((x >> 3) & 255);
            7:       pick = 25'h1000000 + ((x >> 3) & 63);        // never cached
            5:       pick = 25'h080000 + ((x >> 3) & 255);        // bank 64: differs from the cart in one tag bit
            default: pick = (((x >> 3) & 3) + 2) * 8192 + ((x >> 5) & 3) * 4096 + ((x >> 7) & 127);
        endcase
    endfunction

    // background framebuffer traffic during the single-byte phases
    always @(posedge fclk) fb_go <= fill_one & ($random % 500 == 0);

    initial begin
        for (i = 0; i < 33554432; i = i + 1) ref_m[i] = 8'hDD;
        seed = SEED;
        repeat (4) @(posedge clk); res_n = 1;
        repeat (60) @(posedge clk);
        for (i = 0; i < 1024; i = i + 1) ld(25'h4000 + i, i[7:0] ^ i[9:8] ^ 8'h5A);
        @(posedge clk); flush = 0; idle(600);

        for (i = 0; i < 1024; i = i + 1) rdc(25'h4000 + i);            speed("straight code, first pass");
        for (i = 0; i < 1024; i = i + 1) rdc(25'h4000 + i);            speed("same code again");
        for (j = 0; j < 20; j = j + 1) for (i = 0; i < 40; i = i + 1)
            rdc(25'h4123 + i);                                         speed("40-byte loop");
        for (i = 0; i < 512; i = i + 1) begin idle(4); rdc(25'h4000 + i); idle(3); wrc(25'h6000 + i, got); end
                                                                       speed("copy bank to bank");
        for (i = 0; i < 1000; i = i + 1) begin idle(4); rdc(25'h8000 + ({$random(seed)} % 1000000)); end
                                                                       speed("random data");

        for (op = 0; op < OPS; op = op + 1) begin
            r = {$random(seed)} >> 1;
            if (op % 5000 == 4999) fill_one = ~fill_one;
            if (r[3:0] < 3)       wrc(pick(r >> 4), $random);
            else if (r[3:0] == 3) begin                                // read-modify-write
                a = pick(r >> 4); rdc(a); wrc(a, got + 8'd1); rdc(a); end
            else if (r[3:0] == 4) begin                                // write next to a fresh fill
                a = pick(r >> 4); rdc(a); wrc(a ^ (r >> 20 & 7), $random); rdc(a ^ (r >> 20 & 7)); end
            else if (r[3:0] == 5) for (k = 0; k < 6; k = k + 1) wrc(pick(r >> 4) ^ k, $random);
            else if (r[3:0] < 8)  idle(r[6:4]);
            else                  rdc(pick(r >> 4));
            if (op % 20000 == 19999) begin                             // CPU reset + loader
                cs <= 0; we <= 0; @(posedge clk); flush <= 1; repeat (40) @(posedge clk);
                for (k = 0; k < 256; k = k + 1) ld(25'h480000 + k, $random);
                for (k = 0; k < 128; k = k + 1) ld(25'h4000 + k, $random);
                repeat (10) @(posedge clk); flush <= 0;
                if (op % 40000 == 19999) idle(600);                    // else: read during the sweep
            end
        end
        fill_one = 0; idle(200);
        for (i = 0; i < 4096; i = i + 1) rdc(pick(i));                  // final readback
        $display("[HC  ] random ops=%0d errors=%0d", OPS, errors);
        if (errors == 0) $display("[HC  ] *** HCACHE: ALL PASS ***");
        else             $display("[HC  ] *** HCACHE: FAIL ***");
        $finish;
    end
endmodule
