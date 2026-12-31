`timescale 1ns/1ps
// ============================================================================
// tb_verabus.v -- rtl/vera_bus.sv + rtl/cpu_clkgen.sv + the real VERA, against
// a second VERA driven slowly over the old strobe bus.
//
// Random register traffic (addresses, DATA0/1, CTRL, all the FX registers) in
// 65C816 shapes: single accesses and pairs on consecutive clocks (16-bit loads
// and stores), then at least two cycles elsewhere.  Every value read must be
// the one the slow VERA gives for the same sequence, at 8 MHz, at both Turbo speeds, and
// with the speed changing on the fly.  Also checks the clock generator.
//   vsim -gPHASE=<ns*10> -gMODE=0|1|2|3 (8 MHz, 12.5 MHz, changing, 16.7 MHz) -gSEED=n -gFX=0|1
// ============================================================================
module tb_verabus #(parameter integer PHASE = 0, parameter integer MODE = 0,
                    parameter integer SEED = 1, parameter integer OPS = 8000,
                    parameter integer FX = 1);
    reg clk100 = 0; always #5 clk100 = ~clk100;
    reg clk25  = 0; initial begin #(PHASE/10.0) forever #20 clk25 = ~clk25; end
    reg [1:0] turbo_req = (MODE == 1) ? 2'd1 : (MODE == 3) ? 2'd2 : 2'd0;
    wire clk, tick8; wire [1:0] turbo; integer chg = 0;
    always @(turbo) chg = chg + 1;
    cpu_clkgen u_ck (.clk100(clk100), .turbo_req(turbo_req), .cpu_clk(clk), .turbo(turbo), .tick8(tick8));

    reg        res_n = 0, cs = 0, rwn = 1;
    reg  [4:0] a = 0; reg [7:0] di = 0;
    wire [7:0] do_o; wire ready;
    wire ev_rd, ev_wr; wire [4:0] ev_a; wire [7:0] ev_d, rddata;
    vera_bus dut (.clk(clk), .reset_n(res_n), .turbo(turbo), .cs(cs), .rwn(rwn), .commit(ready),
        .a(a), .di(di), .do_o(do_o), .ready(ready), .pix_clk(clk25),
        .ev_rd(ev_rd), .ev_wr(ev_wr), .ev_a(ev_a), .ev_d(ev_d), .rddata(rddata));
    top #(.EVBUS(1)) vera (.clk25(clk25), .extbus_cs_n(1'b1), .extbus_rd_n(1'b1), .extbus_wr_n(1'b1),
        .extbus_a(a), .extbus_d(), .ev_rd(ev_rd), .ev_wr(ev_wr), .ev_a(ev_a), .ev_d(ev_d),
        .ev_rddata(rddata), .extbus_irq_n(), .spi_miso(1'b1));

    reg        scs = 1, srd = 1, swr = 1; reg [4:0] sa = 0; reg [7:0] sd = 0; reg drv = 0;
    wire [7:0] sbus = drv ? sd : 8'hZZ;
    top slow (.clk25(clk25), .extbus_cs_n(scs), .extbus_rd_n(srd), .extbus_wr_n(swr),
        .extbus_a(sa), .extbus_d(sbus), .ev_rd(1'b0), .ev_wr(1'b0), .ev_a(5'd0), .ev_d(8'd0),
        .ev_rddata(), .extbus_irq_n(), .spi_miso(1'b1));

    // the sequence: {pair with next, gap[3:0], read, a, d}
    reg [18:0] seq [0:OPS-1]; reg [7:0] got [0:OPS-1];
    integer i, n, seed, r, errors = 0, waits = 0, reads = 0, vw = 0, vr = 0, dw = 0, dr = 0;
    reg [31:0] v; reg [4:0] ra; reg [7:0] rdt; reg rdf;
    task mk(input pr, input [3:0] gp, input rf, input [4:0] ad, input [7:0] dt);
        begin if (n < OPS) begin seq[n] = {pr, gp, rf, ad, dt}; n = n + 1; end end
    endtask

    // ticks and cycle lengths
    integer ticks = 0; real t_last = 0, t_min = 1e9;
    always @(posedge clk) begin
        if (tick8) ticks = ticks + 1;
        if (t_last > 0 && $realtime - t_last < t_min) t_min = $realtime - t_last;
        t_last = $realtime;
    end
    real t0; integer k0;

    always @(posedge clk) if (MODE == 2 && res_n && ({$random} % 97 == 0)) turbo_req <= {$random} % 3;

    initial begin
        seed = SEED; n = 0;
        // the same contents in both VRAMs (an undefined tile number would make
        // every later address undefined)
        for (i = 0; i < 16384; i = i + 1) begin
            v = $random(seed);
            vera.vram_if.main_ram.blk10_n0[i] = v[3:0]; slow.vram_if.main_ram.blk10_n0[i] = v[3:0];
            vera.vram_if.main_ram.blk10_n1[i] = v[7:4]; slow.vram_if.main_ram.blk10_n1[i] = v[7:4];
            vera.vram_if.main_ram.blk10_n2[i] = v[11:8]; slow.vram_if.main_ram.blk10_n2[i] = v[11:8];
            vera.vram_if.main_ram.blk10_n3[i] = v[15:12]; slow.vram_if.main_ram.blk10_n3[i] = v[15:12];
            vera.vram_if.main_ram.blk10_n4[i] = v[19:16]; slow.vram_if.main_ram.blk10_n4[i] = v[19:16];
            vera.vram_if.main_ram.blk10_n5[i] = v[23:20]; slow.vram_if.main_ram.blk10_n5[i] = v[23:20];
            vera.vram_if.main_ram.blk10_n6[i] = v[27:24]; slow.vram_if.main_ram.blk10_n6[i] = v[27:24];
            vera.vram_if.main_ram.blk10_n7[i] = v[31:28]; slow.vram_if.main_ram.blk10_n7[i] = v[31:28];
            vera.vram_if.main_ram.blk32_n0[i] = v[3:0]; slow.vram_if.main_ram.blk32_n0[i] = v[3:0];
            vera.vram_if.main_ram.blk32_n1[i] = v[7:4]; slow.vram_if.main_ram.blk32_n1[i] = v[7:4];
            vera.vram_if.main_ram.blk32_n2[i] = v[11:8]; slow.vram_if.main_ram.blk32_n2[i] = v[11:8];
            vera.vram_if.main_ram.blk32_n3[i] = v[15:12]; slow.vram_if.main_ram.blk32_n3[i] = v[15:12];
            vera.vram_if.main_ram.blk32_n4[i] = v[19:16]; slow.vram_if.main_ram.blk32_n4[i] = v[19:16];
            vera.vram_if.main_ram.blk32_n5[i] = v[23:20]; slow.vram_if.main_ram.blk32_n5[i] = v[23:20];
            vera.vram_if.main_ram.blk32_n6[i] = v[27:24]; slow.vram_if.main_ram.blk32_n6[i] = v[27:24];
            vera.vram_if.main_ram.blk32_n7[i] = v[31:28]; slow.vram_if.main_ram.blk32_n7[i] = v[31:28];
        end
        mk(0,2,0,5,0);
        mk(0,2,0,9,8'h71);                                            // both layers + sprites on
        while (n < OPS) begin
            r = {$random(seed)} >> 1;
            case (r % 16)
                0: begin mk(r[8],2,0,0,$random(seed)); mk(0,2+r[10:9],0,1,r[20:17]); end    // ADDR, 16-bit or not
                1: mk(0, 2, 0, 2, {r[12:9], r[13], r[14] & r[15], 2'b00});                  // increment
                2: mk(0, 2, 0, 5, {1'b0, 3'b000, FX ? 3'(r[11:9] % 7) : 3'(r[9]), r[12]});                      // CTRL: DCSEL 0-6, ADDRSEL
                3: mk(0, 2, 0, 5'h09 + r[10:9], $random(seed));                             // DC_* / FX_*
                4: mk(r[9], 2+r[11:10], 0, 5'h0D + (r[15:12] % 14), $random(seed));         // layer registers
                5, 6: mk(r[9], 2+r[11:10], 1, 5'h00 + (r[15:12] % 6), 0);                   // read back
                7: mk(r[9], 2+r[11:10], 1, 5'h09 + r[13:12], 0);
                8: mk(0, 2+r[11:10], 1, 5'h06 + (r[15:12] % 3), 0);                         // volatile: just run them
                9, 10, 11: mk(r[9], 2+r[11:10], 0, 3 + r[12], $random(seed));               // DATA0/1 writes
                12: begin mk(1,2,0,3,$random(seed)); mk(0,2,0,4,$random(seed)); end         // sta $9F23, 16 bits
                default: mk(r[9], 2+r[11:10], 1, 3 + r[12], 0);                             // DATA0/1 reads
            endcase
        end

        repeat (200) @(posedge clk25); repeat (4) @(posedge clk); res_n <= 1; repeat (8) @(posedge clk);
        t0 = $realtime; k0 = ticks;
        for (i = 0; i < OPS; i = i + 1) begin
            cs <= 1; rwn <= seq[i][13]; a <= seq[i][12:8]; di <= seq[i][7:0];
            @(posedge clk);
            while (!ready) begin waits = waits + 1; if (a == 3 || a == 4) dw = dw + 1; @(posedge clk); end
            got[i] = do_o;
            if (seq[i][13]) begin reads = reads + 1; if (a == 3 || a == 4) dr = dr + 1; end
            if (!seq[i][18] || (i > 0 && seq[i-1][18])) begin          // never three in a row
                cs <= 0; rwn <= 1; a <= $random; di <= $random;
                repeat (seq[i][17:14]) @(posedge clk);
            end
        end
        cs <= 0; repeat (20) @(posedge clk);
        // the clock generator: 8,000,000 ticks a second at any speed
        if (MODE != 2 && (ticks - k0) * 125.0 / ($realtime - t0) > 1.001 || (ticks - k0) * 125.0 / ($realtime - t0) < 0.999 && MODE != 2) begin
            errors = errors + 1; $display("[VB  ] FAIL tick rate %f", (ticks - k0) * 125.0 / ($realtime - t0)); end
        if (t_min < 59.9 || (MODE == 1 && t_min < 79.9) || (MODE == 0 && t_min < 119.9)) begin errors = errors + 1; $display("[VB  ] FAIL short cycle %f", t_min); end
        $display("[VB  ] mode %0d FX %0d phase %0d: %0d reads, DATA0/1 waits per read %0d.%02d, shortest cycle %0.0f ns, %0d speed changes",
                 MODE, FX, PHASE, reads, dw/dr, (dw*100/dr)%100, t_min, chg);

        for (i = 0; i < OPS; i = i + 1) begin                          // the reference
            @(posedge clk25); sa = seq[i][12:8]; sd = seq[i][7:0]; drv = ~seq[i][13];
            scs = 0; srd = ~seq[i][13]; swr = seq[i][13];
            repeat (6) @(posedge clk25);
            rdt = sbus; rdf = seq[i][13];
            scs = 1; srd = 1; swr = 1; repeat (3) @(posedge clk25); drv = 0; repeat (9) @(posedge clk25);
            ra = seq[i][12:8];
            if (rdf && !(ra >= 6 && ra <= 8)) begin
                if (ra == 9 && got[i][6:0] === rdt[6:0]) ;               // (bit 7 = field)
                else if (got[i] !== rdt) begin
                    errors = errors + 1;
                    if (errors < 8) begin
                      for (n = (i > 9 ? i - 9 : 0); n <= i; n = n + 1)      // what led to it
                        $display("[VB  ]     %0d: %0s %02x %02x%0s, then %0d idle", n, seq[n][13] ? "rd" : "wr", seq[n][12:8],
                                 seq[n][13] ? got[n] : seq[n][7:0], seq[n][18] ? " (pair)" : "", seq[n][17:14]);
                      $display("[VB  ] MISMATCH op %0d reg %02x got %02x want %02x", i, ra, got[i], rdt);
                    end
                end
                if (^rdt === 1'bx) vr = vr + 1;
            end
        end
        $display("[VB  ] %0d values undefined in both, %0d errors: %0s", vr, errors, errors ? "FAIL" : "ALL PASS");
        $finish;
    end
endmodule
