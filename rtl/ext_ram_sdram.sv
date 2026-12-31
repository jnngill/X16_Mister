//============================================================================
// ext_ram_sdram.sv  -  X16 banked memory backed by SDRAM.
//
// Serves TWO CPU windows through one controller (the parent muxes them into
// the single byte_addr port):
//   * HiRAM  $A000-$BFFF, RAM banks 2..255   -> SDRAM 0x000000-0x1FFFFF
//   * Cart   $C000-$FFFF, ROM banks 32..255  -> SDRAM 0x480000-0x7FFFFF
//     (byte_addr = 0x400000 + bank*16K + offset; banks 32-255 are the X16
//      cartridge space and are READ/WRITE, i.e. cart RAM/flash semantics)
//
// DUAL-CLOCK design:
//   * The MiST byte controller (sdram.v) + the access FSM run on sdram_clk
//     (100 MHz) -- the speed this controller was designed for.  An SDRAM
//     access is ~9 fast cycles (~90 ns), so the CPU stall is only ~3 cpu_clk
//     cycles (VERA-length), instead of ~10 at the old 8 MHz controller clock.
//     The r65c02 core mishandles LONG stalls; short stalls (like VERA's) work.
//   * The CPU interface lives in the cpu_clk (8 MHz) domain.
//
// CDC: a 1-bit toggle req/ack handshake.  The access parameters are CAPTURED
// into cpu-domain registers (lat_*) at the posedge that flips req_tgl, so the
// fast domain never samples the live CPU bus.  Only the req/ack toggles need
// 2-FF synchronizers; lat_* are stable from req until the next req (which
// cannot happen before ack returns).
//
// WRITES: the r65c02 IGNORES rdy during its write-on-bus cycle (the FSM
// write states exit unconditionally), so a write can NEVER be held with
// ready=0 -- and it can even arrive while a previous access is still in
// flight (e.g. `sta abs,x`: the 65C02 issues a dummy READ of the target,
// which starts an SDRAM access, and the write cycle lands during `waiting`).
// So every CPU write cycle is captured unconditionally into a small FIFO
// (same idea as the BUG3 SPI write-FIFO) and drained to SDRAM in order;
// reads are only issued/completed once the FIFO is empty, which also keeps
// read-after-write ordering.  If the FIFO fills up (SDRAM init/refresh),
// ready stalls the CPU GLOBALLY at its next rdy-honoring cycle -- every
// write is followed by an opcode fetch within a few cycles, so the FIFO
// bound holds.
//
// NOTE: requires the MiSTer SDRAM module present.  Needs PLL outclk_3 = 100 MHz.
//============================================================================
module ext_ram_sdram #(
    parameter [23:0] FB_BASE_WORD = 24'h800000,  // bitmap framebuffer word base (blit only)
    parameter        CACHE = 0                   // 1 = 4 KB read cache (hiram_cache.sv).  Needs a CPU
                                                 // that freezes on rdy (P65C816, mj65c02), not r65c02.
)(
    input  logic        clk,          // cpu_clk (8 MHz)  -- CPU interface domain
    input  logic        sdram_clk,    // 100 MHz          -- SDRAM controller domain
    input  logic        reset_n,      // async; released in cpu_clk domain

    // Cache control (clk domain; ignored when CACHE=0)
    input  logic        flush,        // drop all cached bytes (tie to CPU reset)
    input  logic        fill_one,     // 1 = fetch single bytes, not 8-byte lines:
                                      // leaves SDRAM time for bitmap scanout

    // CPU interface  (clk domain)
    input  logic        cs,           // access targets this module (HiRAM or cart)
    input  logic        we,           // 1 = write
    input  logic [24:0] byte_addr,    // full SDRAM byte address (parent muxes windows)
    input  logic  [7:0] wr_data,
    output logic  [7:0] rd_data,
    output logic        ready,        // 1 = CPU may proceed; 0 = stall (cpu_rdy)

    // Loader port (sdram_clk domain = the hps_io ioctl domain): streams a
    // cart image into SDRAM while the CPU is held in reset.  ld_busy is meant
    // for ioctl_wait; an 8-deep FIFO (busy at 4) absorbs the few words the
    // HPS may still push after wait asserts.
    input  logic        ld_wr,        // 1-cycle pulse: write ld_data @ ld_addr
    input  logic [24:0] ld_addr,
    input  logic  [7:0] ld_data,
    output logic        ld_busy,

    // Backup read port (sdram_clk domain) -- jyv 2026-07-07, cart save-back:
    // lowest-priority single-byte reads for rtl/cart_backer.sv's sector
    // prefetch.  bk_rd pulse -> bk_ack pulse with bk_rdata valid.
    input  logic        bk_rd,
    input  logic [24:0] bk_addr,
    output logic  [7:0] bk_rdata,
    output logic        bk_ack,

    // CPU-write snoop (sdram_clk domain): 1-cycle pulse when a CPU write is
    // consumed by the controller, with its address -- cart_backer uses it
    // for sector dirty tracking.  Loader/backup traffic never pulses this.
    output logic        wr_snoop,
    output logic [24:0] wr_snoop_addr,

    // Framebuffer streaming read port (sdram_clk domain) -- bitmap engine line
    // prefetch.  ONE access returns ONE 16-bit word = 2 px @8bpp / 4 px @4bpp
    // via the tap (sdram.v dout16).  The framebuffer is stored PLANAR: even
    // pixels in the low-byte plane, odd pixels in the high-byte plane of the
    // SAME word (byte i -> word=FB_BASE+(i>>1), plane=i[0]=A24), so one word
    // carries two consecutive pixels.  A run streams fb_len words from word
    // fb_base; each completed word pulses fb_valid with fb_word, and fb_done
    // pulses at the end.  CPU/refresh preempt fb BETWEEN words (never mid-word)
    // -- see the fb branch below sitting under req_pending -- so no CPU access
    // waits longer than one streamed word + one access, respecting the r65c02
    // short-stall rule (DUAL-CLOCK note above).
    //
    // COHERENCY: fb reads pull straight from SDRAM and do NOT wait on the CPU
    // write FIFO, so a pixel the CPU wrote microseconds ago may still be in the
    // FIFO when scanned.  That is fine -- the FIFO drains long before the next
    // frame scans that line, so the framebuffer is frame-coherent (all a
    // display needs); coupling fb to the FIFO would only throttle scanout.
    //
    // When the bitmap layer is disabled fb_go is never pulsed and this port is
    // fully idle: zero SDRAM impact, bit-identical to today.
    input  logic        fb_go,        // pulse: start a run (ignored mid-run)
    input  logic [23:0] fb_base,      // first 16-bit WORD index (A24 forced 0)
    input  logic [10:0] fb_len,       // words to stream (1..1024; 0 = no-op)
    output logic        fb_valid,     // pulse: fb_word holds the next word
    output logic [15:0] fb_word,      // {odd px, even px} @8bpp / 4 nibbles @4bpp
    output logic        fb_done,      // pulse: run finished

    // Blit engine (bitmap save-under): copy blit_len bytes from framebuffer byte
    // address blit_src to blit_dst, both in the FB_BASE_WORD planar space.  Runs
    // byte-wise (read a byte, write it) so any src/dst alignment works, as a
    // LOW-priority client (below scanout) -- it's brief (dialog open/close) and
    // must never glitch the display.  blit_start/blit_done are 1-bit TOGGLES
    // (CDC); blit_src/dst/len are stable from the start toggle until the next.
    input  logic        blit_start,
    input  logic [19:0] blit_src,
    input  logic [19:0] blit_dst,
    input  logic [19:0] blit_len,     // bytes (0 = no-op)
    output logic        blit_done,

    // SDRAM chip pins (forwarded from sdram.v)
    output logic [12:0] SDRAM_A,
    inout  wire  [15:0] SDRAM_DQ,
    output logic  [1:0] SDRAM_BA,
    output logic        SDRAM_nCS,
    output logic        SDRAM_nWE,
    output logic        SDRAM_nRAS,
    output logic        SDRAM_nCAS,
    output logic        SDRAM_CKE,
    output logic        SDRAM_CLK,
    output logic        SDRAM_DQML,
    output logic        SDRAM_DQMH
);
    localparam [9:0] REFRESH_INTERVAL = 10'd750;  // < 780 = 7.8 us @ 100 MHz
    localparam [3:0] CYCLE_LEN        = 4'd9;      // > sdram.v's 8-state cycle
    localparam [9:0] INIT_WAIT_LEN    = 10'd400;   // > 31*8 self-init cycles

    // ---- fast-domain reset: async assert, sync deassert into sdram_clk ----
    logic [1:0] rstf_sync;
    always_ff @(posedge sdram_clk or negedge reset_n)
        if (!reset_n) rstf_sync <= 2'b00;
        else          rstf_sync <= {rstf_sync[0], 1'b1};
    wire reset_n_f = rstf_sync[1];

    // ---- CDC toggles + captured read data (cross the clock boundary) ----
    logic       req_tgl;        // cpu_clk -> sdram_clk : flips to request an access
    logic       ack_tgl;        // sdram_clk -> cpu_clk : flips when access is done
    logic [7:0] rd_data_f;      // sdram_clk : captured read byte (stable when ack flips)

    // ---- cpu-domain capture of the access params (see header: write safety) ----
    logic        lat_we;
    logic [24:0] lat_addr;
    logic  [7:0] lat_wdata;

    // ---- cache line fill (CACHE=1) ----
    // One request fetches the wanted byte first, then the other 7 of its
    // 8-byte line, wrapping.  The fast domain parks byte n in fl_buf[n] and
    // then sets fl_done[n] to the fill's phase; each done bit crosses on its
    // own 2-FF synchronizer and its byte is stable by then.
    logic        lat_fill;       // cpu_clk : this read is a cache fill
    logic        lat_line;       // cpu_clk : fetch all 8 bytes (else just one)
    logic        lat_ph;         // cpu_clk : phase, flips for every fill
    logic  [7:0] fl_buf [0:7];   // sdram_clk
    logic  [7:0] fl_done;        // sdram_clk

    // ---- fast-domain snapshot of the captured params ----
    logic       sd_ce, sd_we_l, sd_refresh;
    logic [24:0] acc_addr;
    logic  [7:0] acc_wdata;
    wire   [7:0] sd_dout;
    wire  [15:0] sd_dout16;      // framebuffer 16-bit tap (both byte lanes)
    wire   [1:0] sd_dqm;

    sdram u_sdram (
        .sd_addr (SDRAM_A),
        .sd_data (SDRAM_DQ),
        .sd_ba   (SDRAM_BA),
        .sd_cs   (SDRAM_nCS),
        .sd_we   (SDRAM_nWE),
        .sd_ras  (SDRAM_nRAS),
        .sd_cas  (SDRAM_nCAS),
        .sd_clk  (SDRAM_CLK),
        .sd_dqm  (sd_dqm),

        .init    (~reset_n_f),
        .clk     (sdram_clk),
        .addr    (acc_addr),
        .din     (acc_wdata),
        .dout    (sd_dout),
        .dout16  (sd_dout16),
        .refresh (sd_refresh),
        .ce      (sd_ce),
        .we      (sd_we_l)
    );
    assign SDRAM_CKE  = 1'b1;
    assign SDRAM_DQML = sd_dqm[0];
    assign SDRAM_DQMH = sd_dqm[1];

    // ======================================================================
    // CPU domain (clk, 8 MHz).
    //
    // WRITES: captured unconditionally into a 4-deep FIFO at the write-on-bus
    //   posedge (the only edge where the write's params are valid -- the CPU
    //   ignores rdy on writes and may fire one while `waiting` is set, see
    //   header).  Drained to SDRAM in order, ahead of any read.
    //
    // READS: "serve once, deliver once" (consume-clear).  served_valid is set
    //   when the fast domain returns a read and cleared the moment the CPU
    //   consumes it (the single ready=1 delivery cycle), so the NEXT in-window
    //   access always stalls and re-serves -- back-to-back accesses where cs
    //   never falls (sequential fetches when EXECUTING from a cart bank,
    //   page-crossing indexed reads, HiRAM<->cart transitions) are correct by
    //   construction, with NO address compare and NO negedge logic anywhere
    //   near the rdy cone.  This board has a history of punishing clever
    //   rdy-path logic that RTL sim can't see (BUG2/BUG3) -- keep this dumb.
    // ======================================================================
    logic [32:0] wfifo [0:3];                  // {byte_addr, wr_data}
    logic  [1:0] wf_rd, wf_wr;
    logic  [2:0] wf_cnt;
    // wpush: capture a write ONCE, on its committing (unstalled) cycle.
    // The r65c02 blows through rdy on writes, so its write cycle is always
    // exactly one clock and (because every 65C02 write is followed by >=3
    // rdy-honoring cycles) can never coincide with wf_hi=1 -- the gate is a
    // no-op for it.  The P65C816 HONORS rdy on writes: when wf_hi stalls it
    // mid-write it freezes holding cs/we/addr/data, and an ungated push
    // would re-push that same write every clock -- wf_wr laps wf_rd (writes
    // LOST), wf_cnt wraps 7->0 (FIFO declared empty with entries stranded).
    // See sim/tb_wfifo.v for the repro.  During a write, ready == ~wf_hi,
    // so gating on ~wf_hi is exactly "push at the commit edge".
    wire         wf_nonempty = (wf_cnt != 3'd0);
    wire         wf_hi       = (wf_cnt >= 3'd2);   // headroom for 2 more
    wire         wpush       = cs & we & ~wf_hi;

    logic [1:0]  ack_s;
    logic        ack_d, waiting, served_valid, wr_since_issue;
    wire         ack_edge  = (ack_s[1] != ack_d);
    logic        hit_n;          // cache hit for THIS cycle, sampled mid-cycle
    logic  [7:0] hit_n_data;
    logic  [7:0] rd_q;           // byte delivered by a miss
    logic        fill_active;
    wire         need_read = cs & ~we & ~served_valid;
    wire         can_issue = ~waiting & ~fill_active;
    wire         wpop      = can_issue & wf_nonempty;

    // ======================================================================
    // Read cache.  Without it every banked read waits for a full SDRAM round
    // trip; a hit costs no wait state: the lookup is sampled on
    // the falling edge, like lowram_bram's read, so the byte is there in the
    // same cycle and the rdy cone still sees registers only.
    // ======================================================================
    wire         c_usable, c_hit, c_busy;
    wire   [7:0] c_data, c_valid, c_pair;
    logic  [7:0] fl_pair;        // neighbour of the wanted byte, already cached
    logic  [7:0] fl_done_s1, fl_done_s2;
    logic  [7:0] fl_valid;       // valid bits of the line being filled
    logic  [3:0] fl_n;           // next byte to install
    logic        fl_kill;        // line written (or flushed) mid-fill: stop installing
    wire   [2:0] fl_off   = lat_addr[2:0] + fl_n[2:0];
    wire         fl_ready = fill_active & (fl_done_s2[fl_n[2:0]] == lat_ph);
    wire         fl_last  = (fl_n[2:0] == (lat_line ? 3'd7 : 3'd0));
    // a write committing on this very edge must win over the older SDRAM byte
    wire         ins_en   = fl_ready & ~fl_kill & ~flush & ~c_busy & ~wpush;
    // the cache stores 16-bit words: find the byte sharing fl_off's word.  In a
    // line fill it is taken from fl_buf once it has arrived (until then its
    // valid bit is clear); in a single-byte fill it is what the cache held.
    wire   [2:0] fl_on     = (fl_off ^ 3'd1) - lat_addr[2:0];
    wire   [7:0] fl_new    = fl_buf[fl_n[2:0]];
    wire   [7:0] fl_other  = lat_line ? fl_buf[fl_on] : fl_pair;
    wire  [15:0] ins_word  = fl_off[0] ? {fl_new, fl_other} : {fl_other, fl_new};
    wire   [7:0] ins_valid = fl_valid | (8'd1 << fl_off);

    generate if (CACHE != 0) begin : g_cache
        hiram_cache u_cache (
            .clk(clk), .reset_n(reset_n), .flush(flush),
            .addr(byte_addr), .usable(c_usable), .hit(c_hit),
            .hit_data(c_data), .line_valid(c_valid), .pair_data(c_pair), .busy(c_busy),
            .wr_commit(wpush), .wr_data(wr_data),
            .ins_en(ins_en), .ins_addr({lat_addr[22:3], fl_off}),
            .ins_word(ins_word), .ins_valid(ins_valid)
        );
    end else begin : g_nocache
        assign c_usable = 1'b0;
        assign c_hit    = 1'b0;
        assign c_busy   = 1'b0;
        assign c_data   = 8'h00;
        assign c_valid  = 8'h00;
        assign c_pair   = 8'h00;
    end endgenerate

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            req_tgl <= 1'b0; ack_s <= 2'b00; ack_d <= 1'b0;
            waiting <= 1'b0; served_valid <= 1'b0; wr_since_issue <= 1'b0;
            lat_we <= 1'b0; lat_addr <= 25'h0; lat_wdata <= 8'h00;
            wf_rd <= 2'd0; wf_wr <= 2'd0; wf_cnt <= 3'd0;
            rd_q <= 8'h00;
            fill_active <= 1'b0; fl_kill <= 1'b0;
            fl_n <= 4'd0; fl_valid <= 8'h00; fl_pair <= 8'h00;
            fl_done_s1 <= 8'h00; fl_done_s2 <= 8'h00;
            lat_fill <= 1'b0; lat_line <= 1'b0; lat_ph <= 1'b0;
        end else begin
            fl_done_s1 <= fl_done;
            fl_done_s2 <= fl_done_s1;

            // line fill: move arrived bytes into the cache, one per clock
            if (ins_en) begin
                fl_valid <= ins_valid;
                fl_n     <= fl_n + 4'd1;
                if (fl_last) fill_active <= 1'b0;
            end
            if (fill_active) begin
                if (flush | (wpush & (byte_addr[24:3] == lat_addr[24:3])))
                    fl_kill <= 1'b1;
                // (single-byte fills set all the done bits at once)
                if (fl_kill && (fl_done_s2[7] == lat_ph)) fill_active <= 1'b0;
            end

            ack_s <= {ack_s[0], ack_tgl};
            ack_d <= ack_s[1];

            // consume-clear: during the delivery cycle (served_valid=1, CPU
            // unstalled on a read) the CPU takes rd_data at this posedge; the
            // next in-window access must re-serve.  (If some OTHER stall held
            // the CPU this cycle, the access is simply served again -- a few
            // wasted fast cycles, never wrong data.)
            if (cs & ~we & served_valid) served_valid <= 1'b0;
            if (!cs)                     served_valid <= 1'b0;

            // issue the next access: FIFO writes first, then the bus read
            if (can_issue) begin
                if (wf_nonempty) begin
                    lat_we               <= 1'b1;
                    {lat_addr, lat_wdata} <= wfifo[wf_rd];
                    wf_rd                <= wf_rd + 2'd1;
                    req_tgl              <= ~req_tgl;
                    waiting              <= 1'b1;
                    wr_since_issue       <= 1'b0;
                end else if (need_read & ~c_hit) begin
                    lat_fill       <= c_usable;
                    if (c_usable) begin
                        lat_line    <= ~fill_one;
                        lat_ph      <= ~lat_ph;
                        fill_active <= 1'b1;
                        fl_kill     <= 1'b0;
                        fl_n        <= 4'd0;
                        fl_valid    <= fill_one ? c_valid : 8'h00;
                        fl_pair     <= c_pair;
                    end
                    lat_we         <= 1'b0;
                    lat_addr       <= byte_addr;
                    req_tgl        <= ~req_tgl;
                    waiting        <= 1'b1;
                    wr_since_issue <= 1'b0;
                end
            end

            // capture a CPU write cycle (this edge is the only chance -- the
            // r65c02 ignores rdy on writes)
            if (wpush) begin
                wfifo[wf_wr]   <= {byte_addr, wr_data};
                wf_wr          <= wf_wr + 2'd1;
                served_valid   <= 1'b0;                // write shadows any delivery
                wr_since_issue <= 1'b1;
            end

            wf_cnt <= wf_cnt + (wpush ? 3'd1 : 3'd0) - (wpop ? 3'd1 : 3'd0);

            // Fast domain finished the in-flight access (set LAST: a read
            // completing this edge opens next cycle's delivery window).
            //
            // DELIVERY GATE (the "136K HIGH RAM" bug): the r65c02 blows
            // through its DUMMY-read cycles ignoring rdy (`sta abs,x` reads
            // the target before writing it), so a read can complete AFTER the
            // CPU has moved on.  Blindly caching that data poisons the next
            // read: ramtas' `sta $a000,x / cmp $a000,x` consumed the dummy
            // read's PRE-WRITE value and undercounted the banks.  Deliver
            // ONLY if (a) no write was pushed while this read was in flight,
            // and (b) the CPU is still parked on this exact read.  Otherwise
            // drop the data -- the read (if still wanted) simply re-serves.
            // Both checks feed a register, never the combinational rdy cone.
            if (waiting && ack_edge) begin
                waiting <= 1'b0;
                if (!lat_we && !wr_since_issue
                    && !hit_n                       // (the CPU took it from the cache)
                    && cs && !we && (byte_addr == lat_addr)) begin
                    served_valid <= 1'b1;
                    rd_q         <= rd_data_f;
                end
            end
        end
    end

    // cache hits, sampled mid-cycle.  Hits keep flowing while writes drain or a
    // line is still filling: the RAMs change on rising edges only.
    always_ff @(negedge clk or negedge reset_n)
        if (!reset_n) hit_n <= 1'b0;
        else          hit_n <= cs & ~we & c_hit;
    always_ff @(negedge clk) hit_n_data <= c_data;
    assign rd_data = hit_n ? hit_n_data : rd_q;

    // ---- stall generation ----
    //
    // COMBINATIONAL-LOOP CONSTRAINT: ready must NOT compare live CPU address
    // bits.  The pre-BUG3 form did, closing a loop cpu_a -> ready -> cpu_rdy
    // -> CPU rdy_i -> a_o -> cpu_a ("105-node combinational loop" /
    // metastable 2-try boot).  Here ready = the same proven shape as phase f:
    // a plain ~cs term plus REGISTERED flags only (served_valid, waiting,
    // wf_cnt) -- consume-clear needs no compare at all.
    //
    // ~wf_hi stalls the CPU GLOBALLY (even with cs low) when the write FIFO
    // gets 2+ deep, so it can never overflow: the CPU adds at most one more
    // write before its next rdy-honoring (read/fetch) cycle parks it.
    //
    // `| we`: a WRITE cycle is always ready -- the FIFO captures it at the
    // bus edge, so there is nothing to wait for.  The r65c02 ignored rdy on
    // writes anyway (identical behavior), but a CPU that HONORS rdy on
    // writes (the P65C816's RDY_IN is a global clock enable) would deadlock
    // without this: the held write re-pushes wpush each cycle, keeps
    // served_valid cleared, and ready would stay 0 forever.
    assign ready = (~cs | we | (served_valid & ~waiting) | hit_n) & ~wf_hi;

    // ======================================================================
    // SDRAM domain (sdram_clk, 100 MHz) -- init / refresh / loader / access.
    //
    // Loader FIFO: ioctl bytes land here (same clock as hps_io).  Service
    // rate is ~1 byte / 10-19 cycles (~8 MB/s), faster than the HPS file
    // stream, so ld_busy (-> ioctl_wait) rarely asserts.  REFRESH has top
    // priority in S_IDLE so a seconds-long download cannot starve it and
    // lose the HiRAM contents.  Loader completions do NOT flip ack_tgl --
    // that toggle belongs to the CPU handshake.
    // ======================================================================
    typedef enum logic [1:0] {S_INIT, S_IDLE, S_ACC, S_RFSH} st_t;
    st_t        state;
    logic [9:0] init_cnt, rfsh_cnt;
    logic [3:0] cyc;
    logic [1:0] req_s;
    logic       req_d, req_pending;
    logic       acc_is_ld;
    logic       acc_is_bk, bk_pending;
    // Framebuffer stream: an fb access reuses the S_ACC path but completes
    // EARLY (the word is valid by q>=5 in sdram.v), so back-to-back fb words
    // run at sdram.v's native ~8-cycle cadence instead of the 11-cycle generic
    // path -- the throughput 640x480x8bpp needs.  fb_active/_ptr/_left carry
    // the run across the S_IDLE hops where CPU/refresh interleave.
    localparam [3:0] FB_CYC = 4'd6;    // fb completion cyc (vs CYCLE_LEN=9)
    logic        acc_is_fb, fb_active;
    logic [23:0] fb_ptr;
    logic [10:0] fb_left;

    // Cache fill: early completion like fb (dout16 is valid by FB_CYC).  The
    // wanted byte is taken as the CPU request; fl_run carries the other 7.
    logic        acc_is_fill, fl_run;
    logic  [2:0] fl_cnt;

    // Blit client: alternates READ (capture a byte) / WRITE (store it),
    // advancing until blen hits 0.  Sits below the scanout in S_IDLE priority.
    logic        acc_is_blit, blit_active, blit_wr;
    logic  [7:0] blit_byte;
    logic [19:0] bsrc, bdst, blen;
    logic  [1:0] bstart_s;
    logic        bstart_d;

    logic [32:0] ldfifo [0:7];                 // {ld_addr, ld_data}
    logic  [2:0] ldf_rd, ldf_wr;
    logic  [3:0] ldf_cnt;
    wire         ldf_nonempty = (ldf_cnt != 4'd0);
    assign       ld_busy      = (ldf_cnt >= 4'd4);   // headroom for in-flight words

    wire refresh_due = (rfsh_cnt == REFRESH_INTERVAL);
    wire ld_pop      = (state == S_IDLE) & ~refresh_due & ldf_nonempty;

    always_ff @(posedge sdram_clk or negedge reset_n_f) begin
        if (!reset_n_f) begin
            state <= S_INIT; init_cnt <= 10'd0; rfsh_cnt <= 10'd0; cyc <= 4'd0;
            sd_ce <= 1'b0; sd_refresh <= 1'b0; sd_we_l <= 1'b0; rd_data_f <= 8'h00;
            req_s <= 2'b00; req_d <= 1'b0; req_pending <= 1'b0; ack_tgl <= 1'b0;
            acc_addr <= 25'h0; acc_wdata <= 8'h0; acc_is_ld <= 1'b0;
            acc_is_bk <= 1'b0; bk_pending <= 1'b0; bk_ack <= 1'b0;
            bk_rdata <= 8'h00; wr_snoop <= 1'b0; wr_snoop_addr <= 25'h0;
            ldf_rd <= 3'd0; ldf_wr <= 3'd0; ldf_cnt <= 4'd0;
            acc_is_fb <= 1'b0; fb_active <= 1'b0; fb_ptr <= 24'h0;
            fb_left <= 11'd0; fb_valid <= 1'b0; fb_word <= 16'h0; fb_done <= 1'b0;
            acc_is_blit <= 1'b0; blit_active <= 1'b0; blit_wr <= 1'b0;
            blit_byte <= 8'h0; bsrc <= 20'd0; bdst <= 20'd0; blen <= 20'd0;
            bstart_s <= 2'b0; bstart_d <= 1'b0; blit_done <= 1'b0;
            acc_is_fill <= 1'b0; fl_run <= 1'b0; fl_cnt <= 3'd0; fl_done <= 8'h00;
        end else begin
            sd_ce      <= 1'b0;   // ce/refresh are single-cycle triggers
            sd_refresh <= 1'b0;
            bk_ack     <= 1'b0;   // 1-cycle pulses
            wr_snoop   <= 1'b0;
            fb_valid   <= 1'b0;   // fb pulses
            fb_done    <= 1'b0;
            if (bk_rd) bk_pending <= 1'b1;
            // Latch a stream request (ignored while a run is in flight; the
            // bitmap engine waits for fb_done before issuing the next line).
            if (fb_go && !fb_active && (fb_len != 11'd0)) begin
                fb_active <= 1'b1;
                fb_ptr    <= fb_base;
                fb_left   <= fb_len;
            end
            // Blit start (toggle CDC): capture the stable params and go, if idle.
            bstart_s <= {bstart_s[0], blit_start};
            bstart_d <= bstart_s[1];
            if ((bstart_s[1] != bstart_d) && !blit_active && (blit_len != 20'd0)) begin
                blit_active <= 1'b1;
                blit_wr     <= 1'b0;      // first phase = read the source byte
                bsrc        <= blit_src;
                bdst        <= blit_dst;
                blen        <= blit_len;
            end

            // synchronize the CPU's request toggle, latch a pending request
            req_s <= {req_s[0], req_tgl};
            req_d <= req_s[1];
            if (req_s[1] != req_d) req_pending <= 1'b1;

            if (!refresh_due) rfsh_cnt <= rfsh_cnt + 10'd1;

            // loader FIFO push (hps_io ioctl domain = this domain)
            if (ld_wr) begin
                ldfifo[ldf_wr] <= {ld_addr, ld_data};
                ldf_wr         <= ldf_wr + 3'd1;
            end
            ldf_cnt <= ldf_cnt + (ld_wr ? 4'd1 : 4'd0) - (ld_pop ? 4'd1 : 4'd0);

            case (state)
                S_INIT: begin
                    init_cnt <= init_cnt + 10'd1;
                    if (init_cnt == INIT_WAIT_LEN) state <= S_IDLE;
                end
                S_IDLE: begin
                    if (refresh_due) begin
                        sd_refresh <= 1'b1; rfsh_cnt <= 10'd0; cyc <= 4'd0; state <= S_RFSH;
                    end else if (ldf_nonempty) begin
                        sd_ce                 <= 1'b1;
                        sd_we_l               <= 1'b1;
                        {acc_addr, acc_wdata} <= ldfifo[ldf_rd];
                        ldf_rd                <= ldf_rd + 3'd1;
                        acc_is_ld             <= 1'b1;
                        acc_is_bk             <= 1'b0;
                        acc_is_fb             <= 1'b0;
                        acc_is_blit           <= 1'b0;
                        cyc                   <= 4'd0;
                        state                 <= S_ACC;
                    end else if (req_pending) begin
                        // snapshot the CAPTURED (cpu-domain, stable) params
                        sd_ce       <= 1'b1;
                        sd_we_l     <= lat_we;
                        acc_addr    <= lat_addr;
                        acc_wdata   <= lat_wdata;
                        acc_is_ld   <= 1'b0;
                        acc_is_bk   <= 1'b0;
                        acc_is_fb   <= 1'b0;
                        acc_is_blit <= 1'b0;
                        cyc         <= 4'd0;
                        req_pending <= 1'b0;
                        acc_is_fill <= lat_fill & ~lat_we;
                        fl_cnt      <= 3'd0;
                        state       <= S_ACC;
                        // dirty snoop for cart_backer (CPU writes only)
                        wr_snoop      <= lat_we;
                        wr_snoop_addr <= lat_addr;
                    end else if (fl_run) begin
                        // rest of a cache line
                        sd_ce         <= 1'b1;
                        sd_we_l       <= 1'b0;
                        acc_addr[2:0] <= lat_addr[2:0] + fl_cnt;
                        acc_addr[24:3]<= lat_addr[24:3];
                        acc_is_ld     <= 1'b0;
                        acc_is_bk     <= 1'b0;
                        acc_is_fb     <= 1'b0;
                        acc_is_blit   <= 1'b0;
                        acc_is_fill   <= 1'b1;
                        cyc           <= 4'd0;
                        state         <= S_ACC;
                    end else if (fb_active && (fb_left != 11'd0)) begin
                        // framebuffer word: full 16-bit read (A24=0).  Runs
                        // BELOW the CPU so a pending CPU access always slots in
                        // between fb words (bounded stall); completes early at
                        // FB_CYC for native-rate streaming (see S_ACC below).
                        sd_ce      <= 1'b1;
                        sd_we_l    <= 1'b0;
                        acc_addr   <= {1'b0, fb_ptr};
                        acc_is_ld  <= 1'b0;
                        acc_is_bk  <= 1'b0;
                        acc_is_fb  <= 1'b1;
                        acc_is_blit<= 1'b0;
                        cyc        <= 4'd0;
                        state      <= S_ACC;
                    end else if (blit_active) begin
                        // blit byte: READ src then WRITE dst (planar), below
                        // scanout so the display never glitches during a copy.
                        sd_ce       <= 1'b1;
                        acc_is_ld   <= 1'b0;
                        acc_is_bk   <= 1'b0;
                        acc_is_fb   <= 1'b0;
                        acc_is_blit <= 1'b1;
                        cyc         <= 4'd0;
                        if (!blit_wr) begin
                            sd_we_l  <= 1'b0;
                            acc_addr <= {bsrc[0], (FB_BASE_WORD + {5'b0, bsrc[19:1]})};
                        end else begin
                            sd_we_l   <= 1'b1;
                            acc_addr  <= {bdst[0], (FB_BASE_WORD + {5'b0, bdst[19:1]})};
                            acc_wdata <= blit_byte;
                        end
                        state <= S_ACC;
                    end else if (bk_pending) begin
                        // backup read: lowest priority, single byte
                        sd_ce      <= 1'b1;
                        sd_we_l    <= 1'b0;
                        acc_addr   <= bk_addr;
                        acc_is_ld  <= 1'b0;
                        acc_is_bk  <= 1'b1;
                        acc_is_fb  <= 1'b0;
                        acc_is_blit<= 1'b0;
                        cyc        <= 4'd0;
                        bk_pending <= 1'b0;
                        state      <= S_ACC;
                    end
                end
                S_ACC: begin
                    cyc <= cyc + 4'd1;
                    if (acc_is_fill) begin
                        if (cyc == FB_CYC) begin
                            fl_buf[fl_cnt] <= sd_dout16[7:0];   // cacheable = A24 low
                            if (fl_cnt == 3'd0) begin
                                rd_data_f <= sd_dout16[7:0];
                                ack_tgl   <= ~ack_tgl;          // wanted byte: release the CPU
                            end
                            if (lat_line) fl_done[fl_cnt] <= lat_ph;
                            else          fl_done         <= {8{lat_ph}};
                            fl_run      <= lat_line & (fl_cnt != 3'd7);
                            fl_cnt      <= fl_cnt + 3'd1;
                            acc_is_fill <= 1'b0;
                            state       <= S_IDLE;
                        end
                    end else if (acc_is_fb) begin
                        // fb read: the word is valid by q>=5 in sdram.v, so we
                        // complete at FB_CYC(6) and the NEXT fb word issues on
                        // the following S_IDLE cycle -> ~8-cycle cadence.  A CPU
                        // or refresh request pending at that S_IDLE preempts
                        // (it sits above the fb branch) -> automatic interleave,
                        // no fb word ever split.
                        if (cyc == FB_CYC) begin
                            fb_word  <= sd_dout16;
                            fb_valid <= 1'b1;
                            fb_ptr   <= fb_ptr + 24'd1;
                            fb_left  <= fb_left - 11'd1;
                            if (fb_left == 11'd1) begin
                                fb_active <= 1'b0;
                                fb_done   <= 1'b1;
                            end
                            state <= S_IDLE;
                        end
                    end else if (cyc == CYCLE_LEN) begin
                        if (acc_is_bk) begin
                            bk_rdata <= sd_dout;
                            bk_ack   <= 1'b1;
                        end else if (acc_is_blit) begin
                            if (!blit_wr) begin
                                blit_byte <= sd_dout;     // captured src byte
                                blit_wr   <= 1'b1;        // -> write it to dst
                            end else begin
                                bsrc    <= bsrc + 20'd1;
                                bdst    <= bdst + 20'd1;
                                blen    <= blen - 20'd1;
                                blit_wr <= 1'b0;          // -> read next byte
                                if (blen == 20'd1) begin
                                    blit_active <= 1'b0;
                                    blit_done   <= ~blit_done;
                                end
                            end
                        end else if (!acc_is_ld) begin
                            rd_data_f <= sd_dout;
                            ack_tgl   <= ~ack_tgl;   // completion to CPU domain
                        end
                        state <= S_IDLE;
                    end
                end
                S_RFSH: begin
                    cyc <= cyc + 4'd1;
                    if (cyc == CYCLE_LEN) state <= S_IDLE;
                end
                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
