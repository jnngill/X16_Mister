//============================================================================
// hiram_cache.sv  -  small read cache in front of the SDRAM (HiRAM banks
// 2-255 and cart banks 32-255).  Used by ext_ram_sdram.sv when CACHE=1.
//
// Direct-mapped, 512 lines x 8 bytes = 4 KB, one valid bit per BYTE.  Built
// from MLABs because the M10Ks are all taken (552/553 in the 2026-12 build).
//
//   * Lookup is combinational from the CPU address, but only ever feeds
//     REGISTERS in ext_ram_sdram -- never the rdy cone (BUG2 comb loops).
//   * Writes go through to SDRAM as before; a write that hits also updates
//     the cached byte one clock later (`busy` blocks lookups that clock).
//   * `flush` (CPU in reset) drops everything: the cart loader, cart_backer
//     and the ROM loader change SDRAM behind the CPU only while it is held
//     in reset.  The 512-clock sweep runs after flush falls; until it ends
//     `usable`=0 and every read takes the uncached path.
//   * The framebuffer (byte_addr >= $800000) is written by the blit engine
//     too, so it is never cached.
//============================================================================
module hiram_cache (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        flush,

    // lookup (combinational)
    input  logic [24:0] addr,
    output logic        usable,      // swept and addr is cacheable
    output logic        hit,
    output logic  [7:0] hit_data,
    output logic  [7:0] line_valid,  // valid bytes already held for addr's line
    output logic  [7:0] pair_data,   // the other byte of addr's 16-bit word
    output logic        busy,        // a write update is landing this clock

    // committed CPU write
    input  logic        wr_commit,
    input  logic  [7:0] wr_data,

    // line fill, one byte per clock (never while busy)
    input  logic        ins_en,
    input  logic [22:0] ins_addr,
    input  logic [15:0] ins_word,    // the whole word: new byte + its neighbour
    input  logic  [7:0] ins_valid    // the line's valid bits after this byte
);
    // bank bits are folded into the index so that the same offset in
    // neighbouring banks does not fight over one line
    function automatic [8:0] idx(input [22:0] a);
        idx = {a[11:9] ^ a[15:13], a[8:3]};
    endfunction

    // MLAB rules on this chip: whole-word writes only, and a read of the word
    // written on the previous edge is undefined.  So writers supply both bytes,
    // and that one read is forwarded from a register (f_* below).
    (* ramstyle = "MLAB, no_rw_check" *) logic [18:0] tmem [0:511];    // {tag, valid}
    (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] dmem [0:2047];

    logic [9:0] swp;
    wire        ready_tags = swp[9];

    wire [8:0]  ai   = idx(addr[22:0]);
    logic        upd;
    logic [10:0] upd_a;
    logic [15:0] upd_d;
    logic        ft_en, fd_en;       // last edge's RAM writes
    logic  [8:0] ft_a;
    logic [18:0] ft_d;
    logic [10:0] fd_a;
    logic [15:0] fd_d;
    wire [18:0] tr   = tmem[ai];
    wire [15:0] dr   = dmem[{ai, addr[2:1]}];
    wire [18:0] tq   = (ft_en && ft_a == ai)              ? ft_d : tr;
    // (upd_*: a write update not in the RAM yet -- back-to-back writes to one word)
    wire [15:0] dq   = (upd   && upd_a == {ai, addr[2:1]}) ? upd_d :
                       (fd_en && fd_a == {ai, addr[2:1]}) ? fd_d : dr;
    wire        same = usable & (tq[18:8] == addr[22:12]);

    assign usable     = ready_tags & ~flush & (addr[24:23] == 2'b00);
    assign line_valid = same ? tq[7:0] : 8'h00;
    assign hit        = line_valid[addr[2:0]];
    assign hit_data   = addr[0] ? dq[15:8] : dq[7:0];
    assign pair_data  = addr[0] ? dq[7:0]  : dq[15:8];

    // write update, one clock after the commit
    assign busy = upd;

    always_ff @(posedge clk or negedge reset_n)
        if (!reset_n) begin
            swp <= 10'd0;
            upd <= 1'b0;
        end else begin
            if (flush)            swp <= 10'd0;
            else if (!ready_tags) swp <= swp + 10'd1;
            upd <= wr_commit & hit;
        end
    always_ff @(posedge clk) begin
        upd_a <= {ai, addr[2:1]};
        upd_d <= addr[0] ? {wr_data, dq[7:0]} : {dq[15:8], wr_data};
    end

    wire        dw_en = upd | ins_en;
    wire [10:0] dw_a  = upd ? upd_a : {idx(ins_addr), ins_addr[2:1]};
    wire [15:0] dw_d  = upd ? upd_d : ins_word;
    always_ff @(posedge clk) if (dw_en) dmem[dw_a] <= dw_d;

    wire        tw_en = ~ready_tags | ins_en;
    wire  [8:0] tw_a  = ready_tags ? idx(ins_addr) : swp[8:0];
    wire [18:0] tw_d  = ready_tags ? {ins_addr[22:12], ins_valid} : 19'd0;
    always_ff @(posedge clk) if (tw_en) tmem[tw_a] <= tw_d;

    always_ff @(posedge clk) begin
        ft_en <= tw_en; ft_a <= tw_a; ft_d <= tw_d;
        fd_en <= dw_en; fd_a <= dw_a; fd_d <= dw_d;
    end
endmodule
