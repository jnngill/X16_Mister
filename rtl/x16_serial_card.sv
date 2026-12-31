module x16_serial_card
#(
    parameter integer CLK_HZ          = 8_000_000,
    parameter integer TURBO_HZ        = 12_500_000,   // clk while `turbo` is 1
    parameter integer TURBO2_HZ       = 16_666_667,   // clk while `turbo` is 2
    // X16 serial card UARTs use a 14.7456 MHz crystal with /16 internal
    // prescale, so divisor 1 == 921600 baud and divisor 8 == 115200 baud.
    parameter [15:0] DEFAULT_DIVISOR  = 16'd8
)
(
    input  wire       clk,
    input  wire       reset_n,
    input  wire [1:0] turbo,         // clk runs at CLK_HZ, TURBO_HZ, TURBO2_HZ
    input  wire       cs,
    input  wire       rwn,
    input  wire       enable,
    input  wire [2:0] addr,
    input  wire [7:0] di,
    output reg  [7:0] do_o,

    input  wire       uart_rxd,
    input  wire       uart_cts,
    input  wire       uart_dsr,
    input  wire       uart_ri,
    output wire       uart_txd,
    output wire       uart_rts,
    output wire       uart_dtr
);

    localparam integer FIFO_DEPTH = 16;

    reg [7:0] rx_fifo[0:FIFO_DEPTH-1];
    reg [7:0] tx_fifo[0:FIFO_DEPTH-1];
    reg [3:0] rx_wr_ptr, rx_rd_ptr, tx_wr_ptr, tx_rd_ptr;
    reg [4:0] rx_count, tx_count;

    reg [7:0] ier;
    reg [7:0] fcr;
    reg [7:0] lcr;
    reg [7:0] mcr;
    reg [7:0] scr;
    reg [15:0] divisor;

    reg        lsr_overrun;
    reg        lsr_parity;
    reg        lsr_framing;
    reg        lsr_break;

    reg [3:0]  msr_delta;
    reg        cts_prev;
    reg        dsr_prev;
    reg        ri_prev;
    reg        dcd_prev;

    reg        rx_meta, rx_sync, rx_prev;

    reg        tx_busy;
    reg [15:0] tx_ticks;
    reg [3:0]  tx_bits_left;
    reg [11:0] tx_shift;
    reg        tx_line;

    reg        rx_busy;
    reg [15:0] rx_ticks;
    reg [3:0]  rx_sample_idx;
    reg [7:0]  rx_shift;
    reg [3:0]  rx_data_bits;
    reg [1:0]  rx_stop_bits;
    reg        rx_parity_en;
    reg        rx_parity_even;
    reg        rx_parity_stick;
    reg        rx_calc_parity;

    wire dlab      = lcr[7];
    wire fifo_en   = fcr[0];
    wire loopback  = mcr[4];
    wire [3:0] current_data_bits = 4'd5 + {2'b00, lcr[1:0]};
    wire [1:0] current_stop_bits = ((lcr[2]) && (lcr[1:0] == 2'b00)) ? 2'd2 :
                                   ((lcr[2]) ? 2'd2 : 2'd1);
    wire current_parity_en   = lcr[3];
    wire current_parity_even = lcr[4];
    wire current_parity_stick = lcr[5];

    wire [15:0] effective_divisor = (divisor == 16'd0) ? 16'd1 : divisor;
    // One bit in clocks, times 256: 8 MHz at 921600 baud is 8.68 clocks, so
    // the fraction has to be carried from bit to bit.
    localparam integer BIT_K = (CLK_HZ * 256 + 460800) / 921600;
    localparam integer BIT_T = (TURBO_HZ / 100 * 256 + 4608) / 9216;  // (32-bit math)
    localparam integer BIT_T2 = (TURBO2_HZ / 100 * 256 + 4608) / 9216;
    wire [31:0] bit_per   = effective_divisor * (turbo[1] ? BIT_T2[15:0] : turbo[0] ? BIT_T[15:0] : BIT_K[15:0]);
    wire [15:0] bit_whole = bit_per[23:8] - 16'd1;      // (a count of n takes n+1 clocks)
    wire [7:0]  bit_frac  = bit_per[7:0];
    reg  [7:0]  rx_frac, tx_frac;
    wire [8:0]  rx_frac_n = rx_frac + bit_frac;
    wire [8:0]  tx_frac_n = tx_frac + bit_frac;

    // MiSTer's internal modem/TCP bridge doesn't reliably present CTS to the
    // guest core, and ROMTERM may refuse to transmit when it sees CTS low.
    // Treat CTS as asserted so the guest can use the built-in modem path
    // without requiring external hardware flow-control wiring.
    wire cts_curr = loopback ? mcr[1] : 1'b1;
    wire dsr_curr = loopback ? mcr[0] : 1'b1;
    wire ri_curr  = loopback ? mcr[2] : uart_ri;
    wire dcd_curr = loopback ? mcr[3] : 1'b1;

    wire [7:0] lsr_value = {
        1'b0,
        (~tx_busy && (tx_count == 5'd0)),
        (tx_count == 5'd0),
        lsr_break,
        lsr_framing,
        lsr_parity,
        lsr_overrun,
        (rx_count != 5'd0)
    };

    wire [7:0] msr_value = {
        dcd_curr,
        ri_curr,
        dsr_curr,
        cts_curr,
        msr_delta
    };

    wire [7:0] iir_value = fifo_en ? 8'hC1 : 8'h01;

    assign uart_txd = loopback ? 1'b1 : tx_line;
    // The Cyclone V HPS UART exposes active-low modem-control pins. Keep
    // 16550 MCR semantics active-high inside the guest and invert only at
    // the HPS-facing boundary.
    //
    // Auto-RTS (MCR bit 5, as on the card's 16C2550): with it, RTS also drops
    // while the receive FIFO is at its trigger level, so the modem waits when
    // the CPU is busy.  Without it 16 bytes = 1.4 ms at 115200 is all the
    // slack there is, and the rest are lost.  The sender may still finish a
    // byte or two, hence 12 instead of the chip's 14 for the top level.
    reg  rts_hold;
    wire [4:0] rts_level = (fcr[7:6] == 2'd0) ? 5'd1 :
                           (fcr[7:6] == 2'd1) ? 5'd4 :
                           (fcr[7:6] == 2'd2) ? 5'd8 : 5'd12;
    always @(posedge clk or negedge reset_n)
        if (!reset_n)                              rts_hold <= 1'b0;
        else if (!mcr[5])                          rts_hold <= 1'b0;
        else if (rx_count >= rts_level)            rts_hold <= 1'b1;
        else if (rx_count <= (rts_level >> 2))     rts_hold <= 1'b0;
    assign uart_rts = loopback ? 1'b1 : ~(mcr[1] & ~rts_hold);
    assign uart_dtr = loopback ? 1'b1 : ~mcr[0];

    function parity_bit;
        input [7:0] data;
        input [3:0] bits;
        input       even_parity;
        input       stick_parity;
        reg         raw;
        integer     i;
        begin
            raw = 1'b0;
            for (i = 0; i < 8; i = i + 1)
                if (i < bits) raw = raw ^ data[i];

            if (stick_parity) parity_bit = ~even_parity;
            else if (even_parity) parity_bit = ~raw;
            else                  parity_bit = raw;
        end
    endfunction

    always @(*) begin
        do_o = 8'hFF;
        case (addr)
            3'd0: do_o = dlab ? divisor[7:0] : ((rx_count != 5'd0) ? rx_fifo[rx_rd_ptr] : 8'h00);
            3'd1: do_o = dlab ? divisor[15:8] : ier;
            3'd2: do_o = iir_value;
            3'd3: do_o = lcr;
            3'd4: do_o = mcr;
            3'd5: do_o = lsr_value;
            3'd6: do_o = msr_value;
            3'd7: do_o = scr;
            default: do_o = 8'hFF;
        endcase
    end

    always @(posedge clk or negedge reset_n) begin
        reg [7:0] tx_byte;
        reg [3:0] frame_bits;
        reg [11:0] frame_shift;
        reg parity_expected;
        // The CPU and the line may add and take a byte in the same clock, so
        // the counts are changed once, at the end.
        reg       rx_add, rx_take, rx_clr, tx_add, tx_take, tx_clr;
        reg [7:0] rx_data;

        rx_add = 1'b0; rx_take = 1'b0; rx_clr = 1'b0; rx_data = rx_shift;
        tx_add = 1'b0; tx_take = 1'b0; tx_clr = 1'b0;

        if (!reset_n) begin
            rx_wr_ptr      <= 4'd0;
            rx_rd_ptr      <= 4'd0;
            tx_wr_ptr      <= 4'd0;
            tx_rd_ptr      <= 4'd0;
            rx_count       <= 5'd0;
            tx_count       <= 5'd0;
            ier            <= 8'h00;
            fcr            <= 8'h00;
            // A 16450-compatible UART resets LCR to zero. ROMTERM uses this
            // reset value as part of its card-presence probe.
            lcr            <= 8'h00;
            mcr            <= 8'h00;
            scr            <= 8'h00;
            divisor        <= DEFAULT_DIVISOR;
            lsr_overrun    <= 1'b0;
            lsr_parity     <= 1'b0;
            lsr_framing    <= 1'b0;
            lsr_break      <= 1'b0;
            msr_delta      <= 4'h0;
            cts_prev       <= 1'b1;
            dsr_prev       <= 1'b1;
            ri_prev        <= 1'b0;
            dcd_prev       <= 1'b1;
            rx_meta        <= 1'b1;
            rx_sync        <= 1'b1;
            rx_prev        <= 1'b1;
            tx_busy        <= 1'b0;
            tx_ticks       <= 16'd0;
            tx_bits_left   <= 4'd0;
            tx_shift       <= 12'hFFF;
            tx_line        <= 1'b1;
            rx_busy        <= 1'b0;
            rx_ticks       <= 16'd0;
            rx_frac        <= 8'd0;
            tx_frac        <= 8'd0;
            rx_sample_idx  <= 4'd0;
            rx_shift       <= 8'h00;
            rx_data_bits   <= 4'd8;
            rx_stop_bits   <= 2'd1;
            rx_parity_en   <= 1'b0;
            rx_parity_even <= 1'b0;
            rx_parity_stick <= 1'b0;
            rx_calc_parity <= 1'b0;
        end else begin
            rx_meta  <= uart_rxd;
            rx_sync  <= rx_meta;
            rx_prev  <= rx_sync;

            if (cts_curr != cts_prev) begin
                msr_delta[0] <= 1'b1;
                cts_prev <= cts_curr;
            end
            if (dsr_curr != dsr_prev) begin
                msr_delta[1] <= 1'b1;
                dsr_prev <= dsr_curr;
            end
            if (ri_prev && !ri_curr) begin
                msr_delta[2] <= 1'b1;
            end
            ri_prev <= ri_curr;
            if (dcd_curr != dcd_prev) begin
                msr_delta[3] <= 1'b1;
                dcd_prev <= dcd_curr;
            end

            if (cs && enable && !rwn) begin
                case (addr)
                    3'd0: if (dlab) begin
                              divisor[7:0] <= di;
                          end else if (loopback) begin
                              rx_add  = 1'b1;
                              rx_data = di;
                          end else if (tx_count != FIFO_DEPTH) begin
                              tx_add = 1'b1;
                          end
                    3'd1: if (dlab) divisor[15:8] <= di;
                          else      ier <= di;
                    3'd2: begin
                              fcr <= di;
                              rx_clr = di[1];
                              tx_clr = di[2];
                          end
                    3'd3: lcr <= di;
                    3'd4: mcr <= di;
                    3'd7: scr <= di;
                    default: ;
                endcase
            end

            if (cs && enable && rwn) begin
                case (addr)
                    3'd0: if (!dlab && (rx_count != 5'd0)) begin
                              rx_take = 1'b1;
                              lsr_overrun <= 1'b0;
                              lsr_parity  <= 1'b0;
                              lsr_framing <= 1'b0;
                              lsr_break   <= 1'b0;
                          end
                    3'd5: begin
                              lsr_overrun <= 1'b0;
                              lsr_parity  <= 1'b0;
                              lsr_framing <= 1'b0;
                              lsr_break   <= 1'b0;
                          end
                    3'd6: msr_delta <= 4'h0;
                    default: ;
                endcase
            end

            if (!tx_busy && (tx_count != 5'd0)) begin
                tx_byte    = tx_fifo[tx_rd_ptr];
                frame_shift = 12'hFFF;
                frame_shift[0] = 1'b0;
                frame_bits = 4'd1 + current_data_bits + current_stop_bits;
                frame_shift[8:1] = tx_byte;
                if (current_parity_en) begin
                    parity_expected = parity_bit(tx_byte, current_data_bits,
                                                 current_parity_even,
                                                 current_parity_stick);
                    frame_shift[1 + current_data_bits] = parity_expected;
                    frame_bits = frame_bits + 4'd1;
                end

                tx_shift     <= frame_shift;
                tx_bits_left <= frame_bits;
                tx_ticks     <= bit_whole;
                tx_frac      <= bit_frac;
                tx_line      <= 1'b0;
                tx_busy      <= 1'b1;
                tx_take = 1'b1;
            end else if (tx_busy) begin
                if (tx_ticks != 16'd0) begin
                    tx_ticks <= tx_ticks - 16'd1;
                end else begin
                    tx_shift <= {1'b1, tx_shift[11:1]};
                    tx_bits_left <= tx_bits_left - 4'd1;
                    tx_ticks <= bit_whole + tx_frac_n[8];
                    tx_frac  <= tx_frac_n[7:0];
                    tx_line <= tx_shift[1];

                    if (tx_bits_left == 4'd1) begin
                        tx_busy <= 1'b0;
                        tx_line <= 1'b1;
                    end
                end
            end

            if (!rx_busy) begin
                if (rx_prev && !rx_sync) begin
                    rx_busy         <= 1'b1;
                    rx_ticks        <= bit_whole + (bit_per[23:8] >> 1);
                    rx_frac         <= bit_frac;
                    rx_sample_idx   <= 4'd0;
                    rx_shift        <= 8'h00;
                    rx_data_bits    <= current_data_bits;
                    rx_stop_bits    <= current_stop_bits;
                    rx_parity_en    <= current_parity_en;
                    rx_parity_even  <= current_parity_even;
                    rx_parity_stick <= current_parity_stick;
                    rx_calc_parity  <= 1'b0;
                end
            end else if (rx_ticks != 16'd0) begin
                rx_ticks <= rx_ticks - 16'd1;
            end else begin
                if (rx_sample_idx < rx_data_bits) begin
                    rx_shift[rx_sample_idx] <= rx_sync;
                    rx_calc_parity <= rx_calc_parity ^ rx_sync;
                end else if (rx_sample_idx < (rx_data_bits + rx_parity_en)) begin
                    parity_expected = rx_parity_stick ? ~rx_parity_even :
                                      (rx_parity_even ? ~rx_calc_parity : rx_calc_parity);
                    if (rx_sync != parity_expected) lsr_parity <= 1'b1;
                end else if (!rx_sync) begin
                    lsr_framing <= 1'b1;
                end

                if (rx_sample_idx == (rx_data_bits + rx_parity_en + rx_stop_bits - 4'd1)) begin
                    rx_add  = 1'b1;
                    rx_busy <= 1'b0;
                end else begin
                    rx_sample_idx <= rx_sample_idx + 4'd1;
                    rx_ticks <= bit_whole + rx_frac_n[8];
                    rx_frac  <= rx_frac_n[7:0];
                end
            end

            if (rx_add && rx_count == FIFO_DEPTH && !rx_take) begin
                lsr_overrun <= 1'b1;
                rx_add = 1'b0;
            end
            if (rx_clr) begin
                rx_wr_ptr <= 4'd0;
                rx_rd_ptr <= 4'd0;
                rx_count  <= 5'd0;
            end else begin
                if (rx_add) begin
                    rx_fifo[rx_wr_ptr] <= rx_data;
                    rx_wr_ptr <= rx_wr_ptr + 4'd1;
                end
                if (rx_take) rx_rd_ptr <= rx_rd_ptr + 4'd1;
                rx_count <= rx_count + rx_add - rx_take;
            end
            if (tx_clr) begin
                tx_wr_ptr <= 4'd0;
                tx_rd_ptr <= 4'd0;
                tx_count  <= 5'd0;
            end else begin
                if (tx_add) begin
                    tx_fifo[tx_wr_ptr] <= di;
                    tx_wr_ptr <= tx_wr_ptr + 4'd1;
                end
                if (tx_take) tx_rd_ptr <= tx_rd_ptr + 4'd1;
                tx_count <= tx_count + tx_add - tx_take;
            end
        end
    end

endmodule
