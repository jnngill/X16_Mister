`timescale 1ns/1ps
// tb_vopt.v -- OSD "Video" page: sys/video_freak.sv with a 640x480 raster and
// the settings x16.sv gives it.  Checks the size/ratio handed to the scaler
// (bit 12 set = exact size in pixels, clear = ratio).
module tb_vopt;
    reg clk = 0; always #20 clk = ~clk;
    reg [11:0] hw = 1920, hh = 1080;
    reg [1:0]  ar = 0;
    reg        isc = 0;
    reg [9:0]  hc = 0, vc = 0;
    wire de = (hc < 640) && (vc < 480);
    wire vs = ~(vc >= 490 && vc < 492);
    wire [12:0] arx, ary;
    integer errors = 0;

    always @(posedge clk) begin
        hc <= (hc == 799) ? 10'd0 : hc + 10'd1;
        if (hc == 799) vc <= (vc == 524) ? 10'd0 : vc + 10'd1;
    end

    video_freak u_freak (
        .CLK_VIDEO(clk), .CE_PIXEL(1'b1), .VGA_VS(vs),
        .HDMI_WIDTH(hw), .HDMI_HEIGHT(hh),
        .VGA_DE(), .VIDEO_ARX(arx), .VIDEO_ARY(ary), .VGA_DE_IN(de),
        .ARX(ar == 2'd0 ? 12'd4 : {10'd0, ar} - 12'd1),
        .ARY(ar == 2'd0 ? 12'd3 : 12'd0),
        .CROP_SIZE(12'd0), .CROP_OFF(5'd0),
        .SCALE((isc && ar != 2'd1) ? 3'd2 : 3'd0)
    );

    task t(input [11:0] w, input [11:0] h, input [1:0] a, input i,
           input [12:0] ex, input [12:0] ey); begin
        hw = w; hh = h; ar = a; isc = i;
        repeat (3 * 800 * 525) @(posedge clk);
        if (arx !== ex || ary !== ey) begin
            $display("[VOPT] FAIL %0dx%0d ar=%0d int=%0d: %04x/%04x exp %04x/%04x",
                     w, h, a, i, arx, ary, ex, ey);
            errors = errors + 1;
        end else
            $display("[VOPT] ok   %0dx%0d ar=%0d int=%0d: %0s %0d x %0d", w, h, a, i,
                     arx[12] ? "pixels" : "ratio", arx[11:0], ary[11:0]);
    end endtask

    initial begin
        t(1920, 1080, 0, 0, 13'd4, 13'd3);
        t(1920, 1080, 1, 0, 13'd0, 13'd0);
        t(1920, 1080, 2, 0, 13'd1, 13'd0);
        t(1920, 1080, 3, 0, 13'd2, 13'd0);
        t(1920, 1080, 0, 1, 13'h1000 + 1280, 13'h1000 + 960);
        t(1280,  720, 0, 1, 13'h1000 + 640,  13'h1000 + 480);
        t(1920, 1440, 0, 1, 13'h1000 + 1920, 13'h1000 + 1440);
        t(2560, 1440, 0, 1, 13'h1000 + 1920, 13'h1000 + 1440);
        t(1920, 1080, 1, 1, 13'd0, 13'd0);   // Full Screen ignores Scale
        t(1920, 1080, 2, 1, 13'd1, 13'd0);   // so do the custom ratios
        if (errors == 0) $display("[VOPT] ALL TESTS PASS");
        else             $display("[VOPT] %0d ERRORS", errors);
        $finish;
    end
endmodule
