// testpattern_cam.v
// Camera-driven test pattern with N-stage DE/HS/VS pipeline
// Adds De_hcnt and De_vcnt derived from pipelined DE (from HREF/VSYNC)

`timescale 1ns/1ps
module testpattern
(
    input               I_pxl_clk,   // pixel clock
    input               I_rst_n,     // low active
    input       [2:0]   I_mode,      // data select
    input       [7:0]   I_single_r,
    input       [7:0]   I_single_g,
    input       [7:0]   I_single_b,
    input       [11:0]  I_h_total,   // hor total time (unused but kept)
    input       [11:0]  I_h_sync,    // hor sync time
    input       [11:0]  I_h_bporch,  // hor back porch
    input       [11:0]  I_h_res,     // hor resolution
    input       [11:0]  I_v_total,   // ver total time (unused but kept)
    input       [11:0]  I_v_sync,    // ver sync time
    input       [11:0]  I_v_bporch,  // ver back porch
    input       [11:0]  I_v_res,     // ver resolution
    input               I_hs_pol,    // HS polarity
    input               I_vs_pol,    // VS polarity
    input       [15:0]  I_cam_data,  // camera RGB565 input (or generic 16-bit)
    output              O_de,
    output reg          O_hs,
    output reg          O_vs,
    output      [7:0]   O_data_r,
    output      [7:0]   O_data_g,
    output      [7:0]   O_data_b,
    output      [15:0]  O_data,      // rgb565 combined from out_color
    input               VSYNC,       // from camera
    input               HREF         // from camera (acts as DE)
);

//-------------------------------------------------------------
// Parameters & color constants (packed as {B,G,R})
//-------------------------------------------------------------
localparam N = 5; // pipeline length

localparam WHITE   = {8'd255, 8'd255, 8'd255}; // {B,G,R}
localparam YELLOW  = {8'd0  , 8'd255, 8'd255};
localparam CYAN    = {8'd255, 8'd255, 8'd0  };
localparam GREEN   = {8'd0  , 8'd255, 8'd0  };
localparam MAGENTA = {8'd255, 8'd0  , 8'd255};
localparam RED     = {8'd0  , 8'd0  , 8'd255};
localparam BLUE    = {8'd255, 8'd0  , 8'd0  };
localparam BLACK   = {8'd0  , 8'd0  , 8'd0  };

//-------------------------------------------------------------
// Internal signals
//-------------------------------------------------------------
reg  [11:0] h_cnt;
reg  [11:0] v_cnt;

reg  [23:0] pixel_rgb;   // per-pixel color {B,G,R}
reg  [23:0] pixel_row;   // horizontal row bars
reg  [23:0] Logo_flag;
reg  [23:0] out_color;   // selected output color (24-bit)

wire [23:0] temp_cam24;  // if you want to convert camera data into 24-bit
// Convert I_cam_data(16-bit rgb565) to 24-bit {B,G,R}
assign temp_cam24 = { {I_cam_data[4:0],3'b000},        // B: 5->8 bits
                      {I_cam_data[10:5], 2'b00},         // G: 6->8 bits
                      {I_cam_data[15:11], 3'b000} };       // R: 5->8 bits

//-------------------------------------------------------------
// Camera-based H/V counters
// h_cnt increments while HREF is high (counts pixels in line)
// v_cnt increments on HREF falling edge (end of line), reset by VSYNC
//-------------------------------------------------------------
always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n)
        h_cnt <= 12'd0;
    else if (!HREF)
        h_cnt <= 12'd0;
    else
        h_cnt <= h_cnt + 12'd1;
end

reg href_d1;
always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n)
        href_d1 <= 1'b0;
    else
        href_d1 <= HREF;
end
wire href_fall = href_d1 & ~HREF;

always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n)
        v_cnt <= 12'd0;
    else if (VSYNC)
        v_cnt <= 12'd0;
    else if (href_fall)
        v_cnt <= v_cnt + 12'd1;
end

//-------------------------------------------------------------
// N-stage pipeline for DE / HS / VS (derived from HREF/VSYNC)
//-------------------------------------------------------------
reg [N-1:0] Pout_de_dn;
reg [N-1:0] Pout_hs_dn;
reg [N-1:0] Pout_vs_dn;

wire Pout_de_w = HREF;   // camera HREF acts as DE (active when pixel data valid)
wire Pout_hs_w = HREF;   // HREF used as HS-like signal here (not true HS)
wire Pout_vs_w = VSYNC;  // VSYNC acts as frame sync

always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n) begin
        Pout_de_dn <= {N{1'b0}};
        Pout_hs_dn <= {N{1'b1}};
        Pout_vs_dn <= {N{1'b1}};
    end else begin
        Pout_de_dn <= {Pout_de_dn[N-2:0], Pout_de_w};
        Pout_hs_dn <= {Pout_hs_dn[N-2:0], Pout_hs_w};
        Pout_vs_dn <= {Pout_vs_dn[N-2:0], Pout_vs_w};
    end
end

// delayed outputs (align with pixel data pipeline)
assign O_de = Pout_de_dn[4]; // tap chosen to align with pipeline (N=5 -> index 4)
always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n) begin
        O_hs <= ~I_hs_pol;
        O_vs <= ~I_vs_pol;
    end else begin
        // map camera signals to HS/VS outputs with polarity selection
        O_hs <= I_hs_pol ? ~Pout_hs_dn[3] : Pout_hs_dn[3];
        O_vs <= I_vs_pol ? ~Pout_vs_dn[3] : Pout_vs_dn[3];
    end
end

//-------------------------------------------------------------
// Edge detection 
//-------------------------------------------------------------
wire De_pos = ~Pout_de_dn[1] &  Pout_de_dn[0]; // DE rising 
wire De_neg =  Pout_de_dn[1] & ~Pout_de_dn[0]; // DE falling 
wire Vs_pos = ~Pout_vs_dn[1] &  Pout_vs_dn[0]; // VS rising 

//-------------------------------------------------------------
// De_hcnt and De_vcnt 
//-------------------------------------------------------------
reg [11:0] De_hcnt;
reg [11:0] De_vcnt;

always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n)
        De_hcnt <= 12'd0;
    else if (De_pos)
        De_hcnt <= 12'd0;
    else if (Pout_de_dn[1])
        De_hcnt <= De_hcnt + 12'd1;
    else
        De_hcnt <= De_hcnt;
end

always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n)
        De_vcnt <= 12'd0;
    else if (Vs_pos)
        De_vcnt <= 12'd0;
    else if (De_neg)
        De_vcnt <= De_vcnt + 12'd1;
    else
        De_vcnt <= De_vcnt;
end

//-------------------------------------------------------------
// Color generators
// 1) vertical color bars across the line (uses h_cnt and I_h_res)
// 2) horizontal row bars across the frame (uses v_cnt and I_v_res)
// 3) a simple logo (circle) overlay using distance squared
//-------------------------------------------------------------
integer bar_div;
always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n)
        pixel_rgb <= BLACK;
    else if (HREF) begin
        // prevent divide-by-zero: if I_h_res < 8, fallback to single color
        if (I_h_res >= 8)
            bar_div = I_h_res / 8;
        else
            bar_div = 1;
        case (De_hcnt / bar_div)
            0: pixel_rgb <= WHITE;
            1: pixel_rgb <= YELLOW;
            2: pixel_rgb <= CYAN;
            3: pixel_rgb <= GREEN;
            4: pixel_rgb <= MAGENTA;
            5: pixel_rgb <= BLUE;
            6: pixel_rgb <= RED;
            default: pixel_rgb <= BLACK;
        endcase
    end else begin
        pixel_rgb <= BLACK;
    end
end

// horizontal row bars (split vertical into 8 rows)
always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n)
        pixel_row <= BLACK;
    else if (HREF) begin
        if (I_v_res >= 8) begin
            if (De_vcnt < (I_v_res >> 3) * 1) pixel_row <= WHITE;
            else if (De_vcnt < (I_v_res >> 3) * 2) pixel_row <= YELLOW;
            else if (De_vcnt < (I_v_res >> 3) * 3) pixel_row <= CYAN;
            else if (De_vcnt < (I_v_res >> 3) * 4) pixel_row <= GREEN;
            else if (De_vcnt < (I_v_res >> 3) * 5) pixel_row <= MAGENTA;
            else if (De_vcnt < (I_v_res >> 3) * 6) pixel_row <= BLUE;
            else if (De_vcnt < (I_v_res >> 3) * 7) pixel_row <= RED;
            else pixel_row <= BLACK;
        end else begin
            pixel_row <= BLACK;
        end
    end else begin
        pixel_row <= BLACK;
    end
end

// Logo overlay: simple circle centered in a small window (example)
localparam RED_CIRCLE_RADIUS = 40;
localparam H_RES = 200;
localparam V_RES = 100;
localparam H_CENTER = H_RES / 2;
localparam V_CENTER = V_RES / 2;

reg [11:0] dx;
reg [11:0] dy;
reg [23:0] dist2;

always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n) begin
        Logo_flag <= BLACK;
        dx <= 12'd0;
        dy <= 12'd0;
        dist2 <= 24'd0;
    end else begin
        // default background: white in a small area or camera data otherwise
        if ( (De_hcnt < H_CENTER*2) && (De_vcnt < V_CENTER*2) )
            Logo_flag <= WHITE; // camera color (24-bit)
        else
            Logo_flag <=temp_cam24;
        // distance compute (absolute differences)
        dx <= (De_hcnt >= H_CENTER) ? (De_hcnt - H_CENTER) : (H_CENTER - De_hcnt);
        dy <= (De_vcnt >= V_CENTER) ? (De_vcnt - V_CENTER) : (V_CENTER - De_vcnt);
        dist2 <= dx*dx + dy*dy;

        if (dist2 <= RED_CIRCLE_RADIUS*RED_CIRCLE_RADIUS)
            Logo_flag <= RED;
    end
end

//-------------------------------------------------------------
// Output selection (mode multiplexer)
//-------------------------------------------------------------
always @(posedge I_pxl_clk or negedge I_rst_n) begin
    if (!I_rst_n)
        out_color <= BLACK;
    else begin
        case (I_mode)
            3'b000: out_color <= pixel_rgb;       // vertical bars
            3'b001: out_color <= Logo_flag;       // logo / camera mix
            3'b010: out_color <= pixel_row;       // horizontal row bars
            3'b011: out_color <= temp_cam24;      // camera data (24-bit)
            3'b100: out_color <= {I_single_b, I_single_g, I_single_r}; // single color
            default: out_color <= BLACK;
        endcase
    end
end

//-------------------------------------------------------------
// Drive 8-bit outputs and 16-bit RGB565 O_data
//-------------------------------------------------------------
assign O_data_r = out_color[7:0];
assign O_data_g = out_color[15:8];
assign O_data_b = out_color[23:16];

// build RGB565 (R[7:3], G[7:2], B[7:3])
assign O_data = { out_color[7:3], out_color[15:10], out_color[23:19] };

// (optional) expose De_hcnt and De_vcnt for debug via debug pins or buses
// You can add outputs if you want to probe these outside the module.

endmodule
