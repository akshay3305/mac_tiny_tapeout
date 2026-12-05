`default_nettype none
// Dynamic-precision MAC, 1x1 Tiny Tapeout tile.
// Novel combination (see notes): operand-independent precision (A8/A4 x W8/W4) on
// four shared 5x5 sub-multipliers, split-carry 2x16 / 1x32 saturating accumulator,
// per-lane sticky saturation, narrow-operand profiling counter, int8 requant readout.
(* use_dsp = "no" *)   // keep the tiny 5x5 multipliers in LUTs on Xilinx model name updated
module tt_um_dyn_prec_mac (
    input  wire [7:0] ui_in,    // operand byte (A, W, or config)
    output wire [7:0] uo_out,   // readout
    input  wire [7:0] uio_in,   // [2:0] cmd, [4:3] byte_sel
    output wire [7:0] uio_out,  // [7] sat_hi (sat in 32b mode), [6] sat_lo
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    // cmd: 000 load A | 001 MAC (ui_in=W) | 010 clr acc+sat | 011 clr sat+ncnt
    //      100 cfg=ui_in[4:0] | 101 acc>>>1 (per lane if split) | 11x nop
    // cfg: [0]=A4 [1]=W4 [2]=SA (separate lanes in 4x4) [3]=int8 clamp readout [4]=read ncnt
    // Modes (A,W): 8x8 -> 1 product | 4x4 -> 2 products (ST: summed, SA: 2 lanes)
    //              8x4 -> a*wL, a*wH (SA) | 4x8 -> aL*w, aH*w (SA); mixed always SA
    assign uio_out = {sat_hi, sat_lo, 6'b0};
    assign uio_oe  = 8'b1100_0000;

    wire [2:0] cmd      = uio_in[2:0];
    wire [1:0] byte_sel = uio_in[4:3];

    reg [7:0]  a_reg;
    reg [31:0] acc;
    reg        sat_hi, sat_lo;
    reg [4:0]  cfg;
    reg [7:0]  ncnt;

    wire a4 = cfg[0], w4 = cfg[1];
    wire both4  = a4 & w4;
    wire mode00 = ~a4 & ~w4;
    wire split  = (a4 ^ w4) | (both4 & cfg[2]);

    // ---- four shared 5x5 signed sub-multipliers (low nibble unsigned iff that operand is 8b)
    wire [3:0] aL = a_reg[3:0], aH = a_reg[7:4], wL = ui_in[3:0], wH = ui_in[7:4];
    wire signed [4:0] aLx = {a4 & aL[3], aL};
    wire signed [4:0] aHx = {aH[3], aH};
    wire signed [4:0] wLx = {w4 & wL[3], wL};
    wire signed [4:0] wHx = {wH[3], wH};
    wire signed [4:0] wLc = both4 ? 5'sd0 : wLx;   // cross terms idle in 4x4
    wire signed [4:0] wHc = both4 ? 5'sd0 : wHx;
    wire signed [9:0] m_ll = aLx * wLx;
    wire signed [9:0] m_hh = aHx * wHx;
    wire signed [9:0] m_hl = aHx * wLc;
    wire signed [9:0] m_lh = aLx * wHc;

    wire signed [10:0] lh11 = m_lh, hl11 = m_hl;
    wire en_lh0 = mode00 | (a4 & ~w4);
    wire en_hl0 = mode00 | (~a4 & w4);
    wire signed [10:0] mix = (en_lh0 ? lh11 : 11'sd0) + (en_hl0 ? hl11 : 11'sd0);

    wire signed [15:0] ll16 = m_ll, hh16 = m_hh, lh16 = m_lh, hl16 = m_hl, mix16 = mix;
    wire signed [15:0] lane0 = ll16 + (mix16 <<< 4) + (mode00 ? (hh16 <<< 8) : 16'sd0);
    wire signed [15:0] hh_l1 = both4 ? hh16 : (hh16 <<< 4);
    wire signed [15:0] x1    = (a4 & ~w4) ? hl16 : ((~a4 & w4) ? lh16 : 16'sd0);
    wire signed [15:0] lane1 = (mode00 ? 16'sd0 : hh_l1) + x1;
    wire signed [15:0] lsum  = lane0 + lane1;

    // ---- split-carry saturating accumulator (one 32b register = 1x32 or 2x16)
    wire [31:0] b      = split ? {lane1, lane0} : {{16{lsum[15]}}, lsum};
    wire [16:0] lo_sum = {1'b0, acc[15:0]} + {1'b0, b[15:0]};
    wire [15:0] hi_sum = acc[31:16] + b[31:16] + (~split & lo_sum[16]);
    wire ovf_hi = (acc[31] == b[31]) & (hi_sum[15] != acc[31]);
    wire ovf_lo = split & (acc[15] == b[15]) & (lo_sum[15] != acc[15]);
    wire [15:0] rail_hi = acc[31] ? 16'h8000 : 16'h7FFF;
    wire [15:0] rail_lo = split ? (acc[15] ? 16'h8000 : 16'h7FFF)
                                : (acc[31] ? 16'h0000 : 16'hFFFF);
    wire [15:0] hi_n = ovf_hi ? rail_hi : hi_sum;
    wire [15:0] lo_n = (split ? ovf_lo : ovf_hi) ? rail_lo : lo_sum[15:0];

    // ---- profiling: MAC whose 8b operands would all have fit in int4
    wire a_nar = (a_reg[7:4] == {4{a_reg[3]}});
    wire w_nar = (wH == {4{wL[3]}});
    wire narrow_hit = ~both4 & (a4 | a_nar) & (w4 | w_nar);

    wire [31:0] asr = {acc[31], acc[31:17], split ? acc[15] : acc[16], acc[15:1]};

    always @(posedge clk) begin
        if (!rst_n) begin
            a_reg <= 8'd0; acc <= 32'd0; sat_hi <= 1'b0; sat_lo <= 1'b0;
            cfg <= 5'd0; ncnt <= 8'd0;
        end else if (ena) begin
            case (cmd)
                3'b000: a_reg <= ui_in;
                3'b001: begin
                    acc    <= {hi_n, lo_n};
                    sat_hi <= sat_hi | ovf_hi;
                    sat_lo <= sat_lo | ovf_lo;
                    if (narrow_hit && ncnt != 8'hFF) ncnt <= ncnt + 8'd1;
                end
                3'b010: begin acc <= 32'd0; sat_hi <= 1'b0; sat_lo <= 1'b0; end
                3'b011: begin sat_hi <= 1'b0; sat_lo <= 1'b0; ncnt <= 8'd0; end
                3'b100: cfg <= ui_in[4:0];
                3'b101: acc <= asr;
                default: ;
            endcase
        end
    end

    // ---- readout: raw byte | int8-saturated lane | narrow counter
    reg [7:0] raw;
    always @(*) case (byte_sel)
        2'b00: raw = acc[7:0];
        2'b01: raw = acc[15:8];
        2'b10: raw = acc[23:16];
        default: raw = acc[31:24];
    endcase
    wire [15:0] v_lo = (split & byte_sel[0]) ? acc[31:16] : acc[15:0];
    wire [15:0] v_hi = split ? {16{v_lo[15]}} : acc[31:16];
    wire [24:0] top  = {v_hi, v_lo[15:7]};
    wire fits = (&top) | ~(|top);
    wire [7:0] clamp8 = fits ? v_lo[7:0] : (v_hi[15] ? 8'h80 : 8'h7F);
    assign uo_out = cfg[4] ? ncnt : (cfg[3] ? clamp8 : raw);

    wire _unused = &{uio_in[7:5], 1'b0};
endmodule
`default_nettype wire
