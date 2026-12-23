// =============================================================================
// Module      : i2c_clk_gen
// Description : 4-phase quarter-bit tick generator for I2C Master
//               Generates a 1-clock pulse (o_tick_4x) every 1/4 I2C bit period
//               so downstream logic can drive 4 phases (0%, 25%, 50%, 75%).
//
//               Default: 125 MHz -> 100 kHz I2C (4x = 400 kHz)
//               Ceiling division ensures actual SCL <= I2C_FREQ:
//                 QUARTER_DIV = ceil(125_000_000 / 400_000) = 313
//                 Actual SCL  = 125_000_000 / (313 * 4) = 99.84 kHz (-0.16%)
// =============================================================================
`timescale 1ns / 1ps

module i2c_clk_gen #(
    parameter integer CLK_FREQ = 125_000_000,
    parameter integer I2C_FREQ = 100_000
) (
    input  wire i_clk,
    input  wire i_rst_n,
    input  wire i_en,       // 1: count & generate ticks, 0: reset counter (idle)
    output reg  o_tick_4x   // 1-clock pulse every 1/4 I2C bit period
);

    // Ceiling division so actual SCL never exceeds I2C_FREQ spec
    localparam integer QUARTER_DIV = (CLK_FREQ + (I2C_FREQ * 4) - 1) / (I2C_FREQ * 4);
    localparam integer CNT_WIDTH   = (QUARTER_DIV > 1) ? $clog2(QUARTER_DIV) : 1;

    reg [CNT_WIDTH-1:0] r_cnt;

    always @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            r_cnt     <= {CNT_WIDTH{1'b0}};
            o_tick_4x <= 1'b0;
        end else if (!i_en) begin
            r_cnt     <= {CNT_WIDTH{1'b0}};
            o_tick_4x <= 1'b0;
        end else begin
            if (r_cnt == QUARTER_DIV - 1) begin
                r_cnt     <= {CNT_WIDTH{1'b0}};
                o_tick_4x <= 1'b1;
            end else begin
                r_cnt     <= r_cnt + 1'b1;
                o_tick_4x <= 1'b0;
            end
        end
    end

endmodule
