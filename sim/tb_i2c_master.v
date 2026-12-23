// =============================================================================
// Testbench   : tb_i2c_master
// Description : System-level testbench for i2c_master with a realistic
//               behavioral I2C Sensor Slave Model (7-bit addr = 7'h68,
//               256-byte internal register bank, e.g., MPU6050-like sensor).
//
//               Test Cases:
//                 1. Read pre-loaded WHO_AM_I register (0x75 -> 0x68)
//                 2. Write 0xAB to reg 0x1B, then Read back & verify
//                 3. Multi-register Write/Read-back (0x1C=0x55, 0x1D=0xF0)
//                 4. NACK Error detection on wrong Slave Address (7'h50)
//                 5. Clean recovery: Read reg 0x1B again after NACK error
// =============================================================================
`timescale 1ns / 1ps

module tb_i2c_master;

    localparam integer CLK_FREQ   = 125_000_000;
    localparam integer I2C_FREQ   = 100_000;
    localparam integer CLK_PERIOD = 8; // 125 MHz -> 8 ns
    localparam [6:0]   SLAVE_ADDR = 7'h68;

    reg        r_clk;
    reg        r_rst_n;
    reg        r_start;
    reg        r_rw;
    reg  [6:0] r_slave_addr;
    reg  [7:0] r_reg_addr;
    reg  [7:0] r_tx_data;

    wire [7:0] w_rx_data;
    wire       w_busy;
    wire       w_done;
    wire       w_ack_error;

    // Open-drain I2C bus with external pull-up resistors
    wire io_scl;
    wire io_sda;
    pullup (io_scl);
    pullup (io_sda);

    // -------------------------------------------------------------------------
    // DUT: i2c_master
    // -------------------------------------------------------------------------
    i2c_master #(
        .CLK_FREQ (CLK_FREQ),
        .I2C_FREQ (I2C_FREQ)
    ) u_dut (
        .i_clk        (r_clk),
        .i_rst_n      (r_rst_n),
        .i_start      (r_start),
        .i_rw         (r_rw),
        .i_slave_addr (r_slave_addr),
        .i_reg_addr   (r_reg_addr),
        .i_tx_data    (r_tx_data),
        .o_rx_data    (w_rx_data),
        .o_busy       (w_busy),
        .o_done       (w_done),
        .o_ack_error  (w_ack_error),
        .io_scl       (io_scl),
        .io_sda       (io_sda)
    );

    // -------------------------------------------------------------------------
    // Behavioral Virtual I2C Sensor Slave Model (Addr = 7'h68)
    // -------------------------------------------------------------------------
    localparam [2:0] SLV_IDLE     = 3'd0;
    localparam [2:0] SLV_ADDR     = 3'd1;
    localparam [2:0] SLV_ADDR_ACK = 3'd2;
    localparam [2:0] SLV_REG_ADDR = 3'd3;
    localparam [2:0] SLV_REG_ACK  = 3'd4;
    localparam [2:0] SLV_RX_DATA  = 3'd5;
    localparam [2:0] SLV_RX_ACK   = 3'd6;
    localparam [2:0] SLV_TX_DATA  = 3'd7;

    reg [7:0] slv_regs [0:255];
    reg [2:0] slv_state;
    reg [3:0] slv_bit_cnt;
    reg [7:0] slv_shift;
    reg [7:0] slv_reg_ptr;
    reg       slv_rw;
    reg       slv_sda_oe; // 1: drive SDA LOW, 0: release
    reg       slv_tx_wait_ack;

    assign io_sda = slv_sda_oe ? 1'b0 : 1'bz;

    integer k;
    initial begin
        for (k = 0; k < 256; k = k + 1) slv_regs[k] = 8'h00;
        slv_regs[8'h75] = 8'h68; // WHO_AM_I register (like MPU6050)
        slv_state       = SLV_IDLE;
        slv_bit_cnt     = 4'd0;
        slv_shift       = 8'h00;
        slv_reg_ptr     = 8'h00;
        slv_rw          = 1'b0;
        slv_sda_oe      = 1'b0;
        slv_tx_wait_ack = 1'b0;
    end

    // Detect START / Repeated START (SDA falling while SCL == 1)
    always @(negedge io_sda) begin
        if (io_scl === 1'b1) begin
            slv_state       <= SLV_ADDR;
            slv_bit_cnt     <= 4'd0;
            slv_shift       <= 8'h00;
            slv_sda_oe      <= 1'b0;
            slv_tx_wait_ack <= 1'b0;
        end
    end

    // Detect STOP (SDA rising while SCL == 1)
    always @(posedge io_sda) begin
        if (io_scl === 1'b1) begin
            slv_state       <= SLV_IDLE;
            slv_sda_oe      <= 1'b0;
            slv_tx_wait_ack <= 1'b0;
        end
    end

    // Sample SDA on SCL rising edge
    always @(posedge io_scl) begin
        case (slv_state)
            SLV_ADDR: begin
                slv_shift   <= {slv_shift[6:0], io_sda};
                slv_bit_cnt <= slv_bit_cnt + 4'd1;
            end
            SLV_REG_ADDR: begin
                slv_shift   <= {slv_shift[6:0], io_sda};
                slv_bit_cnt <= slv_bit_cnt + 4'd1;
            end
            SLV_RX_DATA: begin
                slv_shift   <= {slv_shift[6:0], io_sda};
                slv_bit_cnt <= slv_bit_cnt + 4'd1;
            end
            SLV_TX_DATA: begin
                if (slv_tx_wait_ack) begin
                    // Master ACK/NACK received on 9th rising edge
                    slv_tx_wait_ack <= 1'b0;
                    if (io_sda === 1'b1) begin
                        // Master sent NACK -> stop transmitting
                        slv_state <= SLV_IDLE;
                    end
                end
            end
            default: ;
        endcase
    end

    // Drive SDA (ACK or TX data) on SCL falling edge
    always @(negedge io_scl) begin
        case (slv_state)
            SLV_ADDR: begin
                if (slv_bit_cnt == 4'd8) begin
                    if (slv_shift[7:1] == SLAVE_ADDR) begin
                        slv_rw     <= slv_shift[0];
                        slv_sda_oe <= 1'b1; // Drive ACK (0)
                        slv_state  <= SLV_ADDR_ACK;
                    end else begin
                        // Address mismatch -> leave SDA released (NACK)
                        slv_sda_oe <= 1'b0;
                        slv_state  <= SLV_IDLE;
                    end
                end
            end

            SLV_ADDR_ACK: begin
                slv_bit_cnt <= 4'd0;
                if (slv_rw == 1'b0) begin
                    // Write mode: receive register address next
                    slv_sda_oe <= 1'b0;
                    slv_state  <= SLV_REG_ADDR;
                end else begin
                    // Read mode: load register data and drive MSB immediately
                    slv_shift       <= slv_regs[slv_reg_ptr];
                    slv_sda_oe      <= ~slv_regs[slv_reg_ptr][7];
                    slv_bit_cnt     <= 4'd1;
                    slv_tx_wait_ack <= 1'b0;
                    slv_state       <= SLV_TX_DATA;
                end
            end

            SLV_REG_ADDR: begin
                if (slv_bit_cnt == 4'd8) begin
                    slv_reg_ptr <= slv_shift;
                    slv_sda_oe  <= 1'b1; // Drive ACK (0)
                    slv_state   <= SLV_REG_ACK;
                end
            end

            SLV_REG_ACK: begin
                slv_sda_oe  <= 1'b0;
                slv_bit_cnt <= 4'd0;
                slv_state   <= SLV_RX_DATA;
            end

            SLV_RX_DATA: begin
                if (slv_bit_cnt == 4'd8) begin
                    slv_regs[slv_reg_ptr] <= slv_shift;
                    slv_sda_oe            <= 1'b1; // Drive ACK (0)
                    slv_state             <= SLV_RX_ACK;
                end
            end

            SLV_RX_ACK: begin
                slv_sda_oe  <= 1'b0;
                slv_bit_cnt <= 4'd0;
                slv_state   <= SLV_IDLE;
            end

            SLV_TX_DATA: begin
                if (slv_bit_cnt < 4'd8) begin
                    slv_sda_oe  <= ~slv_shift[7 - slv_bit_cnt];
                    slv_bit_cnt <= slv_bit_cnt + 4'd1;
                end else begin
                    // 8 bits sent -> release SDA for Master ACK/NACK
                    slv_sda_oe      <= 1'b0;
                    slv_tx_wait_ack <= 1'b1;
                end
            end

            default: begin
                slv_sda_oe <= 1'b0;
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // 125 MHz System Clock & Test Sequence
    // -------------------------------------------------------------------------
    initial r_clk = 1'b0;
    always #(CLK_PERIOD / 2) r_clk = ~r_clk;

    integer err_cnt;

    task automatic i2c_write(
        input [6:0] s_addr,
        input [7:0] reg_a,
        input [7:0] data
    );
        begin
            @(negedge r_clk);
            r_rw         = 1'b0;
            r_slave_addr = s_addr;
            r_reg_addr   = reg_a;
            r_tx_data    = data;
            r_start      = 1'b1;
            @(negedge r_clk);
            r_start      = 1'b0;
            @(posedge w_done);
            @(negedge r_clk);
        end
    endtask

    task automatic i2c_read(
        input  [6:0] s_addr,
        input  [7:0] reg_a,
        output [7:0] data
    );
        begin
            @(negedge r_clk);
            r_rw         = 1'b1;
            r_slave_addr = s_addr;
            r_reg_addr   = reg_a;
            r_tx_data    = 8'h00;
            r_start      = 1'b1;
            @(negedge r_clk);
            r_start      = 1'b0;
            @(posedge w_done);
            @(negedge r_clk);
            data = w_rx_data;
        end
    endtask

    reg [7:0] rd_val;

    initial begin
        err_cnt      = 0;
        r_rst_n      = 1'b0;
        r_start      = 1'b0;
        r_rw         = 1'b0;
        r_slave_addr = 7'd0;
        r_reg_addr   = 8'd0;
        r_tx_data    = 8'd0;

        repeat (10) @(posedge r_clk);
        r_rst_n = 1'b1;
        repeat (5) @(posedge r_clk);

        // -----------------------------------------------------------------
        // Test 1: Read WHO_AM_I (reg 0x75 -> expect w_rx_data == 8'h68, w_ack_error == 0)
        // -----------------------------------------------------------------
        i2c_read(SLAVE_ADDR, 8'h75, rd_val);
        if (rd_val !== 8'h68 || w_ack_error !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 2: Write 0xAB to reg 0x1B, then Read back (expect w_rx_data == 8'hAB)
        // -----------------------------------------------------------------
        i2c_write(SLAVE_ADDR, 8'h1B, 8'hAB);
        if (w_ack_error !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end
        i2c_read(SLAVE_ADDR, 8'h1B, rd_val);
        if (rd_val !== 8'hAB || w_ack_error !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 3: Multi-register Write & Read-back (0x1C=0x55, 0x1D=0xF0)
        // -----------------------------------------------------------------
        i2c_write(SLAVE_ADDR, 8'h1C, 8'h55);
        i2c_write(SLAVE_ADDR, 8'h1D, 8'hF0);

        i2c_read(SLAVE_ADDR, 8'h1C, rd_val);
        if (rd_val !== 8'h55 || w_ack_error !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end
        i2c_read(SLAVE_ADDR, 8'h1D, rd_val);
        if (rd_val !== 8'hF0 || w_ack_error !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 4: NACK Error on wrong Slave Address 7'h50 (expect w_ack_error == 1, bus idle)
        // -----------------------------------------------------------------
        i2c_write(7'h50, 8'h00, 8'hFF);
        if (w_ack_error !== 1'b1 || io_scl !== 1'b1 || io_sda !== 1'b1) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 5: Clean recovery after NACK (read reg 0x1B -> expect 8'hAB, w_ack_error == 0)
        // -----------------------------------------------------------------
        i2c_read(SLAVE_ADDR, 8'h1B, rd_val);
        if (rd_val !== 8'hAB || w_ack_error !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end

        // Check err_cnt == 0 in waveform
        $finish;
    end

endmodule
