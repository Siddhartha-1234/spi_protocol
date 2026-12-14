/*
 * Copyright (c) 2026 Siddhartha
 * SPDX-License-Identifier: Apache-2.0
 *
 * SPI engine that can be the master or the slave, in modes 0-3, MSB first.
 *
 *   "leading" edge  = SCK leaving its idle level (CPOL)
 *   "trailing" edge = SCK returning to it
 *   CPHA=0: sample on leading edges, change data on trailing edges
 *   CPHA=1: change data on leading edges, sample on trailing edges
 */
`default_nettype none

module spi_core (
    input  wire       clk,
    input  wire       rst_n,
    // configuration (only changed while idle)
    input  wire       master,
    input  wire       cpol,
    input  wire       cpha,
    input  wire [1:0] speed,      // master SCK half period = 8 << speed clocks
    // transmit FIFO
    input  wire [7:0] tx_data,
    input  wire       tx_empty,
    output reg        tx_pop,
    // receive FIFO
    output reg  [7:0] rx_data,
    output reg        rx_push,
    // SPI wires (inputs already synchronised)
    input  wire       sck_in,
    input  wire       cs_n_in,
    input  wire       mosi_in,
    input  wire       miso_in,
    output reg        sck_out,
    output reg        cs_n_out,
    output wire       sdo,        // MOSI as master, MISO as slave
    output wire       busy
);

    localparam [1:0] M_IDLE = 2'd0;   // CS high, waiting for data
    localparam [1:0] M_RUN  = 2'd1;   // toggling SCK
    localparam [1:0] M_NEXT = 2'd2;   // half period after a byte, CS still low
    localparam [1:0] M_GAP  = 2'd3;   // half period with CS high

    reg [1:0] state;
    reg [5:0] half_cnt;
    reg [2:0] bit_cnt;       // bits already sampled in this byte
    reg       trailing;      // master: the next SCK edge is a trailing edge
    reg [7:0] tx_shift;
    reg [6:0] rx_shift;
    reg       sck_prev;
    reg       cs_prev;
    reg       from_fifo;     // slave: tx_shift holds a byte not yet popped

    wire [5:0] half_last = (6'd8 << speed) - 6'd1;   // 7, 15, 31, 63
    wire       tick      = (half_cnt == half_last);

    // slave edge detection
    wire sck_edge     = (sck_in != sck_prev);
    wire sck_leading  = sck_edge && (sck_in != cpol);
    wire sck_trailing = sck_edge && (sck_in == cpol);
    wire s_sample     = cpha ? sck_trailing : sck_leading;
    wire s_shift      = cpha ? sck_leading  : sck_trailing;

    // master: is the edge we are about to make a sampling edge?
    wire m_sample = (trailing == cpha);

    assign sdo  = tx_shift[7];
    assign busy = master ? (state != M_IDLE) : ~cs_n_in;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= M_IDLE;
            half_cnt  <= 6'd0;
            bit_cnt   <= 3'd0;
            trailing  <= 1'b0;
            tx_shift  <= 8'd0;
            rx_shift  <= 7'd0;
            rx_data   <= 8'd0;
            rx_push   <= 1'b0;
            tx_pop    <= 1'b0;
            sck_out   <= 1'b0;
            cs_n_out  <= 1'b1;
            sck_prev  <= 1'b0;
            cs_prev   <= 1'b1;
            from_fifo <= 1'b0;
        end else begin
            tx_pop   <= 1'b0;
            rx_push  <= 1'b0;
            sck_prev <= sck_in;
            cs_prev  <= cs_n_in;

            if (master) begin
                // ---------------- master ----------------
                half_cnt <= (state == M_IDLE || tick) ? 6'd0 : half_cnt + 6'd1;

                case (state)
                    M_IDLE: begin
                        sck_out  <= cpol;
                        cs_n_out <= 1'b1;
                        bit_cnt  <= 3'd0;
                        trailing <= 1'b0;
                        if (!tx_empty) begin
                            cs_n_out <= 1'b0;
                            tx_shift <= tx_data;
                            tx_pop   <= 1'b1;
                            state    <= M_RUN;
                        end
                    end

                    M_RUN: begin
                        if (tick) begin
                            sck_out  <= ~sck_out;
                            trailing <= ~trailing;
                            if (m_sample) begin
                                rx_shift <= {rx_shift[5:0], miso_in};
                                bit_cnt  <= bit_cnt + 3'd1;
                                if (bit_cnt == 3'd7) begin
                                    rx_data <= {rx_shift, miso_in};
                                    rx_push <= 1'b1;
                                end
                            end else if (bit_cnt != 3'd0) begin
                                tx_shift <= {tx_shift[6:0], 1'b0};
                            end
                            // the 16th edge ends the byte
                            if (trailing && bit_cnt == (cpha ? 3'd7 : 3'd0))
                                state <= M_NEXT;
                        end
                    end

                    M_NEXT: begin
                        if (tick) begin
                            if (!tx_empty) begin    // keep CS low: burst
                                tx_shift <= tx_data;
                                tx_pop   <= 1'b1;
                                state    <= M_RUN;
                            end else begin
                                cs_n_out <= 1'b1;
                                state    <= M_GAP;
                            end
                        end
                    end

                    M_GAP: begin
                        if (tick) state <= M_IDLE;
                    end
                endcase
            end else begin
                // ---------------- slave ----------------
                state    <= M_IDLE;
                half_cnt <= 6'd0;
                sck_out  <= cpol;
                cs_n_out <= 1'b1;

                if (cs_n_in) begin
                    bit_cnt   <= 3'd0;
                    from_fifo <= 1'b0;
                end else if (cs_prev) begin
                    // just selected: CPHA=0 needs the first bit before any edge
                    if (!cpha) begin
                        tx_shift  <= tx_empty ? 8'h00 : tx_data;
                        from_fifo <= ~tx_empty;
                    end
                end else if (s_shift) begin
                    if (bit_cnt == 3'd0) begin      // start of the next byte
                        tx_shift  <= tx_empty ? 8'h00 : tx_data;
                        from_fifo <= ~tx_empty;
                    end else begin
                        tx_shift <= {tx_shift[6:0], 1'b0};
                    end
                end else if (s_sample) begin
                    // pop only once the master really clocks the byte out
                    if (bit_cnt == 3'd0 && from_fifo) begin
                        tx_pop    <= 1'b1;
                        from_fifo <= 1'b0;
                    end
                    rx_shift <= {rx_shift[5:0], mosi_in};
                    bit_cnt  <= bit_cnt + 3'd1;
                    if (bit_cnt == 3'd7) begin
                        rx_data <= {rx_shift, mosi_in};
                        rx_push <= 1'b1;
                    end
                end
            end
        end
    end

endmodule
