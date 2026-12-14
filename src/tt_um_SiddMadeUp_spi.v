/*
 * Copyright (c) 2026 Siddhartha
 * SPDX-License-Identifier: Apache-2.0
 *
 * SPI master/slave with a 16-byte transmit FIFO and a 16-byte receive FIFO.
 *
 *   ui_in    byte to send (PUSH), or the configuration (CFG)
 *   uo_out   oldest received byte (SEL=0), or the status byte (SEL=1)
 *   uio[0]   CS_n   uio[1] MOSI   uio[2] MISO   uio[3] SCK   (TT SPI Pmod order)
 *   uio[4]   PUSH   uio[5] POP    uio[6] CFG    uio[7] SEL
 */
`default_nettype none

module tt_um_SiddMadeUp_spi (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,      // always 1 when powered, so you can ignore it
    input  wire       clk,      // clock (50 MHz)
    input  wire       rst_n     // active-low reset
);

    // ---- two flip-flops on every input that comes from outside ----
    reg [7:0] uio_meta, uio_sync;
    reg [2:0] strobe_prev;      // PUSH, POP, CFG

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            uio_meta    <= 8'h01;   // CS_n idles high
            uio_sync    <= 8'h01;
            strobe_prev <= 3'b000;
        end else begin
            uio_meta    <= uio_in;
            uio_sync    <= uio_meta;
            strobe_prev <= uio_sync[6:4];
        end
    end

    wire push_rise = uio_sync[4] & ~strobe_prev[0];
    wire pop_rise  = uio_sync[5] & ~strobe_prev[1];
    wire cfg_rise  = uio_sync[6] & ~strobe_prev[2];
    wire sel       = uio_sync[7];

    // ---- configuration register ----
    // ui_in[0] = 1 master, [1] = CPOL, [2] = CPHA, [5:4] = master speed
    reg       master, cpol, cpha;
    reg [1:0] speed;
    wire      busy;
    wire      cfg_load = cfg_rise & ~busy;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            master <= 1'b0;     // start as slave: every bus pin is an input
            cpol   <= 1'b0;
            cpha   <= 1'b0;
            speed  <= 2'd0;
        end else if (cfg_load) begin
            master <= ui_in[0];
            cpol   <= ui_in[1];
            cpha   <= ui_in[2];
            speed  <= ui_in[5:4];
        end
    end

    // ---- FIFOs ----
    wire [7:0] tx_data, rx_data, rx_head;
    wire       tx_empty, tx_full, tx_pop;
    wire       rx_empty, rx_full, rx_push;

    fifo #(.W(8), .DEPTH_LOG2(4)) u_tx_fifo (
        .clk (clk), .rst_n (rst_n),
        .push (push_rise), .din (ui_in),
        .pop (tx_pop), .dout (tx_data),
        .empty (tx_empty), .full (tx_full)
    );

    fifo #(.W(8), .DEPTH_LOG2(4)) u_rx_fifo (
        .clk (clk), .rst_n (rst_n),
        .push (rx_push), .din (rx_data),
        .pop (pop_rise), .dout (rx_head),
        .empty (rx_empty), .full (rx_full)
    );

    reg rx_overflow;            // a received byte was dropped; CFG clears it
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                  rx_overflow <= 1'b0;
        else if (rx_push && rx_full) rx_overflow <= 1'b1;
        else if (cfg_load)           rx_overflow <= 1'b0;
    end

    // ---- SPI engine ----
    wire sck_out, cs_n_out, sdo;

    spi_core u_spi (
        .clk (clk), .rst_n (rst_n),
        .master (master), .cpol (cpol), .cpha (cpha), .speed (speed),
        .tx_data (tx_data), .tx_empty (tx_empty), .tx_pop (tx_pop),
        .rx_data (rx_data), .rx_push (rx_push),
        .sck_in (uio_sync[3]), .cs_n_in (uio_sync[0]),
        .mosi_in (uio_sync[1]), .miso_in (uio_sync[2]),
        .sck_out (sck_out), .cs_n_out (cs_n_out), .sdo (sdo), .busy (busy)
    );

    // ---- pins ----
    wire miso_drive = ~master & ~uio_sync[0];   // slave drives MISO only when selected

    assign uio_out = {4'b0000, sck_out, sdo, sdo, cs_n_out};
    assign uio_oe  = {4'b0000, master, miso_drive, master, master};

    wire [7:0] status = {1'b0, master, rx_overflow, tx_full,
                         ~tx_empty, rx_full, ~rx_empty, busy};

    assign uo_out = sel ? status : (rx_empty ? 8'h00 : rx_head);

    wire _unused = &{ena, 1'b0};

endmodule
