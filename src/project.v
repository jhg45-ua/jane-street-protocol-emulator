/*
 * Copyright (c) 2024 Your Name
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// =============================================================================
// Proyecto:     Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L, 8x4)
// Módulo:       project.v (top: tt_um_jhg45_ua_proto_emu)
// Descripción:  Top-level del ASIC: sincronizadores 2-FF, IMEM 32x16, FIFOs, host y núcleo
// Reloj/Reset:  clk (flanco subida) | rst_n (activo bajo, síncrono)
// =============================================================================

module tt_um_jhg45_ua_proto_emu (
    input  wire [7:0] ui_in,    // Entradas dedicadas (interfaz host)
    output wire [7:0] uo_out,   // Salidas dedicadas (protocolo o cabeza de RX_FIFO)
    input  wire [7:0] uio_in,   // Bidireccionales: entrada (protocolos)
    output wire [7:0] uio_out,  // Bidireccionales: salida (protocolos)
    output wire [7:0] uio_oe,   // Bidireccionales: habilitación (1=salida, 0=Hi-Z)
    input  wire       ena,      // Siempre 1 cuando el diseño está activo
    input  wire       clk,      // Reloj del sistema (hasta 50 MHz)
    input  wire       rst_n     // Reset síncrono activo bajo
);

  // Cables internos entre host_interface, IMEM, FIFOs y proto_core
  wire        effective_run;
  wire        imem_we;
  wire [ 4:0] imem_waddr;
  wire [15:0] imem_wdata;
  wire [15:0] bist_instr;
  wire [ 4:0] core_pc;
  wire [ 7:0] core_uo_out;

  wire        tx_push;
  wire [ 7:0] tx_din;
  wire        tx_pop;
  wire [ 7:0] tx_dout;
  wire        tx_full;
  wire        tx_empty;

  wire        rx_push;
  wire [ 7:0] rx_din;
  wire        rx_pop;
  wire [ 7:0] rx_dout;
  wire        rx_full;
  wire        rx_empty;

  // Sincronizadores 2-FF para todas las entradas externas asíncronas (32 FF)
  reg  [ 7:0] ui_sync1;
  reg  [ 7:0] ui_sync2;
  reg  [ 7:0] uio_sync1;
  reg  [ 7:0] uio_sync2;

  always @(posedge clk) begin
    if (!rst_n) begin
      ui_sync1  <= 8'h00;
      ui_sync2  <= 8'h00;
      uio_sync1 <= 8'h00;
      uio_sync2 <= 8'h00;
    end else begin
      ui_sync1  <= ui_in;
      ui_sync2  <= ui_sync1;
      uio_sync1 <= uio_in;
      uio_sync2 <= uio_sync1;
    end
  end

  // Memoria de instrucciones 32x16 bits en flip-flops (512 FF)
  reg [15:0] imem[0:31];
  integer i;

  always @(posedge clk) begin
    if (!rst_n) begin
      for (i = 0; i < 32; i = i + 1) begin
        imem[i] <= 16'h0000;
      end
    end else if (imem_we) begin
      imem[imem_waddr] <= imem_wdata;
    end
  end

  // Selección de instrucción: micro-ROM BIST si BIST_EN=1, si no IMEM[PC]
  wire [15:0] core_instr = ui_sync2[5] ? bist_instr : imem[core_pc];

  // 1. Interfaz host por nibbles + alimentador y micro-ROM BIST
  host_interface u_host (
      .clk          (clk),
      .rst_n        (rst_n),
      .ui_sync2     (ui_sync2),
      .tx_full      (tx_full),
      .rx_empty     (rx_empty),
      .bist_pc      (core_pc[2:0]),
      .effective_run(effective_run),
      .imem_we      (imem_we),
      .imem_waddr   (imem_waddr),
      .imem_wdata   (imem_wdata),
      .tx_push      (tx_push),
      .tx_data      (tx_din),
      .rx_pop       (rx_pop),
      .bist_instr   (bist_instr)
  );

  // 2. TX_FIFO: el host (o BIST) empuja bytes; proto_core los extrae con PULL
  fifo_sync u_tx_fifo (
      .clk  (clk),
      .rst_n(rst_n),
      .push (tx_push),
      .din  (tx_din),
      .pop  (tx_pop),
      .dout (tx_dout),
      .full (tx_full),
      .empty(tx_empty)
  );

  // 3. RX_FIFO: proto_core empuja bytes con PUSH; el host los extrae con RX_POP
  fifo_sync u_rx_fifo (
      .clk  (clk),
      .rst_n(rst_n),
      .push (rx_push),
      .din  (rx_din),
      .pop  (rx_pop),
      .dout (rx_dout),
      .full (rx_full),
      .empty(rx_empty)
  );

  // 4. Micro-núcleo reprogramable de ciclo exacto
  proto_core u_core (
      .clk     (clk),
      .rst_n   (rst_n),
      .run_en  (effective_run),
      .instr   (core_instr),
      .uio_in  (uio_sync2),
      .tx_data (tx_dout),
      .tx_empty(tx_empty),
      .tx_pop  (tx_pop),
      .rx_data (rx_din),
      .rx_full (rx_full),
      .rx_push (rx_push),
      .pc      (core_pc),
      .uo_out  (core_uo_out),
      .uio_out (uio_out),
      .uio_oe  (uio_oe)
  );

  // Mux combinacional de salida: pausado (RUN_EN=0 y BIST_EN=0) expone cabeza de RX_FIFO
  assign uo_out = effective_run ? core_uo_out : rx_dout;

  // Entrada de potencia de Tiny Tapeout no usada en lógica (evita warning de lint)
  wire _unused = &{ena, 1'b0};

endmodule
