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

endmodule
