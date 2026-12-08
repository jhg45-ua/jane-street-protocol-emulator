`default_nettype none

// =============================================================================
// Proyecto:     Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L, 8x4)
// Módulo:       host_interface.v
// Descripción:  Interfaz host por nibbles (carga IMEM/TX, pop RX) y control/ROM BIST
// Reloj/Reset:  clk (flanco subida) | rst_n (activo bajo, síncrono)
// =============================================================================

module host_interface (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [ 7:0] ui_sync2,
    input  wire        tx_full,
    input  wire        rx_empty,
    input  wire [ 2:0] bist_pc,
    output wire        effective_run,
    output wire        imem_we,
    output wire [ 4:0] imem_waddr,
    output wire [15:0] imem_wdata,
    output wire        tx_push,
    output wire [ 7:0] tx_data,
    output wire        rx_pop,
    output reg  [15:0] bist_instr
);

  // Decodificación de entradas sincronizadas (ver model/isa.py)
  wire        wr_stb = ui_sync2[7];
  wire        run_en = ui_sync2[6];
  wire        bist_en = ui_sync2[5];
  wire        rx_pop_in = ui_sync2[4];
  wire [ 3:0] host_nib = ui_sync2[3:0];

  // Registros internos (24 flip-flops en total)
  reg         wr_stb_prev;
  reg         rx_pop_prev;
  reg         run_en_prev;
  reg  [ 4:0] imem_addr;
  reg  [ 1:0] nib_cnt;
  reg  [11:0] nib_shift;
  reg  [ 1:0] bist_idx;

  // Detectores de flanco y cambio de modo
  wire        wr_rising = wr_stb && !wr_stb_prev;
  wire        rx_pop_rising = rx_pop_in && !rx_pop_prev;
  wire        run_en_changed = (run_en != run_en_prev);
  wire [ 1:0] eff_nib_cnt = run_en_changed ? 2'd0 : nib_cnt;

  assign effective_run = run_en || bist_en;

  // Byte actual del alimentador BIST ("O", "K", "\n")
  reg [7:0] bist_byte;
  always @(*) begin
    case (bist_idx)
      2'd0:    bist_byte = 8'h4F;  // 'O'
      2'd1:    bist_byte = 8'h4B;  // 'K'
      2'd2:    bist_byte = 8'h0A;  // '\n'
      default: bist_byte = 8'h00;
    endcase
  end

  // Micro-ROM BIST (8 instrucciones = BIST_PROGRAM en model/isa.py)
  always @(*) begin
    case (bist_pc)
      3'd0:    bist_instr = 16'h3020;  // PIN  SET, 0      [0]
      3'd1:    bist_instr = 16'h6000;  // PULL BLOCK       [0]
      3'd2:    bist_instr = 16'h2007;  // SET  X, 7        [0]
      3'd3:    bist_instr = 16'h3180;  // PIN  CLR, 0      [3]
      3'd4:    bist_instr = 16'h4100;  // OUT  LSB_PIN, 0  [2]
      3'd5:    bist_instr = 16'h0024;  // JMP  X_NZ, 4     [0]
      3'd6:    bist_instr = 16'h31A0;  // PIN  SET, 0      [3]
      3'd7:    bist_instr = 16'h0001;  // JMP  ALWAYS, 1   [0]
      default: bist_instr = 16'h0000;
    endcase
  end

  // Handshakes combinacionales (bloqueados durante reset)
  wire bist_push = rst_n && bist_en && (bist_idx < 2'd3) && !tx_full;
  wire host_tx_push = rst_n && !bist_en && run_en && wr_rising && (eff_nib_cnt != 2'd0) && !tx_full;

  assign tx_push    = bist_push || host_tx_push;
  assign tx_data    = bist_en ? bist_byte : {nib_shift[3:0], host_nib};
  assign rx_pop     = rst_n && !bist_en && !run_en && rx_pop_rising && !rx_empty;

  assign imem_we    = rst_n && !bist_en && !run_en && wr_rising && (eff_nib_cnt == 2'd3);
  assign imem_waddr = imem_addr;
  assign imem_wdata = {nib_shift, host_nib};

  // Lógica secuencial: reset síncrono y actualización en flanco de subida
  always @(posedge clk) begin
    if (!rst_n) begin
      wr_stb_prev <= 1'b0;
      rx_pop_prev <= 1'b0;
      run_en_prev <= 1'b0;
      imem_addr   <= 5'd0;
      nib_cnt     <= 2'd0;
      nib_shift   <= 12'd0;
      bist_idx    <= 2'd0;
    end else begin
      // Historial para detectores de flanco / cambio de modo
      wr_stb_prev <= wr_stb;
      rx_pop_prev <= rx_pop_in;
      run_en_prev <= run_en;

      if (bist_en) begin
        nib_cnt <= 2'd0;
        if ((bist_idx < 2'd3) && !tx_full) begin
          bist_idx <= bist_idx + 2'd1;
        end
      end else if (run_en) begin
        if (wr_rising) begin
          if (eff_nib_cnt == 2'd0) begin
            nib_shift <= {8'd0, host_nib};
            nib_cnt   <= 2'd1;
          end else begin
            nib_cnt <= 2'd0;
          end
        end else begin
          nib_cnt <= eff_nib_cnt;
        end
      end else begin
        if (wr_rising) begin
          nib_shift <= {nib_shift[7:0], host_nib};
          if (eff_nib_cnt == 2'd3) begin
            imem_addr <= imem_addr + 5'd1;
            nib_cnt   <= 2'd0;
          end else begin
            nib_cnt <= eff_nib_cnt + 2'd1;
          end
        end else begin
          nib_cnt <= eff_nib_cnt;
        end
      end
    end
  end

endmodule
