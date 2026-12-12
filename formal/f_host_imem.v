`default_nettype none

// =============================================================================
// Proyecto:     Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L, 8x4)
// Módulo:       f_host_imem.v
// Descripción:  Wrapper formal SBY para host_interface.v (carga íntegra de IMEM, protección RUN/BIST y no-deadlock)
// Reloj/Reset:  clk (flanco subida) | rst_n (activo bajo, síncrono)
// =============================================================================

module f_host_imem (
    input wire       clk,
    input wire       rst_n,
    input wire [7:0] ui_sync2,
    input wire       tx_full,
    input wire       rx_empty,
    input wire [2:0] bist_pc,
    input wire [4:0] f_watch_addr
);

  wire        effective_run;
  wire        imem_we;
  wire [ 4:0] imem_waddr;
  wire [15:0] imem_wdata;
  wire        tx_push;
  wire [ 7:0] tx_data;
  wire        rx_pop;
  wire [15:0] bist_instr;

  host_interface u_dut (
      .clk          (clk),
      .rst_n        (rst_n),
      .ui_sync2     (ui_sync2),
      .tx_full      (tx_full),
      .rx_empty     (rx_empty),
      .bist_pc      (bist_pc),
      .effective_run(effective_run),
      .imem_we      (imem_we),
      .imem_waddr   (imem_waddr),
      .imem_wdata   (imem_wdata),
      .tx_push      (tx_push),
      .tx_data      (tx_data),
      .rx_pop       (rx_pop),
      .bist_instr   (bist_instr)
  );

  // Decodificación de pines sincronizados
  wire       wr_stb    = ui_sync2[7];
  wire       run_en    = ui_sync2[6];
  wire       bist_en   = ui_sync2[5];
  wire       rx_pop_in = ui_sync2[4];
  wire [3:0] host_nib  = ui_sync2[3:0];

  // Modelo de referencia formal (nibbles MSB-first, dirección IMEM, BIST y celda observada)
  reg        f_past_valid = 1'b0;
  reg        f_wr_stb_prev;
  reg        f_rx_pop_prev;
  reg        f_run_en_prev;
  reg [ 4:0] f_imem_addr;
  reg [ 1:0] f_nib_cnt;
  reg [ 3:0] f_nib3;
  reg [ 3:0] f_nib2;
  reg [ 3:0] f_nib1;
  reg [ 3:0] f_tx_hi;
  reg [ 1:0] f_bist_idx;
  reg [15:0] f_imem_watch;

  wire       f_wr_rising    = wr_stb && !f_wr_stb_prev;
  wire       f_rx_rising    = rx_pop_in && !f_rx_pop_prev;
  wire       f_run_changed  = (run_en != f_run_en_prev);
  wire [1:0] f_eff_nib_cnt  = f_run_changed ? 2'd0 : f_nib_cnt;

  reg [7:0] f_bist_expected;
  always @(*) begin
    case (f_bist_idx)
      2'd0:    f_bist_expected = 8'h4F;  // 'O'
      2'd1:    f_bist_expected = 8'h4B;  // 'K'
      2'd2:    f_bist_expected = 8'h0A;  // '\n'
      default: f_bist_expected = 8'h00;
    endcase
  end

  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
  end

  always @(posedge clk) begin
    f_past_valid <= 1'b1;

    // Mantener constante la dirección simbólica observada (cubre las 32 posiciones de IMEM)
    if (f_past_valid) begin
      assume (f_watch_addr == $past(f_watch_addr));
    end

    if (!rst_n) begin
      f_wr_stb_prev <= 1'b0;
      f_rx_pop_prev <= 1'b0;
      f_run_en_prev <= 1'b0;
      f_imem_addr   <= 5'd0;
      f_nib_cnt     <= 2'd0;
      f_nib3        <= 4'd0;
      f_nib2        <= 4'd0;
      f_nib1        <= 4'd0;
      f_tx_hi       <= 4'd0;
      f_bist_idx    <= 2'd0;
      f_imem_watch  <= 16'h0000;
    end else begin
      f_wr_stb_prev <= wr_stb;
      f_rx_pop_prev <= rx_pop_in;
      f_run_en_prev <= run_en;

      if (imem_we && (imem_waddr == f_watch_addr)) begin
        f_imem_watch <= imem_wdata;
      end

      if (bist_en) begin
        f_nib_cnt <= 2'd0;
        if ((f_bist_idx < 2'd3) && !tx_full) begin
          f_bist_idx <= f_bist_idx + 2'd1;
        end
      end else if (run_en) begin
        if (f_wr_rising) begin
          if (f_eff_nib_cnt == 2'd0) begin
            f_tx_hi   <= host_nib;
            f_nib_cnt <= 2'd1;
          end else begin
            f_nib_cnt <= 2'd0;
          end
        end else begin
          f_nib_cnt <= f_eff_nib_cnt;
        end
      end else begin
        if (f_wr_rising) begin
          case (f_eff_nib_cnt)
            2'd0: begin
              f_nib3    <= host_nib;
              f_nib_cnt <= 2'd1;
            end
            2'd1: begin
              f_nib2    <= host_nib;
              f_nib_cnt <= 2'd2;
            end
            2'd2: begin
              f_nib1    <= host_nib;
              f_nib_cnt <= 2'd3;
            end
            2'd3: begin
              f_imem_addr <= f_imem_addr + 5'd1;
              f_nib_cnt   <= 2'd0;
            end
          endcase
        end else begin
          f_nib_cnt <= f_eff_nib_cnt;
        end
      end
    end

    if (f_past_valid) begin
      // 1. Control de ejecución y exclusión mutua de handshakes
      assert (effective_run == (run_en || bist_en));
      assert (!(imem_we && (run_en || bist_en || !rst_n)));
      assert (!(imem_we && tx_push));
      assert (!(rx_pop && tx_push));
      assert (!(tx_push && tx_full));
      assert (!(rx_pop && rx_empty));

      // 2. Carga íntegra de IMEM (4 nibbles MSB-first y auto-incremento exacto de dirección)
      assert (imem_waddr == f_imem_addr);
      assert (imem_we == (rst_n && !bist_en && !run_en && f_wr_rising && (f_eff_nib_cnt == 2'd3)));
      if (imem_we) begin
        assert (imem_wdata == {f_nib3, f_nib2, f_nib1, host_nib});
      end

      // 3. Inmutabilidad de IMEM durante RUN_EN=1 / BIST_EN=1 e integridad almacenada en f_watch_addr
      if ($past(rst_n)) begin
        if ($past(run_en) || $past(bist_en)) begin
          assert (f_imem_watch == $past(f_imem_watch));
        end
        if ($past(imem_we) && ($past(imem_waddr) == f_watch_addr)) begin
          assert (f_imem_watch == $past({f_nib3, f_nib2, f_nib1, host_nib}));
        end
      end

      // 4. Ensamblado TX (2 nibbles con RUN_EN=1) y pop RX (con RUN_EN=0, BIST_EN=0)
      assert (rx_pop == (rst_n && !bist_en && !run_en && f_rx_rising && !rx_empty));
      if (rst_n && !bist_en && run_en && f_wr_rising && (f_eff_nib_cnt != 2'd0)) begin
        assert (tx_push == !tx_full);
        if (!tx_full) begin
          assert (tx_data == {f_tx_hi, host_nib});
        end
      end

      // 5. Progreso sin deadlock y secuencia exacta "OK\n" del alimentador BIST
      if (rst_n && bist_en) begin
        if (f_bist_idx < 2'd3) begin
          assert (tx_push == !tx_full);
          assert (tx_data == f_bist_expected);
        end else begin
          assert (!tx_push);
        end
      end

      // 6. Coberturas (cover): carga de 2 palabras IMEM, TX, RX, fin de BIST, aborto de nib_cnt e IMEM intacta
      cover (rst_n && imem_we && (imem_waddr == 5'd0));
      cover (rst_n && imem_we && (imem_waddr == 5'd1));
      cover (rst_n && !bist_en && run_en && tx_push);
      cover (rst_n && rx_pop);
      cover (rst_n && bist_en && (f_bist_idx == 2'd2) && tx_push && (tx_data == 8'h0A));
      cover (rst_n && !bist_en && run_en && !f_run_en_prev && (f_nib_cnt == 2'd2));
      cover (rst_n && (f_watch_addr == 5'd1) && (f_imem_watch == 16'hA53C) && run_en);
    end
  end

endmodule
