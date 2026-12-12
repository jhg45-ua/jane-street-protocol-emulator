`default_nettype none

// =============================================================================
// Proyecto:     Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L, 8x4)
// Módulo:       f_proto_core.v
// Descripción:  Wrapper formal SBY para proto_core.v (1+delay, stalls y no-deadlock)
// Reloj/Reset:  clk (flanco subida) | rst_n (activo bajo, síncrono)
// =============================================================================

module f_proto_core (
    input wire        clk,
    input wire        rst_n,
    input wire        run_en,
    input wire [15:0] instr,
    input wire [ 7:0] uio_in,
    input wire [ 7:0] tx_data,
    input wire        tx_empty,
    input wire        rx_full
);

  wire        tx_pop;
  wire [ 7:0] rx_data;
  wire        rx_push;
  wire [ 4:0] pc;
  wire [ 7:0] uo_out;
  wire [ 7:0] uio_out;
  wire [ 7:0] uio_oe;

  proto_core u_dut (
      .clk     (clk),
      .rst_n   (rst_n),
      .run_en  (run_en),
      .instr   (instr),
      .uio_in  (uio_in),
      .tx_data (tx_data),
      .tx_empty(tx_empty),
      .tx_pop  (tx_pop),
      .rx_data (rx_data),
      .rx_full (rx_full),
      .rx_push (rx_push),
      .pc      (pc),
      .uo_out  (uo_out),
      .uio_out (uio_out),
      .uio_oe  (uio_oe)
  );

  // Decodificación de referencia de la instrucción simbólica de 16 bits
  wire [3:0] f_opcode  = instr[15:12];
  wire [4:0] f_delay   = instr[11:7];
  wire [1:0] f_submode = instr[6:5];
  wire [4:0] f_operand = instr[4:0];
  wire [2:0] f_pin_idx = f_operand[2:0];

  wire f_wait_stall = (f_opcode == 4'h1) && (uio_in[f_pin_idx] != (f_submode == 2'b01));
  wire f_pull_stall = (f_opcode == 4'h6) && tx_empty && (f_submode == 2'b00);
  wire f_push_stall = (f_opcode == 4'h7) && rx_full && (f_submode == 2'b00);
  wire f_stalled    = f_wait_stall || f_pull_stall || f_push_stall;

  // Seguimiento formal del contador de retardo y ciclos por instrucción (6 bits para 1+31=32)
  reg       f_past_valid = 1'b0;
  reg [4:0] f_delay_cnt;
  reg [4:0] f_expected_delay;
  reg [5:0] f_instr_cycles;
  reg       f_just_finished;
  reg       f_prev_stalled;

  // Reset síncrono en ciclo 0 (los flops de silicio no arrancan a 0)
  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
  end

  always @(posedge clk) begin
    f_past_valid <= 1'b1;

    if (!rst_n) begin
      f_delay_cnt      <= 5'd0;
      f_expected_delay <= 5'd0;
      f_instr_cycles   <= 6'd0;
      f_just_finished  <= 1'b0;
      f_prev_stalled   <= 1'b0;
    end else if (run_en) begin
      if (f_delay_cnt != 5'd0) begin
        f_delay_cnt     <= f_delay_cnt - 5'd1;
        f_instr_cycles  <= f_instr_cycles + 6'd1;
        f_just_finished <= (f_delay_cnt == 5'd1);
        f_prev_stalled  <= 1'b0;
      end else if (!f_stalled) begin
        f_delay_cnt      <= f_delay;
        f_expected_delay <= f_delay;
        f_instr_cycles   <= 6'd1;
        f_just_finished  <= (f_delay == 5'd0);
        f_prev_stalled   <= 1'b0;
      end else begin
        f_just_finished <= 1'b0;
        f_prev_stalled  <= 1'b1;
      end
    end else begin
      f_just_finished <= 1'b0;
      f_prev_stalled  <= 1'b0;
    end

    if (f_past_valid) begin
      // 1. Handshakes FIFO exactos y seguros (nunca pop vacío, nunca push lleno, nunca en delay/pausa)
      assert (!(tx_pop && tx_empty));
      assert (!(rx_push && rx_full));
      assert (tx_pop  == (rst_n && run_en && (f_delay_cnt == 5'd0) && (f_opcode == 4'h6) && !tx_empty));
      assert (rx_push == (rst_n && run_en && (f_delay_cnt == 5'd0) && (f_opcode == 4'h7) && !rx_full));

      // 2. Duración exacta 1 + delay ciclos al completar cualquier instrucción
      if (f_just_finished) begin
        assert (f_delay_cnt == 5'd0);
        assert (f_instr_cycles == ({1'b0, f_expected_delay} + 6'd1));
      end

      // 3. Comportamiento ciclo a ciclo tras reset
      if (!$past(rst_n)) begin
        assert (pc == 5'd0);
        assert (uo_out == 8'h00);
        assert (uio_out == 8'h00);
        assert (uio_oe == 8'h00);
      end else if (!$past(run_en)) begin
        // Pausa estricta con run_en=0
        assert (pc == $past(pc));
        assert (uo_out == $past(uo_out));
        assert (uio_out == $past(uio_out));
        assert (uio_oe == $past(uio_oe));
      end else if ($past(f_delay_cnt) != 5'd0) begin
        // Durante los ciclos de delay: PC y salidas permanecen congelados
        assert (pc == $past(pc));
        assert (uo_out == $past(uo_out));
        assert (uio_out == $past(uio_out));
        assert (uio_oe == $past(uio_oe));
      end else if ($past(f_stalled)) begin
        // En stall: PC y salidas congelados y no se carga delay (desbloqueo en 1 ciclo)
        assert (pc == $past(pc));
        assert (uo_out == $past(uo_out));
        assert (uio_out == $past(uio_out));
        assert (uio_oe == $past(uio_oe));
        assert (f_delay_cnt == 5'd0);
      end else begin
        // Ejecución sin stall: progreso determinista inmediato de PC (sin deadlock)
        if ($past(f_opcode) != 4'h0) begin
          assert (pc == ($past(pc) + 5'd1));
        end else if ($past(f_submode) == 2'b00) begin
          assert (pc == $past(f_operand));
        end else begin
          assert ((pc == ($past(pc) + 5'd1)) || (pc == $past(f_operand)));
        end
      end

      // 4. Cobertura de alcanzabilidad (cover): delay=0, delay=31 (32 ciclos), desbloqueo tras stall y pausa
      cover (f_just_finished && (f_expected_delay == 5'd0)  && (f_instr_cycles == 6'd1));
      cover (f_just_finished && (f_expected_delay == 5'd31) && (f_instr_cycles == 6'd32));
      cover (rst_n && run_en && f_prev_stalled && !f_stalled && (f_opcode == 4'h1));
      cover (rst_n && run_en && f_prev_stalled && tx_pop);
      cover (rst_n && run_en && f_prev_stalled && rx_push);
      cover (rst_n && !run_en && (f_delay_cnt != 5'd0));
    end
  end

endmodule
