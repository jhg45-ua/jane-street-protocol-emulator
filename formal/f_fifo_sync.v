`default_nettype none

// =============================================================================
// Proyecto:     Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L, 8x4)
// Módulo:       f_fifo_sync.v
// Descripción:  Wrapper formal SBY para fifo_sync.v (integridad, orden y sin overflow/underflow)
// Reloj/Reset:  clk (flanco subida) | rst_n (activo bajo, síncrono)
// =============================================================================

module f_fifo_sync (
    input wire       clk,
    input wire       rst_n,
    input wire       push,
    input wire [7:0] din,
    input wire       pop
);

  wire [7:0] dout;
  wire       full;
  wire       empty;

  fifo_sync u_dut (
      .clk  (clk),
      .rst_n(rst_n),
      .push (push),
      .din  (din),
      .pop  (pop),
      .dout (dout),
      .full (full),
      .empty(empty)
  );

  // Modelo de referencia formal (contrato FIFO 4x8 FWFT/peek)
  reg       f_past_valid = 1'b0;
  reg [7:0] f_mem  [0:3];
  reg [1:0] f_wptr;
  reg [1:0] f_rptr;
  reg [2:0] f_count;
  reg       f_was_full;

  wire f_do_push = push && (f_count < 3'd4);
  wire f_do_pop  = pop  && (f_count > 3'd0);

  // En t=0 los flops de silicio no arrancan a 0: exigimos rst_n=0 en el ciclo 0
  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
  end

  always @(posedge clk) begin
    f_past_valid <= 1'b1;

    if (!rst_n) begin
      f_mem[0]   <= 8'h00;
      f_mem[1]   <= 8'h00;
      f_mem[2]   <= 8'h00;
      f_mem[3]   <= 8'h00;
      f_wptr     <= 2'd0;
      f_rptr     <= 2'd0;
      f_count    <= 3'd0;
      f_was_full <= 1'b0;
    end else begin
      if (f_do_push) begin
        f_mem[f_wptr] <= din;
        f_wptr        <= f_wptr + 2'd1;
      end
      if (f_do_pop) begin
        f_rptr <= f_rptr + 2'd1;
      end
      case ({f_do_push, f_do_pop})
        2'b10:   f_count <= f_count + 3'd1;
        2'b01:   f_count <= f_count - 3'd1;
        default: f_count <= f_count;
      endcase
      if (full) begin
        f_was_full <= 1'b1;
      end
    end

    // Propiedades de seguridad (activas tras el primer flanco de reset)
    if (f_past_valid) begin
      // 1. Ausencia de overflow/underflow y banderas exactas
      assert (f_count <= 3'd4);
      assert (empty == (f_count == 3'd0));
      assert (full  == (f_count == 3'd4));
      assert (!(full && empty));

      // 2. Integridad de datos y orden FIFO (lectura combinacional FWFT/peek)
      assert (dout == (empty ? 8'h00 : f_mem[f_rptr]));

      // 3. Estabilidad explícita ante intentos de overflow y underflow
      if ($past(rst_n)) begin
        if ($past(full) && $past(push) && !$past(pop)) begin
          assert (full);
          assert (dout == $past(dout));
        end
        if ($past(empty) && $past(pop) && !$past(push)) begin
          assert (empty);
          assert (dout == 8'h00);
        end
      end

      // 4. Cobertura de alcanzabilidad (cover) para evitar pruebas vacías
      cover (rst_n && full);
      cover (rst_n && f_was_full && empty);
      cover (rst_n && !empty && !full && push && pop);
      cover ($past(rst_n) && rst_n && $past(full) && $past(push) && !$past(pop));
      cover ($past(rst_n) && rst_n && $past(empty) && $past(pop) && !$past(push));
    end
  end

endmodule
