`default_nettype none

// =============================================================================
// Proyecto:     Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L, 8x4)
// Módulo:       f_i2c_od_safety.v
// Descripción:  Wrapper formal SBY de seguridad Open-Drain (firmware i2c_master.asm + subconjunto OD de la ISA)
// Reloj/Reset:  clk (flanco subida) | rst_n (activo bajo, síncrono)
// =============================================================================

module f_i2c_od_safety (
    input wire        clk,
    input wire        rst_n,
    input wire        run_en,
    input wire [ 7:0] uio_in,
    input wire [ 7:0] tx_data,
    input wire        tx_empty,
    input wire        rx_full,
    input wire [15:0] od_instr
);

  // ===========================================================================
  // Instancia A: Firmware real model/firmware/i2c_master.asm (18 instrucciones)
  // ===========================================================================
  wire [4:0] i2c_pc;
  wire [7:0] i2c_uo_out;
  wire [7:0] i2c_uio_out;
  wire [7:0] i2c_uio_oe;
  wire       i2c_tx_pop;
  wire [7:0] i2c_rx_data;
  wire       i2c_rx_push;

  reg [15:0] i2c_instr;
  always @(*) begin
    case (i2c_pc)
      5'd0:    i2c_instr = 16'h3040;  // PIN HIZ, SCL
      5'd1:    i2c_instr = 16'h3041;  // PIN HIZ, SDA
      5'd2:    i2c_instr = 16'h6000;  // PULL BLOCK
      5'd3:    i2c_instr = 16'h2007;  // SET X, 7
      5'd4:    i2c_instr = 16'h3081;  // PIN CLR, SDA [1] (START)
      5'd5:    i2c_instr = 16'h3080;  // PIN CLR, SCL [1]
      5'd6:    i2c_instr = 16'h40E1;  // OUT OD_MSB, SDA [1]
      5'd7:    i2c_instr = 16'h3140;  // PIN HIZ, SCL [2]
      5'd8:    i2c_instr = 16'h3080;  // PIN CLR, SCL [1]
      5'd9:    i2c_instr = 16'h0026;  // JMP X_NZ, 6
      5'd10:   i2c_instr = 16'h30C1;  // PIN HIZ, SDA [1] (libera para ACK)
      5'd11:   i2c_instr = 16'h30C0;  // PIN HIZ, SCL [1]
      5'd12:   i2c_instr = 16'h5081;  // IN SHIFT_L, SDA [1] (muestrea ACK)
      5'd13:   i2c_instr = 16'h3080;  // PIN CLR, SCL [1]
      5'd14:   i2c_instr = 16'h3081;  // PIN CLR, SDA [1]
      5'd15:   i2c_instr = 16'h30C0;  // PIN HIZ, SCL [1]
      5'd16:   i2c_instr = 16'h3141;  // PIN HIZ, SDA [2] (STOP)
      5'd17:   i2c_instr = 16'h0002;  // JMP ALWAYS, 2
      default: i2c_instr = 16'h0000;
    endcase
  end

  proto_core u_i2c (
      .clk     (clk),
      .rst_n   (rst_n),
      .run_en  (run_en),
      .instr   (i2c_instr),
      .uio_in  (uio_in),
      .tx_data (tx_data),
      .tx_empty(tx_empty),
      .tx_pop  (i2c_tx_pop),
      .rx_data (i2c_rx_data),
      .rx_full (rx_full),
      .rx_push (i2c_rx_push),
      .pc      (i2c_pc),
      .uo_out  (i2c_uo_out),
      .uio_out (i2c_uio_out),
      .uio_oe  (i2c_uio_oe)
  );

  // ===========================================================================
  // Instancia B: Cualquier programa simbólico restringido al subconjunto OD de la ISA
  // ===========================================================================
  wire [4:0] od_pc;
  wire [7:0] od_uo_out;
  wire [7:0] od_uio_out;
  wire [7:0] od_uio_oe;
  wire       od_tx_pop;
  wire [7:0] od_rx_data;
  wire       od_rx_push;

  wire [3:0] od_opcode  = od_instr[15:12];
  wire [1:0] od_submode = od_instr[6:5];
  wire [4:0] od_operand = od_instr[4:0];

  // Prohibir únicamente las instrucciones que ordenan 1 activo push-pull
  wire od_forbid_pin = (od_opcode == 4'h3) && ((od_submode == 2'b01) || (od_submode == 2'b11));
  wire od_forbid_out = (od_opcode == 4'h4) && ((od_submode == 2'b00) || (od_submode == 2'b01));
  wire od_forbid_set = (od_opcode == 4'h2) && (od_submode == 2'b10) && (od_operand != 5'd0);

  proto_core u_od_isa (
      .clk     (clk),
      .rst_n   (rst_n),
      .run_en  (run_en),
      .instr   (od_instr),
      .uio_in  (uio_in),
      .tx_data (tx_data),
      .tx_empty(tx_empty),
      .tx_pop  (od_tx_pop),
      .rx_data (od_rx_data),
      .rx_full (rx_full),
      .rx_push (od_rx_push),
      .pc      (od_pc),
      .uo_out  (od_uo_out),
      .uio_out (od_uio_out),
      .uio_oe  (od_uio_oe)
  );

  reg f_past_valid = 1'b0;

  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
    assume (!od_forbid_pin && !od_forbid_out && !od_forbid_set);
  end

  always @(posedge clk) begin
    f_past_valid <= 1'b1;

    if (f_past_valid) begin
      // 1. Invariante Open-Drain absoluto en i2c_master.asm (SCL=uio[0], SDA=uio[1] y todo el bus)
      assert ((i2c_uio_out[0] & i2c_uio_oe[0]) == 1'b0);
      assert ((i2c_uio_out[1] & i2c_uio_oe[1]) == 1'b0);
      assert ((i2c_uio_out & i2c_uio_oe) == 8'h00);
      assert (i2c_uio_out == 8'h00);
      assert (i2c_pc <= 5'd17);

      // 2. Invariante Open-Drain general para cualquier secuencia del subconjunto OD de la ISA
      assert ((od_uio_out & od_uio_oe) == 8'h00);
      assert (od_uio_out == 8'h00);

      // 3. Coberturas (cover): START, bit 0 (oe=1) y bit 1 (oe=0) en SDA, ACK, STOP y OD general
      cover (rst_n && (i2c_pc == 5'd5) && (i2c_uio_oe[1:0] == 2'b10));
      cover (rst_n && (i2c_pc == 5'd7) && (i2c_uio_oe[1] == 1'b1) && (i2c_uio_out[1] == 1'b0));
      cover (rst_n && (i2c_pc == 5'd7) && (i2c_uio_oe[1] == 1'b0) && (i2c_uio_out[1] == 1'b0));
      cover (rst_n && (i2c_pc == 5'd13));
      cover (rst_n && (i2c_pc == 5'd17) && (i2c_uio_oe[1:0] == 2'b00));
      cover (rst_n && (od_uio_oe != 8'h00) && (od_uio_out == 8'h00));
    end
  end

endmodule
