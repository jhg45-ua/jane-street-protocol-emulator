`default_nettype none

// =============================================================================
// Proyecto:     Protocol Emulator ASIC (Tiny Tapeout IHP CMOS5L, 8x4)
// Módulo:       proto_core.v
// Descripción:  Micro-núcleo programable de ciclo exacto (ISA v0.1 completa)
// Reloj/Reset:  clk (flanco subida) | rst_n (activo bajo, síncrono)
// =============================================================================

module proto_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        run_en,
    input  wire [15:0] instr,
    input  wire [ 7:0] uio_in,
    input  wire [ 7:0] tx_data,
    input  wire        tx_empty,
    output wire        tx_pop,
    output wire [ 7:0] rx_data,
    input  wire        rx_full,
    output wire        rx_push,
    output reg  [ 4:0] pc,
    output reg  [ 7:0] uo_out,
    output reg  [ 7:0] uio_out,
    output reg  [ 7:0] uio_oe
);

  // Opcodes (ISA v0.1, bits [15:12])
  localparam [3:0] OP_JMP = 4'h0;
  localparam [3:0] OP_SET = 4'h2;
  localparam [3:0] OP_PIN = 4'h3;

  // Submodos JMP (bits [6:5])
  localparam [1:0] JMP_ALWAYS = 2'b00;
  localparam [1:0] JMP_X_NZ = 2'b01;
  localparam [1:0] JMP_Y_NZ = 2'b10;
  localparam [1:0] JMP_PIN_0 = 2'b11;

  // Submodos SET (bits [6:5])
  localparam [1:0] SET_X = 2'b00;
  localparam [1:0] SET_Y = 2'b01;
  localparam [1:0] SET_PINS = 2'b10;
  localparam [1:0] SET_OE = 2'b11;

  // Submodos PIN (bits [6:5])
  localparam [1:0] PIN_CLR = 2'b00;
  localparam [1:0] PIN_SET = 2'b01;
  localparam [1:0] PIN_HIZ = 2'b10;
  localparam [1:0] PIN_TOG = 2'b11;

  // Opcodes adicionales de S3
  localparam [3:0] OP_WAIT = 4'h1;
  localparam [3:0] OP_OUT = 4'h4;
  localparam [3:0] OP_IN = 4'h5;
  localparam [3:0] OP_PULL = 4'h6;
  localparam [3:0] OP_PUSH = 4'h7;
  localparam [3:0] OP_CRC = 4'h8;

  // Submodos WAIT, OUT, IN, PULL/PUSH y CRC (bits [6:5])
  // localparam [1:0] WAIT_LOW = 2'b00;
  localparam [1:0] WAIT_HIGH = 2'b01;

  localparam [1:0] OUT_LSB_PIN = 2'b00;
  // localparam [1:0] OUT_MSB_PIN = 2'b01;
  localparam [1:0] OUT_OD_LSB = 2'b10;
  localparam [1:0] OUT_OD_MSB = 2'b11;

  localparam [1:0] IN_SHIFT_L = 2'b00;
  // localparam [1:0] IN_SHIFT_R = 2'b01;

  localparam [1:0] FIFO_BLOCK = 2'b00;
  // localparam [1:0] FIFO_NOBLOCK = 2'b01;

  localparam [1:0] CRC_MOV_OSR = 2'b00;
  localparam [1:0] CRC_MOV_ISR = 2'b01;
  localparam [1:0] CRC_RESET = 2'b10;

  // Decodificación combinacional de la palabra de 16 bits
  wire [3:0] opcode = instr[15:12];
  wire [4:0] delay = instr[11:7];
  wire [1:0] submode = instr[6:5];
  wire [4:0] operand = instr[4:0];
  wire [2:0] pin_idx = operand[2:0];
  // Registros internos del núcleo
  reg  [4:0] delay_cnt;
  reg  [4:0] x;
  reg  [4:0] y;
  reg        last_in_bit;

  reg  [7:0] osr;
  reg  [7:0] isr;
  reg  [7:0] crc;

  // El núcleo solo ejecuta instrucción si está activo, sin reset y sin delay pendiente
  wire       exec_active = rst_n && run_en && (delay_cnt == 5'd0);

  // Selección de pin de entrada y decodificación de OUT
  wire       sampled_pin = uio_in[pin_idx];
  wire       out_is_lsb = (submode == OUT_LSB_PIN) || (submode == OUT_OD_LSB);
  wire       out_is_od = (submode == OUT_OD_LSB) || (submode == OUT_OD_MSB);
  wire       out_bit = out_is_lsb ? osr[0] : osr[7];

  // Condición de stall (congela PC y no carga delay_cnt)
  wire       wait_stall = (opcode == OP_WAIT) && (sampled_pin != (submode == WAIT_HIGH));
  wire       pull_stall = (opcode == OP_PULL) && tx_empty && (submode == FIFO_BLOCK);
  wire       push_stall = (opcode == OP_PUSH) && rx_full && (submode == FIFO_BLOCK);
  wire       stalled = wait_stall || pull_stall || push_stall;

  // Handshake combinacional con FIFOs (mismo flanco de reloj que el núcleo)
  assign tx_pop  = exec_active && (opcode == OP_PULL) && !tx_empty;
  assign rx_push = exec_active && (opcode == OP_PUSH) && !rx_full;
  assign rx_data = isr;

  // Paso único CRC-8 (polinomio 0x07), compartido entre OUT e IN
  wire       crc_bit_in = (opcode == OP_OUT) ? out_bit : sampled_pin;
  wire       crc_fb = crc[7] ^ crc_bit_in;
  wire [7:0] crc_next = {crc[6:0], 1'b0} ^ (crc_fb ? 8'h07 : 8'h00);

  // Ciclo determinista: reset -> run_en -> delay_cnt -> execute -> PC/DELAY_CNT
  always @(posedge clk) begin
    if (!rst_n) begin
      pc          <= 5'd0;
      delay_cnt   <= 5'd0;
      x           <= 5'd0;
      y           <= 5'd0;
      last_in_bit <= 1'b0;
      uo_out      <= 8'h00;
      uio_out     <= 8'h00;
      uio_oe      <= 8'h00;
      osr         <= 8'h00;
      isr         <= 8'h00;
      crc         <= 8'h00;
    end else if (run_en) begin
      if (delay_cnt != 5'd0) begin
        delay_cnt <= delay_cnt - 5'd1;
      end else begin
        // Avance por defecto solo si no hay stall (JMP puede sobreescribir pc)
        if (!stalled) begin
          pc        <= pc + 5'd1;
          delay_cnt <= delay;
        end
        case (opcode)
          OP_JMP: begin
            case (submode)
              JMP_ALWAYS: pc <= operand;
              JMP_X_NZ: begin
                if (x != 5'd0) begin
                  x  <= x - 5'd1;
                  pc <= operand;
                end
              end
              JMP_Y_NZ: begin
                if (y != 5'd0) begin
                  y  <= y - 5'd1;
                  pc <= operand;
                end
              end
              JMP_PIN_0: begin
                if (!last_in_bit) begin
                  pc <= operand;
                end
              end
            endcase
          end

          OP_SET: begin
            case (submode)
              SET_X: x <= operand;
              SET_Y: y <= operand;
              SET_PINS: begin
                uo_out[4:0]  <= operand;
                uio_out[4:0] <= operand;
              end
              SET_OE: begin
                uio_oe[4:0] <= operand;
              end
            endcase
          end

          OP_PIN: begin
            case (submode)
              PIN_CLR: begin
                uo_out[pin_idx]  <= 1'b0;
                uio_out[pin_idx] <= 1'b0;
                uio_oe[pin_idx]  <= 1'b1;
              end
              PIN_SET: begin
                uo_out[pin_idx]  <= 1'b1;
                uio_out[pin_idx] <= 1'b1;
                uio_oe[pin_idx]  <= 1'b1;
              end
              PIN_HIZ: begin
                uo_out[pin_idx]  <= 1'b0;
                uio_out[pin_idx] <= 1'b0;
                uio_oe[pin_idx]  <= 1'b0;
              end
              PIN_TOG: begin
                uo_out[pin_idx]  <= ~uo_out[pin_idx];
                uio_out[pin_idx] <= ~uo_out[pin_idx];
                uio_oe[pin_idx]  <= 1'b1;
              end
            endcase
          end

          OP_WAIT: ;  // La espera la gobierna la señal combinacional 'stalled'

          OP_OUT: begin
            osr <= out_is_lsb ? {1'b0, osr[7:1]} : {osr[6:0], 1'b0};
            crc <= crc_next;
            if (out_is_od) begin
              uo_out[pin_idx]  <= 1'b0;
              uio_out[pin_idx] <= 1'b0;
              uio_oe[pin_idx]  <= ~out_bit;
            end else begin
              uo_out[pin_idx]  <= out_bit;
              uio_out[pin_idx] <= out_bit;
              uio_oe[pin_idx]  <= 1'b1;
            end
          end

          OP_IN: begin
            last_in_bit <= sampled_pin;
            crc         <= crc_next;
            if (submode == IN_SHIFT_L) begin
              isr <= {isr[6:0], sampled_pin};
            end else begin
              isr <= {sampled_pin, isr[7:1]};
            end
          end

          OP_PULL: begin
            if (!tx_empty) begin
              osr <= tx_data;
              crc <= 8'h00;
            end
          end

          OP_PUSH: begin
            if (!rx_full) begin
              isr <= 8'h00;
            end
          end

          OP_CRC: begin
            case (submode)
              CRC_MOV_OSR: osr <= crc;
              CRC_MOV_ISR: isr <= crc;
              CRC_RESET:   crc <= 8'h00;
              default:     ;
            endcase
          end

          default: ;  // Opcodes de S3 (WAIT/OUT/IN/PULL/PUSH/CRC) y reservados
        endcase
      end
    end
  end

endmodule
