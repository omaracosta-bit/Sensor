/*
 * Copyright (c) 2026 Acosta Amarillas, Omar Alejandro
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// ============================================================================
// TOP TINY TAPEOUT
// Sistema de temperatura: sensor I2C (Equipo 1) -> chip c2f + bin2bcd (Equipo 2)
// -> display multiplexado de 3 digitos (Equipo 3).
//
// Pines:
//   uo_out[6:0] = segmentos CA..CG (activos en bajo)
//   uo_out[7]   = punto decimal DP (activo en bajo)
//   uio[2:0]    = anodos AN0..AN2 (activos en bajo)
//   uio[3]      = SCL (salida)
//   uio[4]      = SDA (bidireccional, open-drain)
//   ui_in, uio[7:5] = sin uso
//   rst_n       = reset activo en bajo
// ============================================================================
module tt_um_sensor_temperatura (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

    // Frecuencia del reloj (debe coincidir con clock_hz de info.yaml)
    localparam integer CLK_HZ = 10_000_000;

    wire rst = ~rst_n;

    wire        scl;
    wire        sda_in = uio_in[4];
    wire        sda_low;
    wire [12:0] temp_raw_w;
    wire [15:0] bcd_w;
    wire        neg_w;
    wire [6:0]  seg;
    wire        dp;
    wire [3:0]  an;

    // EQUIPO 1: adquisicion I2C del Pmod TMP2
    sensor_temperatura #(.CLK_HZ(CLK_HZ)) u_equipo1_sensor (
        .clk            (clk),
        .rst            (rst),
        .reloj_tmp2_scl (scl),
        .sda_in         (sda_in),
        .sda_low        (sda_low),
        .temp_raw       (temp_raw_w)
    );

    // EQUIPO 2: conversion a grados C x10 y binario a BCD
    chip u_equipo2_bin2bcd (
        .temp_raw (temp_raw_w),
        .sel_f    (1'b0),        // 0 = grados centigrados
        .bcd      (bcd_w),
        .neg      (neg_w)
    );

    // EQUIPO 3: multiplexado de 3 displays (XX.X)
    display_mux #(.CNT_W(12)) u_equipo3_display (
        .clk   (clk),
        .rst   (rst),
        .bcd   (bcd_w[11:0]),
        .dp_en (3'b010),         // punto decimal en las unidades
        .seg   (seg),
        .dp    (dp),
        .an    (an)
    );

    assign uo_out  = {dp, seg};
    assign uio_out = {3'b000, 1'b0, scl, an[2:0]};
    // SDA open-drain: solo se maneja en bajo (uio_out[4] = 0, el oe lo controla)
    assign uio_oe  = {3'b000, sda_low, 1'b1, 3'b111};

    // Entradas y salidas sin uso
    wire _unused = &{ena, ui_in, uio_in[7:5], uio_in[3:0], an[3], neg_w, bcd_w[15:12], 1'b0};

endmodule


// ============================================================================
// EQUIPO 1: sensor_temperatura (I2C master, lectura del Pmod TMP2)
// Cambios respecto a la version de la Basys 3:
//   - SDA separado en sda_in (entrada) y sda_low (1 = manejar SDA en bajo),
//     porque Tiny Tapeout no usa triestado 1'bz.
//   - Divisor de reloj calculado con el parametro CLK_HZ.
//   - Se elimino la salida sal_binario_pmod2 (LEDs de la Basys 3).
// ============================================================================
module sensor_temperatura #(
    parameter integer CLK_HZ = 100_000_000
)(
    input  wire        clk,
    input  wire        rst,                // reset activo en alto
    output reg         reloj_tmp2_scl,     // SCL del Pmod TMP2
    input  wire        sda_in,             // SDA leido del pin
    output wire        sda_low,            // 1 = SDA se maneja en bajo
    output reg  [12:0] temp_raw            // 13 bits, complemento a dos, 0.0625 C/LSB
);

    // Direccion I2C del Pmod TMP2 (0x4B) + bit de lectura (1)
    localparam [7:0] ADDR_READ = 8'h97;

    // Un tick cada 1/400 kHz (4 fases por bit = 100 kHz en SCL)
    localparam integer DIV_MAX = (CLK_HZ / 400000) - 1;
    reg [7:0] clk_cnt;
    wire tick = (clk_cnt == DIV_MAX);

    always @(posedge clk or posedge rst) begin
        if (rst)
            clk_cnt <= 8'd0;
        else if (tick)
            clk_cnt <= 8'd0;
        else
            clk_cnt <= clk_cnt + 1'b1;
    end

    reg sda_drive_low;
    assign sda_low = sda_drive_low;

    localparam [3:0]
        S_IDLE      = 4'd0,
        S_START     = 4'd1,
        S_SEND_ADDR = 4'd2,
        S_ACK_ADDR  = 4'd3,
        S_READ_MSB  = 4'd4,
        S_MSTR_ACK  = 4'd5,
        S_READ_LSB  = 4'd6,
        S_MSTR_NACK = 4'd7,
        S_STOP      = 4'd8;

    reg [3:0]  state;
    reg [1:0]  phase;
    reg [2:0]  bit_idx;
    reg [15:0] wait_cnt;
    reg [7:0]  msb_data;
    reg [7:0]  lsb_data;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state          <= S_IDLE;
            phase          <= 2'd0;
            bit_idx        <= 3'd7;
            wait_cnt       <= 16'd0;
            reloj_tmp2_scl <= 1'b1;
            sda_drive_low  <= 1'b0;
            msb_data       <= 8'd0;
            lsb_data       <= 8'd0;
            temp_raw       <= 13'd0;
        end else if (tick) begin
            case (state)
                // Espera antes de iniciar una nueva lectura (~100 ms)
                S_IDLE: begin
                    reloj_tmp2_scl <= 1'b1;
                    sda_drive_low  <= 1'b0;
                    phase          <= 2'd0;
                    if (wait_cnt == 16'd40000) begin
                        wait_cnt <= 16'd0;
                        state    <= S_START;
                    end else begin
                        wait_cnt <= wait_cnt + 1'b1;
                    end
                end

                // START: SDA baja mientras SCL esta en alto
                S_START: begin
                    case (phase)
                        2'd0: begin reloj_tmp2_scl <= 1'b1; sda_drive_low <= 1'b0; phase <= 2'd1; end
                        2'd1: begin reloj_tmp2_scl <= 1'b1; sda_drive_low <= 1'b1; phase <= 2'd2; end
                        2'd2: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b1; phase <= 2'd0; bit_idx <= 3'd7; state <= S_SEND_ADDR; end
                        default: phase <= 2'd0;
                    endcase
                end

                // Enviar direccion 0x4B + bit de lectura
                S_SEND_ADDR: begin
                    case (phase)
                        2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= ~ADDR_READ[bit_idx]; phase <= 2'd1; end
                        2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                        2'd2: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd3; end
                        2'd3: begin
                            reloj_tmp2_scl <= 1'b0;
                            phase          <= 2'd0;
                            if (bit_idx == 3'd0)
                                state <= S_ACK_ADDR;
                            else
                                bit_idx <= bit_idx - 1'b1;
                        end
                    endcase
                end

                // ACK del sensor
                S_ACK_ADDR: begin
                    case (phase)
                        2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b0; phase <= 2'd1; end
                        2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                        2'd2: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd3; end
                        2'd3: begin reloj_tmp2_scl <= 1'b0; phase <= 2'd0; bit_idx <= 3'd7; state <= S_READ_MSB; end
                    endcase
                end

                // Leer byte mas significativo
                S_READ_MSB: begin
                    case (phase)
                        2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b0; phase <= 2'd1; end
                        2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                        2'd2: begin reloj_tmp2_scl <= 1'b1; msb_data[bit_idx] <= sda_in; phase <= 2'd3; end
                        2'd3: begin
                            reloj_tmp2_scl <= 1'b0;
                            phase          <= 2'd0;
                            if (bit_idx == 3'd0)
                                state <= S_MSTR_ACK;
                            else
                                bit_idx <= bit_idx - 1'b1;
                        end
                    endcase
                end

                // ACK del maestro (SDA = 0)
                S_MSTR_ACK: begin
                    case (phase)
                        2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b1; phase <= 2'd1; end
                        2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                        2'd2: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd3; end
                        2'd3: begin reloj_tmp2_scl <= 1'b0; phase <= 2'd0; bit_idx <= 3'd7; state <= S_READ_LSB; end
                    endcase
                end

                // Leer byte menos significativo
                S_READ_LSB: begin
                    case (phase)
                        2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b0; phase <= 2'd1; end
                        2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                        2'd2: begin reloj_tmp2_scl <= 1'b1; lsb_data[bit_idx] <= sda_in; phase <= 2'd3; end
                        2'd3: begin
                            reloj_tmp2_scl <= 1'b0;
                            phase          <= 2'd0;
                            if (bit_idx == 3'd0)
                                state <= S_MSTR_NACK;
                            else
                                bit_idx <= bit_idx - 1'b1;
                        end
                    endcase
                end

                // NACK del maestro (SDA = 1)
                S_MSTR_NACK: begin
                    case (phase)
                        2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b0; phase <= 2'd1; end
                        2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                        2'd2: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd3; end
                        2'd3: begin reloj_tmp2_scl <= 1'b0; phase <= 2'd0; state <= S_STOP; end
                    endcase
                end

                // STOP: SDA sube mientras SCL esta en alto
                S_STOP: begin
                    case (phase)
                        2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b1; phase <= 2'd1; end
                        2'd1: begin reloj_tmp2_scl <= 1'b1; sda_drive_low <= 1'b1; phase <= 2'd2; end
                        2'd2: begin
                            reloj_tmp2_scl <= 1'b1;
                            sda_drive_low  <= 1'b0;
                            phase          <= 2'd0;
                            temp_raw       <= {msb_data[7:0], lsb_data[7:3]};
                            state          <= S_IDLE;
                        end
                        default: phase <= 2'd0;
                    endcase
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule


// ============================================================================
// EQUIPO 2: chip (c2f + bin2bcd)
// ============================================================================
module chip (
    input  wire [12:0] temp_raw,   // del equipo 1 (13 bits, complemento a dos)
    input  wire        sel_f,      // 0 = C, 1 = F
    output wire [15:0] bcd,        // [15:12]=millares ... [3:0]=unidades
    output wire        neg         // 1 = negativo
);

    wire [13:0] c_x10, f_x10;
    wire        c_neg, f_neg;

    c2f u_c2f (
        .temp_raw(temp_raw),
        .c_x10(c_x10), .c_neg(c_neg),
        .f_x10(f_x10), .f_neg(f_neg)
    );

    wire [13:0] valor = sel_f ? f_x10 : c_x10;
    assign neg = sel_f ? f_neg : c_neg;

    bin2bcd u_bcd (.bin(valor), .bcd(bcd));

endmodule


// Convierte la lectura del sensor (13 bits, complemento a dos, 0.0625 C/LSB)
// a grados C y F multiplicados por 10 (ej: 25.5 C -> 255), en magnitud + signo.
module c2f (
    input  wire [12:0] temp_raw,
    output wire [13:0] c_x10,
    output wire        c_neg,
    output wire [13:0] f_x10,
    output wire        f_neg
);

    wire        neg = temp_raw[12];
    wire [12:0] mag = neg ? (~temp_raw + 13'd1) : temp_raw;

    // C x10 = mag * 5 / 8
    wire [15:0] c_calc = ({3'b000, mag} * 16'd5) >> 3;
    assign c_x10 = c_calc[13:0];
    assign c_neg = neg;

    // F x10 = 320 +/- (mag + mag/8)
    wire [15:0] delta = {3'b000, mag} + ({3'b000, mag} >> 3);
    wire signed [16:0] f_s = neg ? (17'sd320 - $signed({1'b0, delta}))
                                 : (17'sd320 + $signed({1'b0, delta}));

    assign f_neg = f_s[16];
    wire [16:0] f_abs = f_neg ? (~f_s + 17'd1) : f_s;
    assign f_x10 = f_abs[13:0];

endmodule


// Convierte un numero binario de 14 bits (0-9999) a 4 digitos BCD
// Algoritmo Double-Dabble (combinacional)
module bin2bcd (
    input  wire [13:0] bin,
    output reg  [15:0] bcd
);

    integer i;
    reg [29:0] shift;   // 16 bits BCD + 14 bits binario

    always @(*) begin
        shift = 30'd0;
        shift[13:0] = bin;

        for (i = 0; i < 14; i = i + 1) begin
            if (shift[17:14] >= 5) shift[17:14] = shift[17:14] + 3;
            if (shift[21:18] >= 5) shift[21:18] = shift[21:18] + 3;
            if (shift[25:22] >= 5) shift[25:22] = shift[25:22] + 3;
            if (shift[29:26] >= 5) shift[29:26] = shift[29:26] + 3;

            shift = shift << 1;
        end

        bcd = shift[29:14];
    end

endmodule


// ============================================================================
// EQUIPO 3: display_mux (3 displays de 7 segmentos, activos en bajo)
// Cambio respecto a la version de la Basys 3: el ancho del contador (CNT_W)
// es un parametro, para ajustar el refresco a la frecuencia del reloj.
// Cada digito permanece encendido 2^CNT_W ciclos de reloj.
// ============================================================================
module display_mux #(
    parameter integer CNT_W = 16
)(
    input  wire        clk,
    input  wire        rst,        // reset sincrono, activo en alto
    input  wire [11:0] bcd,        // {decenas, unidades, decimas}
    input  wire [2:0]  dp_en,      // punto decimal por digito (1 = encendido)
    output reg  [6:0]  seg,        // {CG,CF,CE,CD,CC,CB,CA}, activo en bajo
    output reg         dp,         // punto decimal, activo en bajo
    output reg  [3:0]  an          // {AN3,AN2,AN1,AN0}, activo en bajo
);

    reg [CNT_W-1:0] tick_cnt;
    reg [1:0]       sel;           // 0, 1, 2

    always @(posedge clk) begin
        if (rst) begin
            tick_cnt <= {CNT_W{1'b0}};
            sel      <= 2'd0;
        end else begin
            tick_cnt <= tick_cnt + 1'b1;
            if (&tick_cnt)
                sel <= (sel == 2'd2) ? 2'd0 : sel + 2'd1;
        end
    end

    reg [3:0] digito;

    always @(*) begin
        an     = 4'b1111;
        digito = 4'd0;
        dp     = 1'b1;
        case (sel)
            2'd0: begin an = 4'b1110; digito = bcd[3:0];  dp = ~dp_en[0]; end
            2'd1: begin an = 4'b1101; digito = bcd[7:4];  dp = ~dp_en[1]; end
            2'd2: begin an = 4'b1011; digito = bcd[11:8]; dp = ~dp_en[2]; end
            default: ;
        endcase
    end

    // Decodificador BCD a 7 segmentos (activo en bajo, seg = gfedcba)
    always @(*) begin
        case (digito)
            4'd0:    seg = 7'b1000000;
            4'd1:    seg = 7'b1111001;
            4'd2:    seg = 7'b0100100;
            4'd3:    seg = 7'b0110000;
            4'd4:    seg = 7'b0011001;
            4'd5:    seg = 7'b0010010;
            4'd6:    seg = 7'b0000010;
            4'd7:    seg = 7'b1111000;
            4'd8:    seg = 7'b0000000;
            4'd9:    seg = 7'b0010000;
            default: seg = 7'b1111111;
        endcase
    end

endmodule
