//======================================================================
//  SHA-256 Hardware Accelerator
//  ----------------------------
//  Byte-serial input, on-the-fly padding, double-buffered block feed,
//  iterative 64-round compression core.
//
//  Module hierarchy
//    sha256_top      input FSM, length capture, padding arithmetic,
//                    block forming, two 512-bit buffers   (1 always block)
//      main          message schedule + 64 compression rounds
//        sigma       small sigma0 / sigma1
//        T1          h + Sigma1(e) + Ch(e,f,g) + K + W
//        T2          Sigma0(a) + Maj(a,b,c)
//        sha256_k_rom  64 round constants
//
//  See README.md for the input protocol and timing.
//======================================================================

`timescale 1ns/1ps
module sha256_top(
    input  wire         clk,
    input  wire         rst,
    input  wire         start,
    input  wire [7:0]   data_in,
    output wire         ready,     
    output reg          done,      
    output reg  [255:0] out
);

    localparam IDLE      = 3'd0,
               READ_LEN  = 3'd1,   
               CALC      = 3'd2,   
               FILL_DATA = 3'd3,   
               FILL_MARK = 3'd4,   
               FILL_ZERO = 3'd5,   
               FILL_LEN  = 3'd6,   
               WAIT_LAST = 3'd7;   

    reg [2:0] state;


    reg [63:0] msg_len;            
    reg [63:0] bytes_left;         
    reg [6:0]  zeros_left;         
    reg [63:0] N;                 
    reg [2:0]  i;                  
    reg [5:0]  byte_pos;           

    wire [63:0] len_next = {msg_len[55:0], data_in};   
    wire [63:0] bit_len  = msg_len << 3;               


    reg [511:0] msg1, msg2;
    reg [1:0]   buf_ready;
    reg [1:0]   buf_last;          
    reg         fill_sel;          
    reg         dispatch_sel;      
    wire fill_free = !buf_ready[fill_sel];


    reg  core_busy;

    wire core_done;
    wire [255:0] core_out;

    wire core_rst   = rst | ((state == IDLE) && start);   
    wire core_start = buf_ready[dispatch_sel] && !core_busy;

    wire [511:0] core_data = dispatch_sel ? msg2 : msg1;

    main core (
        .clk  (clk),
        .rst  (core_rst),
        .start(core_start),
        .data (core_data),
        .done (core_done),
        .out  (core_out)
    );


    assign ready = (state == READ_LEN) ||
                   ((state == FILL_DATA) && fill_free);


    reg       take;                
    reg [7:0] nxt_byte;            


    always @(posedge clk or posedge rst) begin

        if (rst) begin
            state        <= IDLE;
            msg_len      <= 64'd0;
            bytes_left   <= 64'd0;
            zeros_left   <= 7'd0;
            N            <= 64'd0;
            i            <= 3'd0;
            byte_pos     <= 6'd0;

            msg1         <= 512'd0;
            msg2         <= 512'd0;
            buf_ready    <= 2'b00;
            buf_last     <= 2'b00;
            fill_sel     <= 1'b0;
            dispatch_sel <= 1'b0;
            core_busy    <= 1'b0;

            done         <= 1'b0;
            out          <= 256'd0;
        end

        else begin

            done <= 1'b0;

            case (state)
                FILL_DATA: begin take = fill_free; nxt_byte = data_in; end
                FILL_MARK: begin take = fill_free; nxt_byte = 8'h80;   end
                FILL_ZERO: begin take = fill_free; nxt_byte = 8'h00;   end
                FILL_LEN : begin take = fill_free;
                                 nxt_byte = bit_len[63 - (i*8) -: 8];  end
                default  : begin take = 1'b0;      nxt_byte = 8'h00;   end
            endcase


            if (core_done) begin
                core_busy               <= 1'b0;
                buf_ready[dispatch_sel] <= 1'b0;
                dispatch_sel            <= ~dispatch_sel;

                if (buf_last[dispatch_sel]) begin
                    out   <= core_out;
                    done  <= 1'b1;
                    state <= IDLE;
                end
            end

            if (core_start)
                core_busy <= 1'b1;


            case (state)

                IDLE: begin
                    if (start) begin
                        msg_len      <= 64'd0;
                        i            <= 3'd0;
                        byte_pos     <= 6'd0;
                        buf_ready    <= 2'b00;
                        buf_last     <= 2'b00;
                        fill_sel     <= 1'b0;
                        dispatch_sel <= 1'b0;
                        core_busy    <= 1'b0;
                        out          <= 256'd0;

                        state <= READ_LEN;
                    end
                end

                // 8 big-endian length bytes, MSB first
                READ_LEN: begin
                    msg_len <= len_next;

                    if (i == 3'd7) begin
                        i     <= 3'd0;
                        state <= CALC;
                    end
                    else begin
                        i <= i + 1'b1;
                    end
                end

                // all padding arithmetic, once
                CALC: begin
                    bytes_left <= msg_len;
                    N          <= (msg_len + 64'd72) >> 6;

                    zeros_left <= (msg_len[5:0] <= 6'd55)
                                ? (7'd55  - {1'b0, msg_len[5:0]})
                                : (7'd119 - {1'b0, msg_len[5:0]});

                    state <= (msg_len == 64'd0) ? FILL_MARK : FILL_DATA;
                end

                // the message itself
                FILL_DATA: begin
                    if (take) begin
                        bytes_left <= bytes_left - 64'd1;

                        if (bytes_left == 64'd1)
                            state <= FILL_MARK;
                    end
                end

                // the single 0x80 byte
                FILL_MARK: begin
                    if (take)
                        state <= (zeros_left == 7'd0) ? FILL_LEN : FILL_ZERO;
                end

                // zero padding, may run across a block boundary
                FILL_ZERO: begin
                    if (take) begin
                        zeros_left <= zeros_left - 7'd1;

                        if (zeros_left == 7'd1)
                            state <= FILL_LEN;
                    end
                end


                FILL_LEN: begin
                    if (take) begin
                        if (i == 3'd7) state <= WAIT_LAST;
                        else           i     <= i + 1'b1;
                    end
                end

                WAIT_LAST: begin
                    // completion is handled by step 2 above
                end

                default: state <= IDLE;

            endcase


            if (take) begin

                if (fill_sel) msg2 <= {msg2[503:0], nxt_byte};
                else          msg1 <= {msg1[503:0], nxt_byte};

                if (byte_pos == 6'd63) begin
                    buf_ready[fill_sel] <= 1'b1;
                    buf_last [fill_sel] <= (N == 64'd1);
                    N        <= N - 64'd1;
                    byte_pos <= 6'd0;
                    fill_sel <= ~fill_sel;
                end
                else begin
                    byte_pos <= byte_pos + 1'b1;
                end
            end

        end
    end

endmodule

        


module sigma(
    input  wire [31:0] x,
    input  wire        sel,
    output wire [31:0] sigma_out
);

    function [31:0] ROTR;
        input [31:0] x;
        input integer n;
        begin
            ROTR = (x >> n) | (x << (32-n));
        end
    endfunction

    wire [31:0] sigma0;
    wire [31:0] sigma1;

    assign sigma0 = ROTR(x,7) ^
                    ROTR(x,18) ^
                    (x >> 3);

    assign sigma1 = ROTR(x,17) ^
                    ROTR(x,19) ^
                    (x >> 10);

    assign sigma_out = (sel == 1'b0) ? sigma0 : sigma1;

endmodule



module T1(
    input  [31:0] e,
    input  [31:0] f,
    input  [31:0] g,
    input  [31:0] h,
    input  [31:0] K,
    input  [31:0] W,

    output [31:0] T1_out
);

    function [31:0] ROTR;
        input [31:0] x;
        input integer n;
        begin
            ROTR = (x >> n) | (x << (32-n));
        end
    endfunction

    wire [31:0] big_sigma1;
    wire [31:0] choose;

    assign big_sigma1 = ROTR(e,6) ^
                        ROTR(e,11) ^
                        ROTR(e,25);

    assign choose = (e & f) ^ (~e & g);

    assign T1_out = h + big_sigma1 +
                    choose + K + W;

endmodule

module T2(
    input  [31:0] a,
    input  [31:0] b,
    input  [31:0] c,

    output [31:0] T2_out
);

    function [31:0] ROTR;
        input [31:0] x;
        input integer n;
        begin
            ROTR = (x >> n) | (x << (32-n));
        end
    endfunction

    wire [31:0] big_sigma0;
    wire [31:0] majority;

    assign big_sigma0 = ROTR(a,2) ^
                        ROTR(a,13) ^
                        ROTR(a,22);

    assign majority = (a & b) ^
                      (a & c) ^
                      (b & c);

    assign T2_out = big_sigma0 + majority;

endmodule




module sha256_k_rom(
    input  wire [5:0] index,
    output reg  [31:0] K
);

    always @(*) begin

        case(index)

            6'd0:  K = 32'h428a2f98;
            6'd1:  K = 32'h71374491;
            6'd2:  K = 32'hb5c0fbcf;
            6'd3:  K = 32'he9b5dba5;
            6'd4:  K = 32'h3956c25b;
            6'd5:  K = 32'h59f111f1;
            6'd6:  K = 32'h923f82a4;
            6'd7:  K = 32'hab1c5ed5;

            6'd8:  K = 32'hd807aa98;
            6'd9:  K = 32'h12835b01;
            6'd10: K = 32'h243185be;
            6'd11: K = 32'h550c7dc3;
            6'd12: K = 32'h72be5d74;
            6'd13: K = 32'h80deb1fe;
            6'd14: K = 32'h9bdc06a7;
            6'd15: K = 32'hc19bf174;

            6'd16: K = 32'he49b69c1;
            6'd17: K = 32'hefbe4786;
            6'd18: K = 32'h0fc19dc6;
            6'd19: K = 32'h240ca1cc;
            6'd20: K = 32'h2de92c6f;
            6'd21: K = 32'h4a7484aa;
            6'd22: K = 32'h5cb0a9dc;
            6'd23: K = 32'h76f988da;

            6'd24: K = 32'h983e5152;
            6'd25: K = 32'ha831c66d;
            6'd26: K = 32'hb00327c8;
            6'd27: K = 32'hbf597fc7;
            6'd28: K = 32'hc6e00bf3;
            6'd29: K = 32'hd5a79147;
            6'd30: K = 32'h06ca6351;
            6'd31: K = 32'h14292967;

            6'd32: K = 32'h27b70a85;
            6'd33: K = 32'h2e1b2138;
            6'd34: K = 32'h4d2c6dfc;
            6'd35: K = 32'h53380d13;
            6'd36: K = 32'h650a7354;
            6'd37: K = 32'h766a0abb;
            6'd38: K = 32'h81c2c92e;
            6'd39: K = 32'h92722c85;

            6'd40: K = 32'ha2bfe8a1;
            6'd41: K = 32'ha81a664b;
            6'd42: K = 32'hc24b8b70;
            6'd43: K = 32'hc76c51a3;
            6'd44: K = 32'hd192e819;
            6'd45: K = 32'hd6990624;
            6'd46: K = 32'hf40e3585;
            6'd47: K = 32'h106aa070;

            6'd48: K = 32'h19a4c116;
            6'd49: K = 32'h1e376c08;
            6'd50: K = 32'h2748774c;
            6'd51: K = 32'h34b0bcb5;
            6'd52: K = 32'h391c0cb3;
            6'd53: K = 32'h4ed8aa4a;
            6'd54: K = 32'h5b9cca4f;
            6'd55: K = 32'h682e6ff3;

            6'd56: K = 32'h748f82ee;
            6'd57: K = 32'h78a5636f;
            6'd58: K = 32'h84c87814;
            6'd59: K = 32'h8cc70208;
            6'd60: K = 32'h90befffa;
            6'd61: K = 32'ha4506ceb;
            6'd62: K = 32'hbef9a3f7;
            6'd63: K = 32'hc67178f2;

            default: K = 32'h00000000;

        endcase

    end

endmodule




module main(
    input  wire         clk,
    input  wire         rst,
    input  wire         start,
    input  wire [511:0] data,
    output reg          done,
    output reg  [255:0] out
);

    localparam IDLE        = 2'b00,
               LOAD        = 2'b01,
               UPDATE_HASH = 2'b10;

    reg [1:0] state;

    reg [511:0] block_reg;
    reg [31:0] W [0:63];

    reg [5:0] i;


    wire [5:0] sigma0_index;
    wire [5:0] sigma1_index;
    wire [5:0] w7_index;
    wire [5:0] w16_index;

    assign sigma0_index = (i >= 6'd16) ? (i - 6'd15) : 6'd0;
    assign sigma1_index = (i >= 6'd16) ? (i - 6'd2)  : 6'd0;
    assign w7_index     = (i >= 6'd16) ? (i - 6'd7)  : 6'd0;
    assign w16_index    = (i >= 6'd16) ? (i - 6'd16) : 6'd0;

    wire [31:0] sigma0_val;
    wire [31:0] sigma1_val;

    sigma sigma0_inst (
        .x(W[sigma0_index]),
        .sel(1'b0),
        .sigma_out(sigma0_val)
    );

    sigma sigma1_inst (
        .x(W[sigma1_index]),
        .sel(1'b1),
        .sigma_out(sigma1_val)
    );

    wire [31:0] W_new;

    assign W_new = sigma1_val
                 + W[w7_index]
                 + sigma0_val
                 + W[w16_index];

    wire [31:0] W_current;

    assign W_current = (i < 6'd16)
                     ? block_reg[511 - (i * 32) -: 32]
                     : W_new;

  reg [31:0] H0, H1, H2, H3,H4, H5, H6, H7;



  reg [31:0] a, b, c, d,e, f, g, h;

    wire [31:0] Ki;

    sha256_k_rom sha_rom (
        .index(i),
        .K(Ki)
    );

    wire [31:0] T1_out;
    wire [31:0] T2_out;

    T1 t1 (
        .e(e),
        .f(f),
        .g(g),
        .h(h),
        .K(Ki),
        .W(W_current),
        .T1_out(T1_out)
    );

    T2 t2 (
        .a(a),
        .b(b),
        .c(c),
        .T2_out(T2_out)
    );

    always @(posedge clk or posedge rst) begin

        if (rst) begin

            state    <= IDLE;
            i        <= 6'd0;
            block_reg <= 512'd0;

            done <= 1'b0;
            out  <= 256'd0;

            H0 <= 32'h6a09e667;
            H1 <= 32'hbb67ae85;
            H2 <= 32'h3c6ef372;
            H3 <= 32'ha54ff53a;
            H4 <= 32'h510e527f;
            H5 <= 32'h9b05688c;
            H6 <= 32'h1f83d9ab;
            H7 <= 32'h5be0cd19;

            a <= 32'd0;
            b <= 32'd0;
            c <= 32'd0;
            d <= 32'd0;
            e <= 32'd0;
            f <= 32'd0;
            g <= 32'd0;
            h <= 32'd0;

        end

        else begin

            done <= 1'b0;

            case (state)

                IDLE: begin

                    if (start) begin

                        block_reg <= data;

                        a <= H0;
                        b <= H1;
                        c <= H2;
                        d <= H3;
                        e <= H4;
                        f <= H5;
                        g <= H6;
                        h <= H7;

                        i <= 6'd0;
                        state <= LOAD;

                    end

                end

                LOAD: begin

                    
                    W[i] <= W_current;

                    a <= T1_out + T2_out;

                    b <= a;
                    c <= b;
                    d <= c;

                    e <= d + T1_out;

                    f <= e;
                    g <= f;
                    h <= g;

                    if (i == 6'd63) begin
                        state <= UPDATE_HASH;
                    end
                    else begin
                        i <= i + 1'b1;
                    end

                end

                UPDATE_HASH: begin

                    H0 <= H0 + a;
                    H1 <= H1 + b;
                    H2 <= H2 + c;
                    H3 <= H3 + d;
                    H4 <= H4 + e;
                    H5 <= H5 + f;
                    H6 <= H6 + g;
                    H7 <= H7 + h;

                    out <= {
                        H0 + a,
                        H1 + b,
                        H2 + c,
                        H3 + d,
                        H4 + e,
                        H5 + f,
                        H6 + g,
                        H7 + h
                    };

                    done  <= 1'b1;
                    state <= IDLE;

                end

                default: begin
                    state <= IDLE;
                end

            endcase

        end

    end

endmodule