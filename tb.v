`timescale 1ns/1ps

module tb;

    reg          clk;
    reg          rst;
    reg          start;
    reg  [7:0]   data_in;
    wire         ready;
    wire         done;
    wire [255:0] out;

    sha256_top dut (
        .clk     (clk),
        .rst     (rst),
        .start   (start),
        .data_in (data_in),
        .done    (done),
        .ready   (ready),
        .out     (out)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    localparam integer MAX_BYTES = 10240;

    reg  [7:0] stream [0:MAX_BYTES-1];
    reg  [7:0] padded [0:MAX_BYTES-1];
    integer    total;
    integer    nblk;

    integer    ptr;
    integer    next_ptr;

    integer    cyc;
    reg        counting;
    integer    blocks_seen;
    integer    rounds;
    integer    done_count;
    integer    done_cyc;
    integer    errors;
    integer    total_errors;

    function [511:0] expected_block;
        input integer b;
        integer k;
        begin
            for (k = 0; k < 64; k = k + 1)
                expected_block[511-8*k -: 8] = padded[64*b + k];
        end
    endfunction

    always @(posedge clk) begin
        if (rst)
            next_ptr = 0;
        else if (ready === 1'b1)
            next_ptr = ptr + 1;
        else
            next_ptr = ptr;

        ptr     <= next_ptr;
        data_in <= (next_ptr < total) ? stream[next_ptr] : 8'hxx;
    end

    always @(posedge clk) begin
        if (rst) begin
            cyc         <= 0;
            counting    <= 1'b0;
            blocks_seen  = 0;
            rounds       = 0;
            done_count   = 0;
            done_cyc     = -1;
            errors       = 0;
        end
        else begin
            if (dut.state == 3'd0 && start === 1'b1) begin
                cyc      <= 0;
                counting <= 1'b1;
            end
            else if (counting) begin
                if (done === 1'b1)
                    counting <= 1'b0;
                else
                    cyc <= cyc + 1;
            end

            if (dut.core.state == 2'b01) begin
                if (dut.core.i == 6'd0) begin
                    if (dut.core.block_reg !== expected_block(blocks_seen)) begin
                        $display("  ERROR: block %0d received by main is wrong", blocks_seen);
                        errors = errors + 1;
                    end
                    blocks_seen = blocks_seen + 1;
                end
                rounds = rounds + 1;
            end

            if (done === 1'b1) begin
                done_count = done_count + 1;
                done_cyc   = cyc;
            end
        end
    end

    task build_message;
        input integer len;
        integer k;
        reg [63:0] bits;
        begin
            for (k = 0; k < 8; k = k + 1)
                stream[k] = len >> (8 * (7 - k));
            for (k = 0; k < len; k = k + 1)
                stream[8 + k] = 8'h61 + (k % 26);
            total = 8 + len;

            nblk = (len + 8) / 64 + 1;
            for (k = 0; k < 64 * nblk; k = k + 1)
                padded[k] = 8'h00;
            for (k = 0; k < len; k = k + 1)
                padded[k] = stream[8 + k];
            padded[len] = 8'h80;
            bits = len * 8;
            for (k = 0; k < 8; k = k + 1)
                padded[64 * nblk - 8 + k] = bits[63 - 8*k -: 8];
        end
    endtask

    task run_test;
        input integer len;
        integer guard;
        integer expected_cyc;
        begin
            @(posedge clk);
            rst <= 1'b1;
            build_message(len);
            repeat (2) @(posedge clk);
            rst <= 1'b0;

            @(posedge clk);
            start <= 1'b1;
            @(posedge clk);
            start <= 1'b0;

            guard = 0;
            while (done_count == 0 && guard < 20000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            repeat (2) @(posedge clk);

            expected_cyc = 140 + 67 * (nblk - 1);

            if (ptr != total) begin
                $display("  ERROR: %0d input bytes accepted, expected %0d", ptr, total);
                errors = errors + 1;
            end
            if (blocks_seen != nblk) begin
                $display("  ERROR: %0d blocks processed, expected %0d", blocks_seen, nblk);
                errors = errors + 1;
            end
            if (rounds != 64 * nblk) begin
                $display("  ERROR: %0d rounds executed, expected %0d", rounds, 64 * nblk);
                errors = errors + 1;
            end
            if (done_count != 1) begin
                $display("  ERROR: done was high for %0d cycles, expected 1", done_count);
                errors = errors + 1;
            end
            else if (done_cyc != expected_cyc) begin
                $display("  ERROR: done at cycle %0d, expected %0d", done_cyc, expected_cyc);
                errors = errors + 1;
            end

            $display("L = %0d bytes, %0d block(s), done at cycle %0d : %0s",
                     len, nblk, done_cyc, (errors == 0) ? "PASS" : "FAIL");
            total_errors = total_errors + errors;
        end
    endtask

    initial begin
        $dumpfile("dump.vcd");
        $dumpvars(1, tb);
        $dumpvars(1, tb.dut);
        $dumpvars(1, tb.dut.core);

        rst          = 1'b1;
        start        = 1'b0;
        data_in      = 8'h00;
        ptr          = 0;
        total        = 0;
        cyc          = 0;
        counting     = 1'b0;
        total_errors = 0;

        run_test(0);
        run_test(1);
        run_test(55);
        run_test(56);
        run_test(119);
        run_test(120);
        run_test(10000);

        $display("OVERALL : %0s", (total_errors == 0) ? "PASS" : "FAIL");
      $finish;
    end

endmodule




// module tb_sha256_top;

//     reg clk, rst, start;
//     reg [7:0] data_in;

//     wire ready, done;
//     wire [255:0] out;

//     integer pass_count;
//     integer fail_count;
//     integer case_count;

//     sha256_top dut (
//         .clk(clk),
//         .rst(rst),
//         .start(start),
//         .data_in(data_in),
//         .ready(ready),
//         .done(done),
//         .out(out)
//     );

//     initial clk = 0;
//     always #5 clk = ~clk;


//     task send_byte;
//         input [7:0] value;
//         begin
//             while (ready !== 1'b1)
//                 @(negedge clk);

//             data_in = value;

//             @(posedge clk);
//             #1;
//         end
//     endtask


//     task run_case;
//         input [63:0] msg_len;
//         input [255:0] expected_hash;

//         integer k, j;

//         begin
//             @(negedge clk);
//             start = 1;

//             @(posedge clk);
//             #1;

//             @(negedge clk);
//             start = 0;

//             for (k = 7; k >= 0; k = k - 1)
//                 send_byte(msg_len >> (k * 8));

//             for (j = 0; j < msg_len; j = j + 1)
//                 send_byte(8'h61);

//             wait(done === 1'b1);
//             #1;

//             case_count = case_count + 1;

//             if (out === expected_hash) begin
//                 pass_count = pass_count + 1;

//                 $display("PASS | Length = %0d", msg_len);
//                 $display("Hash = %064h", out);
//             end
//             else begin
//                 fail_count = fail_count + 1;

//                 $display("FAIL | Length = %0d", msg_len);
//                 $display("Expected = %064h", expected_hash);
//                 $display("Actual   = %064h", out);
//             end
//         end
//     endtask


//     initial begin
//         rst = 1;
//         start = 0;
//         data_in = 0;

//         pass_count = 0;
//         fail_count = 0;
//         case_count = 0;

//         repeat (4) @(posedge clk);

//         @(negedge clk);
//         rst = 0;

//         run_case(
//             64'd0,
//             256'he3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855
//         );

//         run_case(
//             64'd1,
//             256'hca978112ca1bbdcafac231b39a23dc4da786eff8147c4e72b9807785afee48bb
//         );

//         run_case(
//             64'd55,
//             256'h9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318
//         );

//         run_case(
//             64'd56,
//             256'hb35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a
//         );

//         run_case(
//             64'd119,
//             256'h31eba51c313a5c08226adf18d4a359cfdfd8d2e816b13f4af952f7ea6584dcfb
//         );

//         run_case(
//             64'd120,
//             256'h2f3d335432c70b580af0e8e1b3674a7c020d683aa5f73aaaedfdc55af904c21c
//         );

//         run_case(
//             64'd10000,
//             256'h27dd1f61b867b6a0f6e9d8a41c43231de52107e53ae424de8f847b821db4b711
//         );

//         $display("\nTotal tests : %0d", case_count);
//         $display("Passed      : %0d", pass_count);
//         $display("Failed      : %0d", fail_count);

//         $finish;
//     end


//     initial begin
//         #20000000;

//         $display("ERROR: Simulation timeout!");

//         $display("Current DUT state = %0d", dut.state);
//         $display("Message length    = %0d", dut.msg_len);
//         $display("Bytes left        = %0d", dut.bytes_left);
//         $display("Padding zeros     = %0d", dut.zeros_left);
//         $display("Block count       = %0d", dut.N);
//         $display("Byte position     = %0d", dut.byte_pos);

//         $display("Ready             = %b", ready);
//         $display("Done              = %b", done);

//         $display("Buffer ready      = %b", dut.buf_ready);
//         $display("Core busy         = %b", dut.core_busy);
//         $display("Core done         = %b", dut.core_done);

//         $finish;
//     end

// endmodule


