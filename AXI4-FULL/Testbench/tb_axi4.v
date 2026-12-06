
`timescale 1ns/1ps

module tb_slave0;

    reg aclk = 0;
    reg aresetn = 0;

    reg start_wr = 0;
    reg start_rd = 0;
    reg win_valid = 0;

    reg [31:0] cmd_addr = 32'h10;
    reg [31:0] win_data = 0;

    wire win_ready, wr_done, rd_valid, rd_last, rd_done;
    wire [3:0] wr_id, rd_id;
    wire [1:0] wr_resp, rd_resp;
    wire [31:0] rd_data;

    reg [31:0] data [0:3];

    integer i;
    integer errors = 0;

    // Clock generation: 10 ns period
    always #5 aclk = ~aclk;

    // DUT
    axi4_top dut (
        .aclk(aclk),
        .aresetn(aresetn),

        .start_wr(start_wr),
        .start_rd(start_rd),

        .cmd_addr(cmd_addr),
        .cmd_len(8'd3),
        .cmd_size(3'd2),
        .cmd_burst(2'b01),
        .cmd_id(4'd1),

        .cmd_lock(1'b0),
        .cmd_cache(4'd0),
        .cmd_prot(3'd0),
        .cmd_qos(4'd0),
        .cmd_region(4'd0),

        .win_valid(win_valid),
        .win_data(win_data),
        .win_strb(4'b1111),
        .win_ready(win_ready),

        .wr_done(wr_done),
        .wr_id(wr_id),
        .wr_resp(wr_resp),

        .rd_valid(rd_valid),
        .rd_data(rd_data),
        .rd_last(rd_last),
        .rd_id(rd_id),
        .rd_resp(rd_resp),
        .rd_done(rd_done)
    );

    initial begin

        // Test data
        data[0] = 32'h11111111;
        data[1] = 32'h22222222;
        data[2] = 32'h33333333;
        data[3] = 32'h44444444;

        // Waveform generation
        $dumpfile("tb_slave0.vcd");
        $dumpvars(0, tb_slave0);

        $display("--------------------------------");
        $display("       AXI4 SLAVE 0 TEST");
        $display("--------------------------------");

        // Reset
        repeat (2) @(negedge aclk);
        aresetn = 1;

        // WRITE TRANSACTION
        @(negedge aclk);
        start_wr = 1;

        @(negedge aclk);
        start_wr = 0;

        i = 0;

        while (i < 4) begin

            win_valid = 1;
            win_data = data[i];

            #1;

            if (win_ready) begin
                $display("WRITE beat %0d : %h", i, win_data);
                i = i + 1;
            end

            @(negedge aclk);
        end

        win_valid = 0;

        wait(wr_done);

        $display("WRITE RESPONSE: %b", wr_resp);
        $display("WRITE ID: %d", wr_id);

        if (wr_resp !== 2'b00 || wr_id !== 4'd1)
            errors = errors + 1;

        // READ TRANSACTION
        @(negedge aclk);
        start_rd = 1;

        @(negedge aclk);
        start_rd = 0;

        i = 0;

while (i < 4) begin

    @(posedge aclk);

    if (rd_valid) begin

        $display("READ beat %0d : data = %h, last = %b",
                 i, rd_data, rd_last);

        if (rd_data !== data[i] ||
            rd_resp !== 2'b00 ||
            rd_id !== 4'd1 ||
            rd_last !== (i == 3)) begin

            errors = errors + 1;

            $display("ERROR: Read mismatch at beat %0d", i);
        end

        i = i + 1;
    end

end
        // RESULT
        if (errors == 0)
            $display("SLAVE 0 TEST PASSED");
        else
            $display("SLAVE 0 TEST FAILED: %0d errors", errors);

        #20;
        $finish;

    end

    // Timeout protection
    initial begin
        #2000;
        $display("SLAVE 0 TEST TIMEOUT");
        $finish;
    end

endmodule
