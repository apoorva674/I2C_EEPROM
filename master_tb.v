`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 20.11.2025 05:46:06
// Design Name: 
// Module Name: master tb
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////
`timescale 1ns/1ps

module tb_i2c_readdata;

    // --------------------------
    // DUT signals
    // --------------------------
    reg clk;
    reg rst_n;
    reg en_write;
    reg start_frame;
    reg stop_frame;

    reg [7:0] data;
    reg [7:0] data1;
    reg [7:0] data2;
    reg [7:0] data3;
    reg [7:0] data4;
   
    wire scl;
    wire sda;
    wire done;
    //wire sda_en;
    wire [7:0] data_out;

    // --------------------------
    // Pull-ups for I2C lines
    // --------------------------
    pullup(sda);
    pullup(scl);

    // --------------------------
    // Instantiate DUT
    // --------------------------
    i2c_readdata dut(
        .clk(clk),
        .rst_n(rst_n),
        .en_write(en_write),
        .start_frame(start_frame),
        .stop_frame(stop_frame),
        .data(data),
        .data1(data1),
        .data2(data2),
        .data3(data3),
        .data4(data4),
        .sda(sda),
        .scl(scl),
        .done(done),
        //.sda_en(sda_en),
        .data_out(data_out)
    );

    // --------------------------
    // Clock generation
    // --------------------------
    initial begin
        clk = 0;
        forever #5 clk = ~clk;  // 100 MHz clock
    end

    
   
    // --------------------------
    // Stimulus
    // --------------------------
    initial begin
        $display("\n--- I2C Read/Write TB Started ---\n");

        // Initial values
        rst_n = 0;
        en_write = 0;
        start_frame = 0;
        stop_frame = 0;
        data = 8'hA0;     // device address + write
        data1 = 8'hFF;    // register address
        data2 = 8'hA1;
        data3 = 8'hAA;
        data4 = 8'h55;
            // device address + read

      

        #100;
        rst_n = 1;

        #1000;
        en_write = 1;
        start_frame = 1;

    
        // ---------------- STOP FRAME ---------------------
        stop_frame = 1;

        @(posedge done);


        #10000000;
        $finish;
    end

endmodule

