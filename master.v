 module i2c_readdata(
    input       clk,               
    input       rst_n,
    input       en_write,
    input       start_frame,
    input       stop_frame,
    input [7:0] data,  
    input [7:0] data1,
    input [7:0] data2,
    input [7:0] data3,
    input [7:0] data4,
    inout       sda,
    output reg  scl,
    output      done,
    output reg[7:0] data_out,
    output sda1,
    output sda2
);

    // M24C32 EEPROM I2C Timing Parameters (Fast Mode: 400kHz)
    // System Clock: 100MHz (10ns period)
    localparam  DELAY_LOW   = 90;    // SCL LOW: 1.3us @ 100MHz
    localparam  DELAY_HIGH  = 100;     // SCL HIGH: 0.6us @ 100MHz
    localparam  DELAY_SETUP = 60;     // Data setup: 150ns @ 100MHz
    //localparam  DELAY_BUF   = 130;    // Bus free: 1.3us @ 100MHz
    localparam  DELAY_WRITE = 500000; //5ms
    
    reg [20:0]  cnt;
    reg         cnt_clr;
    reg         sda_en;

    // FSM states 
    localparam  WaitEn      = 0,
                PreStart    = 1,
                Start       = 2,
                AfterStart  = 3,
                SetupWrite  = 4,
                WriteHigh   = 5,
                WriteLow    = 6,
                WriteDone   = 7,
                WaitAck     = 8,
                Ack1        = 9,
                Ack2        = 10,
                AckDone     = 11, 
                SetupWrite1 = 12,
                WriteHigh1  = 13,
                WriteLow1   = 14,
                WriteDone1  = 15,
                WaitAck1    = 16,
                Ack11       = 17,
                Ack21       = 18,
                AckDone1    = 19,
                SetupWrite3 = 20,
                WriteHigh3  = 21,
                WriteLow3   = 22,
                WriteDone3  = 23,
                WaitAck3    = 24,
                Ack13       = 25,
                Ack23       = 26,
                AckDone3    = 27,
                SetupWrite4 = 28,
                WriteHigh4  = 29,
                WriteLow4   = 30,
                WriteDone4  = 31,
                WaitAck4    = 32,
                Ack14       = 33,
                Ack24       = 34,
                AckDone4    = 35,
                PreStop1     = 36,
                Stop1        = 37,
                Write_delay     = 38,    
                PreStart1   = 39,
                Start1      = 40,
                AfterStart1 = 41,
                SetupWrite2 = 42,
                WriteHigh2  = 43,
                WriteLow2   = 44,
                WriteDone2  = 45,
                WaitAck2    = 46,
                Ack12       = 47,
                Ack22       = 48,
                AckDone2    = 49,
                PreRead     = 50,
                ReadHigh    = 51,
                ReadLow     = 52,
                ReadDone    = 53,
                SendNackHigh =54,
                SendNackLow = 55,
                PreStop     = 56,
                Stop        = 57,
                Done        = 58;
    
    reg [5:0]   state, next_state;
    reg [3:0]   bit_cnt;
    reg         sda_out;
    wire        sda_z;

    // SDA tri-state control
    assign sda1 = sda_out;
    assign sda2 = sda_z;
    
    IOBUF #(
        .DRIVE(12),
        .IBUF_LOW_PWR("TRUE"),
        .IOSTANDARD("DEFAULT"),
        .SLEW("SLOW")
    ) IOBUF_inst (
        .O(sda_z),
        .IO(sda),
        .I(sda_out),
        .T(sda_en)
    );

    // Counter
    always @(posedge clk, negedge rst_n) begin
        if (!rst_n)
            cnt <= 21'd0;
        else if (cnt_clr)
            cnt <= 21'd0;
        else
            cnt <= cnt + 1'b1;
    end

    // State register
    always @(posedge clk, negedge rst_n) begin
        if (!rst_n)
            state <= WaitEn;
        else
            state <= next_state;
    end

    // Next state logic with proper timing
    always @(*) begin
        if (!rst_n)
            next_state = WaitEn;
        else begin
            case (state)
                WaitEn:      next_state = en_write ? (start_frame ? PreStart : SetupWrite) : WaitEn;
                PreStart:    next_state = (cnt == DELAY_SETUP) ? Start : PreStart;
                Start:       next_state = (cnt == DELAY_HIGH) ? AfterStart : Start;
                AfterStart:  next_state = (cnt == DELAY_LOW ) ? SetupWrite : AfterStart;
                
                SetupWrite:  next_state = (cnt  == DELAY_SETUP) ? WriteHigh : SetupWrite;
                WriteHigh:   next_state = (cnt == DELAY_HIGH) ? WriteLow : WriteHigh;
                WriteLow:    next_state = (cnt == DELAY_LOW && bit_cnt == 4'd8) ? WriteDone : 
                                         ((cnt == DELAY_LOW) ? SetupWrite : WriteLow);
                WriteDone:   next_state = (cnt == DELAY_SETUP) ? WaitAck : WriteDone;
                WaitAck:     next_state = Ack1;
                Ack1:        next_state = (cnt == DELAY_HIGH) ? Ack2 : Ack1;
                Ack2:        next_state = (cnt == DELAY_LOW) ? AckDone : Ack2;
                AckDone:     next_state = (cnt == DELAY_SETUP) ? SetupWrite1 : AckDone;
                
                SetupWrite1: next_state = (cnt == DELAY_SETUP) ? WriteHigh1 : SetupWrite1;
                WriteHigh1:  next_state = (cnt == DELAY_HIGH) ? WriteLow1 : WriteHigh1;
                WriteLow1:   next_state = (cnt == DELAY_LOW && bit_cnt == 4'd8) ? WriteDone1 : 
                                         ((cnt == DELAY_LOW) ? SetupWrite1 : WriteLow1);
                WriteDone1:  next_state = (cnt == DELAY_SETUP) ? WaitAck1 : WriteDone1;
                WaitAck1:    next_state = Ack11;
                Ack11:       next_state = (cnt == DELAY_HIGH) ? Ack21 : Ack11;
                Ack21:       next_state = (cnt == DELAY_LOW) ? AckDone1 : Ack21;
                AckDone1:    next_state = (cnt == DELAY_SETUP) ? SetupWrite3: AckDone1;
                
                SetupWrite3: next_state = (cnt == DELAY_SETUP) ? WriteHigh3 : SetupWrite3;
                WriteHigh3:  next_state = (cnt == DELAY_HIGH) ? WriteLow3 : WriteHigh3;
                WriteLow3:   next_state = (cnt == DELAY_LOW && bit_cnt == 4'd8) ? WriteDone3 : 
                                         ((cnt == DELAY_LOW) ? SetupWrite3 : WriteLow3);
                WriteDone3:  next_state = (cnt == DELAY_SETUP) ? WaitAck3 : WriteDone3;
                WaitAck3:    next_state = Ack13;
                Ack13:       next_state = (cnt == DELAY_HIGH) ? Ack23: Ack13;
                Ack23:       next_state = (cnt == DELAY_LOW) ? AckDone3 : Ack23;
                // FIXED: Add BusFree state before repeated start
                AckDone3:    next_state = (cnt == DELAY_SETUP ) ? SetupWrite4 : AckDone3;
                
                SetupWrite4: next_state = (cnt == DELAY_SETUP) ? WriteHigh4 : SetupWrite4;
                WriteHigh4:  next_state = (cnt == DELAY_HIGH) ? WriteLow4 : WriteHigh4;
                WriteLow4:   next_state = (cnt == DELAY_LOW && bit_cnt == 4'd8) ? WriteDone4 : 
                                         ((cnt == DELAY_LOW) ? SetupWrite4 : WriteLow4);
                WriteDone4:  next_state = (cnt == DELAY_SETUP) ? WaitAck4 : WriteDone4;
                WaitAck4:    next_state = Ack14;
                Ack14:       next_state = (cnt == DELAY_HIGH) ? Ack24: Ack14;
                Ack24:       next_state = (cnt == DELAY_LOW) ? AckDone4 : Ack24;
                // FIXED: Add BusFree state before repeated start
                AckDone4:    next_state = (cnt == DELAY_SETUP) ? PreStop1 : AckDone4;
                PreStop1:     next_state = (cnt == DELAY_HIGH) ? Stop1 : PreStop1;
                Stop1:        next_state = (cnt == DELAY_HIGH)? Write_delay: Stop1;
                
                // NEW: Bus free time with SCL and SDA high
                Write_delay:     next_state = (cnt == DELAY_WRITE && start_frame) ? PreStart1 : Write_delay;
                
                PreStart1:   next_state = (cnt == DELAY_SETUP) ? Start1 : PreStart1;
                Start1:      next_state = (cnt == DELAY_HIGH) ? AfterStart1 : Start1;
                AfterStart1: next_state = (cnt == DELAY_LOW) ? SetupWrite2 : AfterStart1;
                
                SetupWrite2: next_state = (cnt == DELAY_SETUP) ? WriteHigh2 : SetupWrite2;
                WriteHigh2:  next_state = (cnt == DELAY_HIGH) ? WriteLow2 : WriteHigh2;
                WriteLow2:   next_state = (cnt == DELAY_LOW && bit_cnt == 4'd8) ? WriteDone2 : 
                                         ((cnt == DELAY_LOW) ? SetupWrite2 : WriteLow2);
                WriteDone2:  next_state = (cnt == DELAY_SETUP) ? WaitAck2 : WriteDone2;
                WaitAck2:    next_state = Ack12;
                Ack12:       next_state = (cnt == DELAY_HIGH) ? Ack22 : Ack12;
                Ack22:       next_state = (cnt == DELAY_LOW) ? AckDone2 : Ack22;
                AckDone2:    next_state = (cnt == DELAY_SETUP) ? PreRead : AckDone2;
                
                // FIXED: PreRead now properly transitions
                PreRead:     next_state = ReadHigh;  // Go directly, cnt is reset
                ReadHigh:    next_state = (cnt == DELAY_HIGH) ? ReadLow : ReadHigh;
                ReadLow:     next_state = (cnt == DELAY_LOW && bit_cnt == 4'd8) ? ReadDone : 
                                         ((cnt == DELAY_LOW) ? PreRead : ReadLow);
                ReadDone:    next_state = (cnt == DELAY_SETUP) ? SendNackHigh : ReadDone;
                SendNackHigh: next_state = (cnt == DELAY_HIGH) ? SendNackLow : SendNackHigh;
                SendNackLow: next_state = (cnt == DELAY_LOW) ? PreStop : SendNackLow;
                PreStop:     next_state = (cnt == DELAY_HIGH) ? Stop : PreStop;
                Stop:        next_state = (cnt == DELAY_HIGH) ? Done : Stop;
                Done:        next_state = WaitEn;
                default:     next_state = WaitEn;
            endcase
        end
    end   

    // Output logic with proper I2C timing
    always @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            sda_en  <= 1'b1;
            cnt_clr <= 1'b1;
            sda_out <= 1'b1;
            scl     <= 1'b1;
            data_out <= 8'd0;
        end else begin
            case (state)
                WaitEn: begin
                    sda_en  <= 1'b1;
                    sda_out <= 1'b1;
                    scl     <= 1'b1;
                    cnt_clr <= 1'b1;
                end
                
                // START CONDITION
                PreStart: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b1;
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                Start: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b0;
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                AfterStart: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b0;
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                
                // WRITE DATA (Device Address + W)
                SetupWrite: begin
                    sda_en  <= 1'b0;
                    sda_out <= data[7-bit_cnt];
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                WriteHigh: begin
                    sda_en  <= 1'b0;
                    sda_out <= data[7-bit_cnt];
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                WriteLow: begin
                    sda_en  <= 1'b0;
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                WriteDone: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                // RECEIVE ACK
                WaitAck: begin
                    cnt_clr <= 1'b1;
                    sda_en  <= 1'b1;
                    scl     <= 1'b0;
                end
                Ack1: begin
                    scl     <= 1'b1;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                Ack2: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                AckDone: begin 
                    sda_en  <= 1'b0;
                    scl     <= 1'b0;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                // WRITE DATA1 (Memory Address MSB)
                SetupWrite1: begin
                    sda_en  <= 1'b0;
                    sda_out <= data1[7-bit_cnt];
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                WriteHigh1: begin
                    sda_en  <= 1'b0;
                    sda_out <= data1[7-bit_cnt];
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                WriteLow1: begin
                    sda_en  <= 1'b0;
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                WriteDone1: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                WaitAck1: begin
                    cnt_clr <= 1'b1;
                    sda_en  <= 1'b1;
                    scl     <= 1'b0;
                end
                Ack11: begin
                    scl     <= 1'b1;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                Ack21: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                AckDone1: begin 
                    sda_en  <= 1'b0;
                    sda_out <= 1'b1;
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                // WRITE DATA3 (Memory Address LSB)
                SetupWrite3: begin
                    sda_en  <= 1'b0;
                    sda_out <= data3[7-bit_cnt];
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                WriteHigh3: begin
                    sda_en  <= 1'b0;
                    sda_out <= data3[7-bit_cnt];
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                WriteLow3: begin
                    sda_en  <= 1'b0;
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                WriteDone3: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                WaitAck3: begin
                    cnt_clr <= 1'b1;
                    sda_en  <= 1'b1;
                    scl     <= 1'b0;
                end
                Ack13: begin
                    scl     <= 1'b1;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                Ack23: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                AckDone3: begin 
                    sda_en  <= 1'b0;
                    scl     <= 1'b0;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                 SetupWrite4: begin
                    sda_en  <= 1'b0;
                    sda_out <= data4[7-bit_cnt];
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                WriteHigh4: begin
                    sda_en  <= 1'b0;
                    sda_out <= data4[7-bit_cnt];
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                WriteLow4: begin
                    sda_en  <= 1'b0;
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                WriteDone4: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                // RECEIVE ACK
                WaitAck4: begin
                    cnt_clr <= 1'b1;
                    sda_en  <= 1'b1;
                    scl     <= 1'b0;
                end
                Ack14: begin
                    scl     <= 1'b1;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                Ack24: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                AckDone4: begin 
                    sda_en  <= 1'b0;
                    scl     <= 1'b0;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
               PreStop1: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b0;
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end   
                Stop1: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b1;
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1)? 1'b1 : 1'b0;
                end
               
                Write_delay: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b1;    // SDA high
                    scl     <= 1'b1;    // SCL high
                    cnt_clr <= (cnt == DELAY_WRITE-1) ? 1'b1 : 1'b0;
                end
                
                // REPEATED START
                PreStart1: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b1;
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                Start1: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b0;
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                AfterStart1: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b0;
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                
                // WRITE DATA2 (Device Address + R)
                SetupWrite2: begin
                    sda_en  <= 1'b0;
                    sda_out <= data2[7-bit_cnt];
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                WriteHigh2: begin
                    sda_en  <= 1'b0;
                    sda_out <= data2[7-bit_cnt];
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                WriteLow2: begin
                    sda_en  <= 1'b0;
                    scl     <= 1'b0;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                WriteDone2: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                WaitAck2: begin
                    cnt_clr <= 1'b1;
                    sda_en  <= 1'b1;
                    scl     <= 1'b0;
                end
                Ack12: begin
                    scl     <= 1'b1;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                Ack22: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                AckDone2: begin      
                    sda_en  <= 1'b0;
                    scl     <= 1'b0;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                // READ DATA - FIXED SAMPLING!
                PreRead: begin
                    sda_en  <= 1'b1;    // Release SDA
                    scl     <= 1'b0;    // Keep SCL low
                    cnt_clr <= 1'b1;
                   // cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;    // CRITICAL: Reset counter for ReadHigh!
                end
                ReadHigh: begin
                    scl     <= 1'b1;
                    sda_en  <= 1'b1;
                    // FIXED: Now cnt starts from 0, so sampling is correct
                    if (cnt == (DELAY_HIGH/2))
                        data_out[7-bit_cnt] <= sda_z; 
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                ReadLow: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b1;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                ReadDone: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b0;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_SETUP-1) ? 1'b1 : 1'b0;
                end
                
                // SEND NACK
                SendNackHigh: begin
                    scl     <= 1'b1;
                    sda_en  <= 1'b0;
                    sda_out <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                SendNackLow: begin
                    scl     <= 1'b0;
                    sda_en  <= 1'b0;
                    sda_out <= 1'b0;
                    cnt_clr <= (cnt == DELAY_LOW-1) ? 1'b1 : 1'b0;
                end
                
                // STOP CONDITION
                PreStop: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b0;
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end   
                Stop: begin
                    sda_en  <= 1'b0;
                    sda_out <= 1'b1;
                    scl     <= 1'b1;
                    cnt_clr <= (cnt == DELAY_HIGH-1) ? 1'b1 : 1'b0;
                end
                Done: begin
                    sda_en  <= 1'b1;
                    sda_out <= 1'b1;
                    scl     <= 1'b1;
                    cnt_clr <= 1'b1;
                end
            endcase
        end
    end
  
    // Bit counter - FIXED
    always @(posedge clk, negedge rst_n) begin
        if (!rst_n)
            bit_cnt <= 4'd0;
        else begin
            case (state)
                WriteLow:   bit_cnt <= (cnt == DELAY_LOW-1) ? bit_cnt + 1 : bit_cnt;
                WriteLow1:  bit_cnt <= (cnt == DELAY_LOW-1) ? bit_cnt + 1 : bit_cnt;
                WriteLow2:  bit_cnt <= (cnt == DELAY_LOW-1) ? bit_cnt + 1 : bit_cnt;
                WriteLow3:  bit_cnt <= (cnt == DELAY_LOW-1) ? bit_cnt + 1 : bit_cnt;
                WriteLow4:  bit_cnt <= (cnt == DELAY_LOW-1) ? bit_cnt + 1 : bit_cnt;
                ReadLow:    bit_cnt <= (cnt == DELAY_LOW-1) ? bit_cnt + 1 : bit_cnt;
                
                // Clear at proper transitions
                WaitEn, Done: bit_cnt <= 4'd0;
                WriteDone, WriteDone1, WriteDone2, WriteDone3,WriteDone4: bit_cnt <= 4'd0;
                ReadDone: bit_cnt <= 4'd0;
                
                default: bit_cnt <= bit_cnt;
            endcase
        end
    end 

    assign done = (state == Done);

endmodule