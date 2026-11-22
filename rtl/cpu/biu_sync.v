//
//  biu_sync.v: MCL86 Bus Interface Unit with a synchronous request/acknowledge bus.
//
//  Derived from MicroCore Labs' biu_min.v (upstream fc24eab, in rtl/mcl86/). Everything the EU
//  sees is kept line for line: segment registers and their 2-clock pipeline, the 4-byte
//  prefetch queue, request capture and BIU_DONE timing, write-data and return-data steering,
//  the NMI/INTR capture. What changed:
//    - biu_min times each 8088 T-state with fixed core-clock gaps sized for a ~100 MHz core
//      against a 4.77 MHz CLK pin (about 78 core clocks per byte). Here one byte transfer is a
//      handshake: bus_req with bus_addr/bus_we/bus_io/bus_inta/bus_wdata, held until bus_ack
//      (one cycle; bus_rdata valid with it). Halt cycles don't use the bus.
//    - the cycle-accuracy counter decrements once every cc_div core clocks (cc_div = 9 at
//      42.95 MHz is 4.77 MHz, 6 is 7.16 MHz); turbo forces BIU_CLK_COUNTER_ZERO.
//    - INTR is sampled every core clock instead of on CLK rising edges.
//    - code fetches don't overwrite BIU_RETURN_DATA (see the steering state below).
//  Word transfers are still two byte cycles, the second at addr_out_temp[15:0] + 1 as in
//  biu_min.
//
//------------------------------------------------------------------------
//
// Copyright (c) 2020 Ted Fried
// 
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
// 
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
// 
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
module biu_sync
  (  
    input               CORE_CLK_INT,           // Core Clock

    input               RESET_INT,
    input               NMI,
    input               INTR,

    input               turbo,                  // 1: no cycle-accuracy stalls
    input  [7:0]        cc_div,                 // core clocks per 8088 clock (>= 1)

    output reg          bus_req,                // synchronous byte bus
    output reg  [19:0]  bus_addr,
    output reg          bus_we,
    output reg          bus_io,
    output reg          bus_inta,               // interrupt acknowledge (two per INTR)
    output reg          bus_second,             // second byte of a word / second INTA
    output reg  [7:0]   bus_wdata,
    input               bus_ack,
    input  [7:0]        bus_rdata,

    
    input  [15:0]       EU_BIU_COMMAND,         // EU to BIU Signals
    input  [15:0]       EU_BIU_DATAOUT,
    input  [15:0]       EU_REGISTER_R3,
    input               EU_PREFIX_LOCK,
    
    
    output              BIU_DONE,               // BIU to EU Signals
    output              BIU_CLK_COUNTER_ZERO,
    output [1:0]        BIU_SEGMENT,
    output              BIU_NMI_CAUGHT,
    input               BIU_NMI_DEBOUNCE,
    output reg          BIU_INTR,

    output [7:0]        PFQ_TOP_BYTE,
    output              PFQ_EMPTY,
    output[15:0]        PFQ_ADDR_OUT,

    output [15:0]       BIU_REGISTER_ES,
    output [15:0]       BIU_REGISTER_SS,
    output [15:0]       BIU_REGISTER_CS,
    output [15:0]       BIU_REGISTER_DS,
    output [15:0]       BIU_REGISTER_RM,
    output [15:0]       BIU_REGISTER_REG,
    output [15:0]       BIU_RETURN_DATA
    

  );

//------------------------------------------------------------------------
      

// Internal Signals

reg   biu_done_int;
reg   byte_num;
reg   eu_biu_req_caught;
reg   eu_biu_req_d1;
reg   eu_prefix_lock_d1;
reg   eu_prefix_lock_d2;
reg   intr_d1;
reg   intr_d2;
reg   intr_d3;
reg   nmi_caught;
reg   nmi_d1;
reg   nmi_d2;
reg   nmi_d3;
reg   pfq_write;
reg   word_cycle;
wire  eu_biu_req;
wire  eu_prefix_seg;
wire  pfq_empty;
reg  [19:0] addr_out_temp;
reg  [7:0]  biu_state;
reg  [15:0] biu_register_cs;
reg  [15:0] biu_register_es;
reg  [15:0] biu_register_ss;
reg  [15:0] biu_register_ds;
reg  [15:0] biu_register_rm;
reg  [15:0] biu_register_reg;
reg  [15:0] biu_register_cs_d1;
reg  [15:0] biu_register_es_d1;
reg  [15:0] biu_register_ss_d1;
reg  [15:0] biu_register_ds_d1;
reg  [15:0] biu_register_rm_d1;
reg  [15:0] biu_register_reg_d1;
reg  [15:0] biu_register_cs_d2;
reg  [15:0] biu_register_es_d2;
reg  [15:0] biu_register_ss_d2;
reg  [15:0] biu_register_ds_d2;
reg  [15:0] biu_register_rm_d2;
reg  [15:0] biu_register_reg_d2;
reg  [15:0] biu_return_data_int;
reg  [15:0] biu_return_data_int_d1;
reg  [15:0] biu_return_data_int_d2;
reg  [12:0] clock_cycle_counter;
reg  [7:0]  cc_tick;                    // core clocks until the next 8088 clock
reg  [15:0] eu_register_r3_d;
reg  [7:0]  latched_data_in;
reg  [15:0] pfq_addr_out;
reg  [7:0]  pfq_entry0;
reg  [7:0]  pfq_entry1;
reg  [7:0]  pfq_entry2;
reg  [7:0]  pfq_entry3;
reg  [15:0] pfq_addr_in;
reg  [7:0]  pfq_top_byte_int_d1;
reg  [15:0] pfq_addr_out_d1;
reg  [2:0]  s_bits;
wire [15:0] biu_muxed_segment;   
wire [1:0]  biu_segment;    
wire [1:0]  eu_biu_strobe;
wire [1:0]  eu_biu_segment;
wire [4:0]  eu_biu_req_code;
wire [1:0]  eu_qs_out;
wire [1:0]  eu_segment_override_value; 
wire [7:0]  pfq_top_byte_int;

  
//------------------------------------------------------------------------
//
// BIU  Combinationals
//
//------------------------------------------------------------------------

// Outputs to the EU
//
assign BIU_DONE                 = biu_done_int;
assign PFQ_EMPTY                = pfq_empty;
assign PFQ_ADDR_OUT             = pfq_addr_out_d1; 
assign BIU_SEGMENT              = biu_segment;
assign BIU_REGISTER_ES          = biu_register_es_d2;
assign BIU_REGISTER_SS          = biu_register_ss_d2;
assign BIU_REGISTER_CS          = biu_register_cs_d2;
assign BIU_REGISTER_DS          = biu_register_ds_d2;
assign BIU_REGISTER_RM          = biu_register_rm_d2;
assign BIU_REGISTER_REG         = biu_register_reg_d2;
assign BIU_RETURN_DATA          = biu_return_data_int_d2;
assign BIU_NMI_CAUGHT           = nmi_caught;



// Input signals from the EU requesting BIU processing.
//  eu_biu_strobe[1:0] are available for only one clock cycle and cause BIU to take immediate action.
//  eu_biu_req stays asserted until the BIU is available to service the request.
//  
assign eu_prefix_seg                   = EU_BIU_COMMAND[14];
assign eu_biu_strobe[1:0]              = EU_BIU_COMMAND[13:12]; // 01=opcode fetch 10=clock load 11=load segment register(eu_biu_req_code has the regiter#)
assign eu_biu_segment[1:0]             = EU_BIU_COMMAND[11:10];
assign eu_biu_req                      = EU_BIU_COMMAND[9];
assign eu_biu_req_code                 = EU_BIU_COMMAND[8:4];
assign eu_qs_out[1:0]                  = EU_BIU_COMMAND[3:2];  // Updated for every opcode fetch using biu_strobe and Jump request using eu_biu_rq
assign eu_segment_override_value[1:0]  = EU_BIU_COMMAND[1:0];



// Select either the current EU Segment or the Segment Override value.
assign biu_segment =  (eu_prefix_seg==1'b1) ? eu_segment_override_value  : eu_biu_segment;  

                                                   
assign biu_muxed_segment = (biu_segment==2'b00) ? biu_register_es :
                           (biu_segment==2'b01) ? biu_register_ss :
                           (biu_segment==2'b10) ? biu_register_cs :
                                                  biu_register_ds ;

                                                            
// Steer the Prefetch Queue to the EU
assign pfq_top_byte_int = (pfq_addr_out[1:0]==2'b00) ? pfq_entry0 : 
                      (pfq_addr_out[1:0]==2'b01) ? pfq_entry1 : 
                      (pfq_addr_out[1:0]==2'b10) ? pfq_entry2 : 
                                                   pfq_entry3 ;
  
assign PFQ_TOP_BYTE = pfq_top_byte_int_d1;  

// Generate the Prefetch Queue Flags
assign pfq_full  = ( (pfq_addr_in[2]!=pfq_addr_out[2]) && (pfq_addr_in[1:0]==pfq_addr_out[1:0]) ) ?  1'b1 : 1'b0;
assign pfq_empty = ( (pfq_addr_in[2]==pfq_addr_out[2]) && (pfq_addr_in[1:0]==pfq_addr_out[1:0]) ) ?  1'b1 : 1'b0;


// Instruction cycle accuracy counter. This can be tied to '1' to disable x86 cycle compatibiliy.
assign BIU_CLK_COUNTER_ZERO = (turbo==1'b1 || clock_cycle_counter==13'h0000) ? 1'b1 : 1'b0;


                                                        
//------------------------------------------------------------------------
//
// BIU State Machine
//
//------------------------------------------------------------------------
//

always @(posedge CORE_CLK_INT)
begin : BIU_STATE_MACHINE

  if (RESET_INT==1'b1)
    begin
      nmi_d1 <= 'h0;
      nmi_d2 <= 'h0;
      nmi_d3 <= 'h0;
      nmi_caught <= 'h0;
      eu_register_r3_d <= 'h0;
      eu_biu_req_caught <= 'h0;
      biu_register_cs <= 16'hFFFF;
      biu_register_es <= 'h0;
      biu_register_ss <= 'h0;
      biu_register_ds <= 'h0;
      biu_register_rm <= 'h0;
      biu_register_reg <= 'h0;
      clock_cycle_counter <= 'h0;
      pfq_addr_out <= 'h0;
      pfq_entry0 <= 'h0;
      pfq_entry1 <= 'h0;
      pfq_entry2 <= 'h0;
      pfq_entry3 <= 'h0;
      biu_state <= 8'hD0;
      pfq_write <= 'h0;
      pfq_addr_in <= 'h0;
      biu_return_data_int <= 'h0;
      biu_done_int <= 'h0;
      eu_biu_req_d1 <= 'h0;
      latched_data_in <= 'h0;
      addr_out_temp <= 'h0;
      s_bits <= 3'b111;
      cc_tick <= 'h0;
      word_cycle <= 1'b0;
      byte_num <= 1'b0;
      BIU_INTR <= 'h0;
      eu_prefix_lock_d1 <= 'h0;
      eu_prefix_lock_d2 <= 'h0;
      intr_d1 <= 'h0;
      intr_d2 <= 'h0;
      intr_d3 <= 'h0;    
      
      bus_req <= 1'b0;
      bus_addr <= 'h0;
      bus_we <= 1'b0;
      bus_io <= 1'b0;
      bus_inta <= 1'b0;
      bus_second <= 1'b0;
      bus_wdata <= 'h0;
      
    end
    
else    
  begin     

  
    // Register pipelining
    
    nmi_d1 <= NMI;
    nmi_d2 <= nmi_d1;
    nmi_d3 <= nmi_d2;
    
    intr_d1 <= INTR;
    intr_d2 <= intr_d1;
    intr_d3 <= intr_d2;
    
    
    // These signals may be pipelined from zero to two clocks.
    // They are currently pipelined by two clocks.
    biu_register_es_d1   <= biu_register_es;
    biu_register_ss_d1   <= biu_register_ss;      
    biu_register_cs_d1   <= biu_register_cs;      
    biu_register_ds_d1   <= biu_register_ds; 
    biu_register_rm_d1   <= biu_register_rm; 
    biu_register_reg_d1  <= biu_register_reg;
    biu_register_es_d2   <= biu_register_es_d1;
    biu_register_ss_d2   <= biu_register_ss_d1;       
    biu_register_cs_d2   <= biu_register_cs_d1;       
    biu_register_ds_d2   <= biu_register_ds_d1; 
    biu_register_rm_d2   <= biu_register_rm_d1; 
    biu_register_reg_d2  <= biu_register_reg_d1;
        

    // These signals may be pipelined from zero to one clock.
    // They are currently pipelined by one clock.
    pfq_top_byte_int_d1 <= pfq_top_byte_int;     
    pfq_addr_out_d1 <= pfq_addr_out;

    
    // This signal may be pipelined any number of clocks as 
    // long as is stable before BIU_DONE is asserted.
    biu_return_data_int_d1 <= biu_return_data_int;
    biu_return_data_int_d2 <= biu_return_data_int_d1;

    
      
    // NMI caught on it's rising edge
    if (nmi_d3==1'b0 && nmi_d2==1'b0 && nmi_d1==1'b1)
      begin
        nmi_caught <= 1'b1;
      end
    else if (BIU_NMI_DEBOUNCE==1'b1)
      begin
        nmi_caught <= 1'b0;
      end

    // INTR: sampled every core clock (there is no CLK pin here)
    BIU_INTR <= intr_d3;
    
    eu_prefix_lock_d1 <= EU_PREFIX_LOCK;
    eu_prefix_lock_d2 <= eu_prefix_lock_d1;               

    
    // Register pipelining in and out of the BIU.
    eu_register_r3_d <= EU_REGISTER_R3;
        


    // Capture a bus request from the EU
    eu_biu_req_d1 <= eu_biu_req;
    if (eu_biu_req_d1==1'b0 && eu_biu_req==1'b1)
      begin
        eu_biu_req_caught <= 1'b1;
      end
    else if (biu_done_int==1'b1)
      begin
        eu_biu_req_caught <= 1'b0;
      end
                    

    
    // Strobe from EU to update the segment and addressing registers
    if (eu_biu_strobe==2'b11)
      begin
        case (eu_biu_req_code[2:0])  // synthesis parallel_case
          3'h0 : biu_register_es      <= EU_BIU_DATAOUT[15:0];
          3'h1 : biu_register_ss      <= EU_BIU_DATAOUT[15:0];
          3'h2 : biu_register_cs      <= EU_BIU_DATAOUT[15:0];
          3'h3 : biu_register_ds      <= EU_BIU_DATAOUT[15:0];
          3'h4 : biu_register_rm      <= EU_BIU_DATAOUT[15:0];
          3'h5 : biu_register_reg     <= EU_BIU_DATAOUT[15:0];
          default :  ;
        endcase
      end   

    
    // Strobe from EU to set the 8088 clock cycle counter
    if (eu_biu_strobe==2'b10)
      begin
        clock_cycle_counter <= EU_BIU_DATAOUT[12:0];
      end
    else if (clock_cycle_counter!=13'h0000 && cc_tick==8'h00)
      begin
        clock_cycle_counter <= clock_cycle_counter - 1;
      end

    // One 8088 clock every cc_div core clocks
    if (cc_tick==8'h00 || eu_biu_strobe==2'b10)
      cc_tick <= cc_div - 8'h01;
    else
      cc_tick <= cc_tick - 8'h01;
        


    // Prefetch Queue 
    // --------------
    // Increment the output address of the queue upon EU fetch request strobe.
    // Update/flush the Prefetch Queue when the EU asserts the Jump request.
    // Increment the input address during prefetch queue fetches.
    //---------------------------------------------------------------------------------
    if (eu_biu_req_caught==1'b1 && eu_biu_req_code==5'h19) 
      begin
        pfq_addr_out <= eu_register_r3_d; // Update the prefetch queue to the new address.
      end    
    else if (eu_biu_strobe==2'b01 && pfq_empty==1'b0)
      begin  
        pfq_addr_out <= pfq_addr_out + 1;  // Increment the current IP - Instruction Pointer
      end                         
        
        
    if (eu_biu_req_caught==1'b1 && eu_biu_req_code==5'h19) 
      begin
        pfq_addr_in <= eu_register_r3_d; // Update the prefetch queue to the new address.
      end    
    else if (pfq_write==1'b1)
      begin  
        pfq_addr_in <= pfq_addr_in + 1;
      end                         
      
      
      
    // Write to the selected prefetch queue entry.
    if (pfq_write==1'b1)
      begin
        case (pfq_addr_in[1:0])  // synthesis parallel_case
          2'b00 : pfq_entry0 <= latched_data_in[7:0];
          2'b01 : pfq_entry1 <= latched_data_in[7:0];
          2'b10 : pfq_entry2 <= latched_data_in[7:0];
          2'b11 : pfq_entry3 <= latched_data_in[7:0];
          default :  ;
          endcase    
      end       
      

      
      
    
    // 8088 BIU State Machine
    // ----------------------
    
    biu_state <= biu_state + 1'b1;
    case (biu_state) // synthesis parallel_case
      
      8'h00 : begin
                // Debounce signals
                pfq_write <= 1'b0;
                byte_num <= 1'b0;   
                word_cycle <= 1'b0;     
                

                if (eu_biu_req_caught==1'b1)
                  begin                 
                        
                    case (eu_biu_req_code)  // synthesis parallel_case
                                        
                      // Interrupt ACK Cycle 
                      8'h16 : begin                   
                                addr_out_temp <= { 4'h0 , eu_register_r3_d[15:0] };
                                //AD_OE <= 'h0;                   
                                word_cycle <= 1'b1;
                                s_bits <= 3'b000;
                                biu_state <= 8'h01;
                              end
                                  
                      // IO Byte Read 
                      8'h08 : begin
                                addr_out_temp <= { 4'h0 , eu_register_r3_d[15:0] };
                                s_bits <= 3'b001;
                                biu_state <= 8'h01;
                              end
                                 
                      // IO Word Read 
                      8'h1A : begin
                                addr_out_temp <= { 4'h0 , eu_register_r3_d[15:0] };
                                word_cycle <= 1'b1; 
                                s_bits <= 3'b001;
                                biu_state <= 8'h01;
                              end
                                                
                      // IO Byte Write 
                      8'h0A : begin
                                addr_out_temp <= { 4'h0 , eu_register_r3_d[15:0] };
                                s_bits <= 3'b010;
                                biu_state <= 8'h01;
                              end
                                                
                      // IO Word Write 
                      8'h1C : begin
                                addr_out_temp <= { 4'h0 , eu_register_r3_d[15:0] };
                                word_cycle <= 1'b1; 
                                s_bits <= 3'b010;
                                biu_state <= 8'h01;
                              end
                                                
                      // Halt Request 
                      8'h18 : begin
                                addr_out_temp <= { biu_register_cs[15:0] , 4'h0 } + pfq_addr_out[15:0] ;
                                s_bits <= 3'b011;
                                biu_state <= 8'h01;
                              end
                                            
                      // Memory Byte Read 
                      8'h0C : begin
                                addr_out_temp <= { biu_muxed_segment[15:0] , 4'h0 } + eu_register_r3_d[15:0];
                                s_bits <= 3'b101;
                                biu_state <= 8'h01;
                              end
                                                
                      // Memory Word Read 
                      8'h10 : begin
                                addr_out_temp <= { biu_muxed_segment[15:0] , 4'h0 } + eu_register_r3_d[15:0];
                                word_cycle <= 1'b1; 
                                s_bits <= 3'b101;
                                biu_state <= 8'h01;
                              end
                                                
                      // Memory Word Read from Stack Segment
                      8'h11 : begin
                                addr_out_temp <= { biu_register_ss[15:0] , 4'h0 } + eu_register_r3_d[15:0];
                                word_cycle <= 1'b1; 
                                s_bits <= 3'b101;
                                biu_state <= 8'h01;
                              end
                                                
                      // Memory Word Read from Segment 0x0000 - Used for interrupt vector fetches
                      8'h12 : begin
                                addr_out_temp <= { 4'h0 , eu_register_r3_d[15:0] };
                                word_cycle <= 1'b1; 
                                s_bits <= 3'b101;
                                biu_state <= 8'h01;
                              end
                                                
                      // Memory Byte Write 
                      8'h0E : begin
                                addr_out_temp <= { biu_muxed_segment[15:0] , 4'h0 } + eu_register_r3_d[15:0];
                                s_bits <= 3'b110;
                                biu_state <= 8'h01;
                              end
                                                
                      // Memory Word Write 
                      8'h13 : begin
                                addr_out_temp <= { biu_muxed_segment[15:0] , 4'h0 } + eu_register_r3_d[15:0];
                                word_cycle <= 1'b1; 
                                s_bits <= 3'b110;
                                biu_state <= 8'h01;
                              end
                                                
                      // Memory Word Write to Stack Segment
                      8'h14 : begin
                                addr_out_temp <= { biu_register_ss[15:0] , 4'h0 } + eu_register_r3_d[15:0];
                                word_cycle <= 1'b1; 
                                s_bits <= 3'b110;
                                biu_state <= 8'h01;
                              end
                                                    
                      // Jump Request
                      8'h19 : begin
                                biu_done_int <= 1'b1;
                                biu_state <= 8'h46;
                              end
                                
                      default : ;             
                    endcase
                  end
                  
                  
                else if (pfq_full==1'b0)
                  begin
                    addr_out_temp <= { biu_register_cs[15:0] , 4'h0 } + pfq_addr_in[15:0] ;
                    s_bits <= 3'b100;
                    biu_state <= 8'h01;
                  end
                  
                else
                  begin
                    biu_state <= 8'h00;
                  end
                  
              end

              
              
      // 1 Start one byte transfer (halt cycles skip the bus)
      8'h01 : begin
                if (s_bits==3'b011)
                  begin
                    biu_state <= 8'h05;
                  end
                else
                  begin
                    bus_req    <= 1'b1;
                    bus_addr   <= addr_out_temp[19:0];
                    bus_we     <= (s_bits==3'b010 || s_bits==3'b110);
                    bus_io     <= (s_bits==3'b001 || s_bits==3'b010);
                    bus_inta   <= (s_bits==3'b000);
                    bus_second <= byte_num;
                    if (word_cycle==1'b1 && byte_num==1'b1)
                      bus_wdata <= EU_BIU_DATAOUT[15:8];
                    else
                      bus_wdata <= EU_BIU_DATAOUT[7:0];
                    biu_state <= 8'h02;
                  end
              end


      // 2 Wait for the acknowledge; latch read data (biu_min state 3D)
      8'h02 : begin
                if (bus_ack==1'b1)
                  begin
                    bus_req <= 1'b0;
                    latched_data_in <= bus_rdata;
                    if (s_bits==3'b100)
                      begin
                        pfq_write <= 1'b1;
                      end
                  end
                else
                  begin
                    biu_state <= 8'h02;
                  end
              end


      //  Debounce the prefetch queue write pulse (biu_min state 3E)
      8'h03 : begin
                pfq_write <= 1'b0;
              end


      //  Steer the data (biu_min state 40), for data cycles only. biu_min also steers code
      //  fetches here, which is harmless there: its next bus cycle is ~78 clocks away, long
      //  after the EU has taken BIU_RETURN_DATA. Here a prefetch can finish within a few
      //  clocks of a data read and overwrite the value before the EU reads it (seen as MOVS
      //  writing the next code byte instead of the byte it read).
      8'h04 : begin
                if (s_bits!=3'b100)
                  begin
                    if (s_bits!=3'b000 && (word_cycle==1'b1 && byte_num==1'b1))
                      begin
                        biu_return_data_int[15:8] <= latched_data_in[7:0];
                      end
                    else
                      begin
                        biu_return_data_int[15:0] <= { 8'h00 , latched_data_in[7:0] };
                      end
                  end
              end


      // End of the byte (biu_min state 45): second byte of a word, or done
      8'h05 : begin
                 addr_out_temp[15:0] <=  addr_out_temp[15:0] + 1;
                 if (word_cycle==1'b1 && byte_num==1'b0)
                   begin
                     byte_num <= 1'b1;
                     biu_state <= 8'h01;
                   end
                 else
                   begin
                     if (s_bits!=3'b100)
                       begin
                         biu_done_int <= 1'b1;
                       end
                   end
              end


      8'h06 : begin
                biu_done_int <= 1'b0;
              end


      8'h07 : begin
                biu_state <= 8'h00;
              end


      // Jump request lands here (as biu_min's 8'h46)
      8'h46 : begin
                biu_done_int <= 1'b0;
                biu_state <= 8'h00;
              end


      default : ;             
    endcase


    
end

end  // BIU

 
endmodule // biu_sync.v
        
        
        
        
        