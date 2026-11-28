///////////////////////////////////////////////////////////////////////
// sdModelSPI.sv
//
// Purpose: Behavioral SD card model that speaks SPI mode (mode 0).
//          Matches the spi_apb based SDC in Wally and the init/read
//          sequence used by fpga/zsbl (sd.c / boot.c).
//
// Supported commands:
//   CMD0   GO_IDLE_STATE        -> R1
//   CMD8   SEND_IF_COND         -> R7
//   CMD12  STOP_TRANSMISSION    -> R1b
//   CMD16  SET_BLOCKLEN         -> R1
//   CMD17  READ_SINGLE_BLOCK    -> R1 + data block
//   CMD18  READ_MULTIPLE_BLOCK  -> R1 + data blocks until CMD12
//   CMD55  APP_CMD              -> R1
//   ACMD41 SD_SEND_OP_COND      -> R1 (idle for ACMD41_TRIES calls)
//   CMD58  READ_OCR             -> R3
// Writes are not supported (boot is read-only).
//
// Card is SDHC: block addressing, 512 bytes per block.
// Card contents live in FLASHmem. Load it with $readmemh, either with
// the IMAGE parameter or from the testbench:
//   $readmemh("ramdisk2.hex", sdcard.sdcard.FLASHmem);
//
// A component of the Wally configurable RISC-V project.
//
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.1
///////////////////////////////////////////////////////////////////////

module sdModelSPI #(
  parameter int    MEM_BYTES    = 1 << 22,  // card size in bytes (4 MB default)
  parameter int    ACMD41_TRIES = 2,        // ACMD41 answers "busy" this many times
  parameter bit    VERBOSE      = 1,        // print commands with $display
  parameter string IMAGE        = ""        // optional image loaded at time 0
) (
  input  logic sdClk,   // SPI clock from the SDC (SDCCLK)
  input  logic cs_n,    // chip select, active low (SDCCS[0])
  input  logic mosi,    // host to card (SDCCmd)
  output logic miso     // card to host (SDCIn)
);

  logic [7:0] FLASHmem [0:MEM_BYTES-1];

  initial begin
    for (int i = 0; i < MEM_BYTES; i++) FLASHmem[i] = 8'h00;
    if (IMAGE != "") $readmemh(IMAGE, FLASHmem);
  end

  // ---------------------------------------------------------------
  // Card state
  // ---------------------------------------------------------------
  logic        idle;          // R1 bit 0: card is in idle state
  logic        appCmd;        // previous command was CMD55
  int          acmd41Count;

  // ---------------------------------------------------------------
  // Command receiver
  // ---------------------------------------------------------------
  int          cmdIdx;        // 0 = waiting for start byte, 1..5 = args, 6 = crc
  logic [7:0]  cmdByte;
  logic [31:0] cmdArg;

  // ---------------------------------------------------------------
  // Transmit side
  // ---------------------------------------------------------------
  logic [7:0]  resp [0:15];
  int          respLen, respIdx;

  typedef enum logic [2:0] {S_NONE, S_GAP, S_TOKEN, S_DATA, S_CRC1, S_CRC2} stream_t;
  stream_t     sPhase;
  logic        multiBlock;
  logic [32:0] blockAddr;     // byte address of the current block
  int          byteInBlk;
  logic [15:0] crc16;

  logic [7:0]  txByte;
  int          txIdx;
  int          bitCnt;
  logic [7:0]  rxShift;
  logic        misoReg;

  assign miso = cs_n ? 1'b1 : misoReg;

  // CRC16-CCITT (xmodem), same as the table in fpga/zsbl/boot.c
  function automatic logic [15:0] crc16Update(input logic [15:0] c, input logic [7:0] b);
    logic [15:0] r;
    r = c ^ {b, 8'h00};
    for (int k = 0; k < 8; k++) r = r[15] ? ((r << 1) ^ 16'h1021) : (r << 1);
    return r;
  endfunction

  function automatic logic [7:0] memByte(input logic [32:0] a);
    return (a < MEM_BYTES) ? FLASHmem[a[31:0]] : 8'h00;
  endfunction

  task automatic setResp(input int n, input logic [7:0] b0, input logic [7:0] b1,
                         input logic [7:0] b2, input logic [7:0] b3, input logic [7:0] b4);
    // one 0xFF gap byte (Ncr) in front of every response
    resp[0] = 8'hFF; resp[1] = b0; resp[2] = b1; resp[3] = b2; resp[4] = b3; resp[5] = b4;
    respLen = n + 1;
    respIdx = 0;
  endtask

  task automatic startStream(input logic multi);
    multiBlock = multi;
    sPhase     = S_GAP;
  endtask

  // ---------------------------------------------------------------
  // Execute a received command
  // ---------------------------------------------------------------
  task automatic execCmd(input logic [5:0] cmd, input logic [31:0] arg);
    logic [7:0] r1;
    logic       wasApp;
    wasApp = appCmd;
    appCmd = 1'b0;
    r1     = {7'b0, idle};

    if (VERBOSE) $display("[sdModelSPI] %0t %sCMD%0d arg=0x%08h", $time, wasApp ? "A" : "", cmd, arg);

    case (cmd)
      0: begin
        idle = 1'b1; acmd41Count = 0; sPhase = S_NONE;
        setResp(1, 8'h01, 0, 0, 0, 0);
      end
      8: setResp(5, r1, 8'h00, 8'h00, {4'h0, arg[11:8]}, arg[7:0]);
      12: begin
        sPhase = S_NONE;                      // stop the stream
        resp[0] = 8'hFF; resp[1] = 8'hFF;     // stuff byte + gap
        resp[2] = 8'h00;                      // R1
        resp[3] = 8'h00; resp[4] = 8'h00;     // busy
        respLen = 5; respIdx = 0;
      end
      16: setResp(1, r1, 0, 0, 0, 0);
      17: begin
        blockAddr = {arg, 9'b0};
        setResp(1, r1, 0, 0, 0, 0);
        startStream(1'b0);
      end
      18: begin
        blockAddr = {arg, 9'b0};
        setResp(1, r1, 0, 0, 0, 0);
        startStream(1'b1);
      end
      55: begin
        appCmd = 1'b1;
        setResp(1, r1, 0, 0, 0, 0);
      end
      58: setResp(5, r1, 8'hC0, 8'hFF, 8'h80, 8'h00);   // OCR, CCS = 1 (SDHC)
      41: begin
        if (!wasApp) setResp(1, r1 | 8'h04, 0, 0, 0, 0); // illegal command
        else begin
          if (idle && acmd41Count >= ACMD41_TRIES) idle = 1'b0;
          else acmd41Count++;
          setResp(1, {7'b0, idle}, 0, 0, 0, 0);
        end
      end
      default: setResp(1, r1 | 8'h04, 0, 0, 0, 0);       // illegal command
    endcase
  endtask

  // ---------------------------------------------------------------
  // Pick the next byte to send
  // ---------------------------------------------------------------
  task automatic nextTx(output logic [7:0] t);
    t = 8'hFF;
    if (respIdx < respLen) begin
      t = resp[respIdx]; respIdx++;
    end else begin
      case (sPhase)
        S_GAP:   begin t = 8'hFF; sPhase = S_TOKEN; end
        S_TOKEN: begin t = 8'hFE; sPhase = S_DATA; byteInBlk = 0; crc16 = 16'h0000; end
        S_DATA:  begin
          t = memByte(blockAddr + byteInBlk);
          crc16 = crc16Update(crc16, t);
          byteInBlk++;
          if (byteInBlk == 512) sPhase = S_CRC1;
        end
        S_CRC1:  begin t = crc16[15:8]; sPhase = S_CRC2; end
        S_CRC2:  begin
          t = crc16[7:0];
          blockAddr += 512;
          sPhase = multiBlock ? S_TOKEN : S_NONE;
        end
        default: t = 8'hFF;
      endcase
    end
  endtask

  // ---------------------------------------------------------------
  // A full byte has been received from the host
  // ---------------------------------------------------------------
  task automatic onByte(input logic [7:0] b);
    case (cmdIdx)
      0: if (b[7:6] == 2'b01) begin cmdByte = b; cmdIdx = 1; end
      1: begin cmdArg[31:24] = b; cmdIdx = 2; end
      2: begin cmdArg[23:16] = b; cmdIdx = 3; end
      3: begin cmdArg[15:8]  = b; cmdIdx = 4; end
      4: begin cmdArg[7:0]   = b; cmdIdx = 5; end
      5: begin cmdIdx = 0; execCmd(cmdByte[5:0], cmdArg); end   // b is the CRC byte, ignored
    endcase
    nextTx(txByte);
    txIdx = 7;
  endtask

  // ---------------------------------------------------------------
  // SPI mode 0: sample MOSI on rising edge, change MISO on falling edge
  // ---------------------------------------------------------------
  initial begin
    idle = 1'b0; appCmd = 1'b0; acmd41Count = 0;
    cmdIdx = 0; respLen = 0; respIdx = 0; sPhase = S_NONE;
    txByte = 8'hFF; txIdx = 7; bitCnt = 0; misoReg = 1'b1;
    multiBlock = 1'b0; blockAddr = '0; byteInBlk = 0; crc16 = '0;
  end

  // CS going high drops any partial command / response (card state is kept)
  always @(posedge cs_n) begin
    cmdIdx = 0; respLen = 0; respIdx = 0; sPhase = S_NONE;
    bitCnt = 0; txByte = 8'hFF; txIdx = 7; misoReg = 1'b1;
  end

  // Bit 7 of the first byte (an idle 0xFF) is already on MISO, so the
  // first falling clock edge drives bit 6.
  always @(negedge cs_n) begin
    bitCnt = 0; txByte = 8'hFF; txIdx = 6; misoReg = 1'b1;
  end

  always @(posedge sdClk) begin
    if (!cs_n) begin
      rxShift = {rxShift[6:0], mosi};
      bitCnt++;
      if (bitCnt == 8) begin
        bitCnt = 0;
        onByte(rxShift);
      end
    end
  end

  always @(negedge sdClk) begin
    if (!cs_n) begin
      misoReg = txByte[txIdx];
      if (txIdx > 0) txIdx--;
    end
  end

endmodule
