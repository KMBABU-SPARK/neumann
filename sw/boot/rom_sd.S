# rom_sd.S - neumann SoC boot ROM, SD CARD variant (0x0000_1000, 4 KB). reset at 0x1080.
# Same as rom.S, but boot mode 00 reads the image from an SD card in SPI mode
# (sdc_* pins, CS0) instead of a SPI flash.
#
# Boot mode = gpio_i[31:30] (boot pins), read once after reset:
#   1x : debug boot. Clear the mailbox (DRAM+4), poll it; the UART debug unit
#        writes the image with WMEM, then writes the entry address to the
#        mailbox. Jump there.
#   01 : direct boot. Image is already in IRAM/DRAM (simulation back-door
#        preload). Jump to IRAM + 0x80.
#   00 : SDC SD-card boot. An SD/SDHC card in SPI mode on the SDC port holds the
#        image RAW from sector 0 (no partition table), same layout as the flash image:
#          byte 0x00 : header, 8 words (little-endian)
#                      [0] magic 0x4D55454E ("NEUM")   [1] iram_len (bytes)
#                      [2] dram_len (bytes)            [3] entry address
#                      [4] checksum = 32-bit sum of all image words
#                      [5..7] 0
#          byte 0x20 : IRAM image, iram_len bytes  -> 0x8000_0000
#          then      : DRAM image, dram_len bytes  -> 0x8001_0040 (.data)
#        Lengths: multiple of 4, iram_len <= 16 KB, dram_len <= 8 KB - 64.
#        Card init (SPI mode): >=74 clocks with CS high at <=400 kHz, CMD0, CMD8,
#        CMD55+ACMD41 (HCS=1) until ready, then SCK is sped up. Data: CMD18
#        (read multiple blocks) from sector 0; each 512-byte block is
#        0xFE token + 512 data bytes + 2 CRC bytes (CRC is skipped, not checked);
#        CMD12 stops the transfer. SDHC/SDXC only (block addressing).
#        BOOT_STATUS (DRAM+0x0C): 0xB0070000 loading, 0xB00700AA ok (then jump to
#        entry), 0xB00700E1 bad magic, 0xB00700E2 bad length, 0xB00700E3 bad
#        checksum, 0xB00700E4 SD init failed, 0xB00700E5 SD read failed.
#        On an error the ROM falls back to debug boot.
    .option norvc
    .section .text
    .org 0x80
    .globl reset
reset:  j    boot          # 0x1080 reset
        j    rom_trap      # 0x1084 illegal
        j    rom_trap      # 0x1088 ecall
        j    rom_trap      # 0x108C load/store fault

    .equ GPIO_BASE,   0x10060000
    .equ SDC_BASE,    0x00013000
    .equ SPI_SCKDIV,  0x00
    .equ SPI_CSMODE,  0x18
    .equ SPI_TXDATA,  0x48
    .equ SPI_RXDATA,  0x4C
    .equ CSMODE_AUTO, 0
    .equ CSMODE_HOLD, 2
    .equ CSMODE_OFF,  3
    .equ SCKDIV_INIT, 124          # 100 MHz / (2*125) = 400 kHz (SD init limit)
    .equ SCKDIV_RUN,  1            # 100 MHz / 4 = 25 MHz (SD default-speed limit)
    .equ IRAM_BASE,   0x80000000
    .equ DRAM_DATA,   0x80010040
    .equ BOOT_STATUS, 0x8001000C
    .equ MAGIC,       0x4D55454E
    .equ IRAM_MAX,    16384
    .equ DRAM_MAX,    8128

boot:
    li   t0, 0x80000000
    csrw mtvec, t0
    li   sp, 0x80012000
    li   t1, GPIO_BASE
    li   t2, 0xC0000000
    sw   t2, 0x04(t1)      # input_en bits 31:30
    nop
    nop
    nop
    nop
    lw   t2, 0x00(t1)      # input_val (sync flops + APB): read twice
    lw   t2, 0x00(t1)
    bltz t2, dbg_boot      # bit 31 = 1 -> debug boot
    slli t3, t2, 1
    bgez t3, sdc_boot      # bit 30 = 0 -> SDC flash boot
direct_boot:
    li   t0, 0x80000080
    jr   t0

dbg_boot:
    li   t3, 0x80010004
    sw   zero, 0(t3)
wait_mb:
    lw   t0, 0(t3)
    beqz t0, wait_mb
    jr   t0

# ---------------------------------------------------------------- SDC SD-card boot
# s0 SDC base, s1 BOOT_STATUS, s2..s6 header (s2/s3 also loop counters during init),
# s7 running sum, s8 dst, s9 end, s10 bytes left in the current block,
# s11 0 = no CMD18 transfer open, 1 = open (no block read yet), 2 = open (>= 1 block read)
sdc_boot:
    li   s0, SDC_BASE
    li   s1, BOOT_STATUS
    li   t0, 0xB0070000
    sw   t0, 0(s1)
    li   s10, 0
    li   s11, 0
    li   t0, SCKDIV_INIT
    sw   t0, SPI_SCKDIV(s0)
    li   t0, CSMODE_OFF            # CS high while sending the 80 init clocks
    sw   t0, SPI_CSMODE(s0)
    li   s2, 10
1:  li   a0, 0xFF
    jal  spi_byte
    addi s2, s2, -1
    bnez s2, 1b
    sw   zero, SPI_CSMODE(s0)      # AUTO
    # CMD0: go idle, expect R1 = 0x01
    li   s2, 1000
2:  li   a0, 0
    li   a1, 0
    li   a2, 0x95
    li   a3, 0
    jal  sd_cmd
    sw   zero, SPI_CSMODE(s0)
    li   t0, 1
    beq  a0, t0, 3f
    addi s2, s2, -1
    bnez s2, 2b
    li   a1, 0xB00700E4
    j    boot_fail
    # CMD8: voltage check, expect R1 = 0x01 and echo 0x1AA
3:  li   a0, 8
    li   a1, 0x1AA
    li   a2, 0x87
    li   a3, 4
    jal  sd_cmd
    sw   zero, SPI_CSMODE(s0)
    mv   t2, a1
    li   a1, 0xB00700E4
    li   t0, 1
    bne  a0, t0, boot_fail
    li   t0, 0xFFF
    and  t2, t2, t0
    li   t0, 0x1AA
    bne  t2, t0, boot_fail
    # CMD55 + ACMD41 (HCS = 1) until R1 = 0x00
    li   s2, 1000
4:  li   a0, 55
    li   a1, 0
    li   a2, 0x65
    li   a3, 0
    jal  sd_cmd
    sw   zero, SPI_CSMODE(s0)
    li   a0, 41
    li   a1, 0x40000000
    li   a2, 0x77
    li   a3, 0
    jal  sd_cmd
    sw   zero, SPI_CSMODE(s0)
    beqz a0, 5f
    addi s2, s2, -1
    bnez s2, 4b
    li   a1, 0xB00700E4
    j    boot_fail
5:  li   t0, SCKDIV_RUN            # card is ready: full speed
    sw   t0, SPI_SCKDIV(s0)
    # CMD18 from sector 0, CS stays low (HOLD) until CMD12
    li   a0, 18
    li   a1, 0
    li   a2, 0x01
    li   a3, 0
    jal  sd_cmd
    li   a1, 0xB00700E5
    bnez a0, boot_fail
    li   s11, 1                    # transfer open
    jal  spi_word                  # header
    mv   s2, a0                    # magic
    jal  spi_word
    mv   s3, a0                    # iram_len
    jal  spi_word
    mv   s4, a0                    # dram_len
    jal  spi_word
    mv   s5, a0                    # entry
    jal  spi_word
    mv   s6, a0                    # checksum
    jal  spi_word
    jal  spi_word
    jal  spi_word
    li   t0, MAGIC
    li   a1, 0xB00700E1
    bne  s2, t0, boot_fail
    li   a1, 0xB00700E2
    or   t0, s3, s4
    andi t0, t0, 3
    bnez t0, boot_fail
    li   t0, IRAM_MAX
    bltu t0, s3, boot_fail
    li   t0, DRAM_MAX
    bltu t0, s4, boot_fail
    li   s7, 0
    li   s8, IRAM_BASE             # copy IRAM image
    add  s9, s8, s3
6:  beq  s8, s9, 7f
    jal  spi_word
    sw   a0, 0(s8)
    add  s7, s7, a0
    addi s8, s8, 4
    j    6b
7:  li   s8, DRAM_DATA             # copy DRAM image
    add  s9, s8, s4
8:  beq  s8, s9, 9f
    jal  spi_word
    sw   a0, 0(s8)
    add  s7, s7, a0
    addi s8, s8, 4
    j    8b
9:  jal  sd_stop                   # CMD12, stop the transfer
    li   s11, 0
    sw   zero, SPI_CSMODE(s0)      # CSMODE = AUTO: release CS
    li   a1, 0xB00700E3
    bne  s7, s6, boot_fail
    li   t0, 0xB00700AA
    sw   t0, 0(s1)
    fence                          # (no caches: ordering only)
    jr   s5                        # entry

boot_fail:                         # a1 = status code
    mv   s2, a1
    beqz s11, 1f
    jal  sd_stop                   # a CMD18 transfer is still open: stop it
1:  sw   zero, SPI_CSMODE(s0)      # release CS
    sw   s2, 0(s1)
    j    dbg_boot

# sd_cmd: send one SD command in SPI mode and read its response.
#   in : a0 = command number, a1 = 32-bit argument, a2 = CRC7 byte (incl. end bit),
#        a3 = number of extra response bytes after R1 (CMD8: 4, others: 0)
#   out: a0 = R1 (0xFF = no response), a1 = extra bytes, first byte in the MSB
#   CS is left in HOLD, the caller sets CSMODE back to AUTO (0) when done.
#   Uses t0..t6.
sd_cmd:
    mv   t6, ra
    ori  t1, a0, 0x40
    mv   t2, a1
    mv   t3, a2
    mv   t4, a3
    li   t0, CSMODE_HOLD
    sw   t0, SPI_CSMODE(s0)
    li   a0, 0xFF                  # one dummy byte before the command (as sd.c)
    jal  spi_byte
    mv   a0, t1
    jal  spi_byte
    srli a0, t2, 24
    jal  spi_byte
    srli a0, t2, 16
    andi a0, a0, 0xFF
    jal  spi_byte
    srli a0, t2, 8
    andi a0, a0, 0xFF
    jal  spi_byte
    andi a0, t2, 0xFF
    jal  spi_byte
    mv   a0, t3
    jal  spi_byte
    li   a1, 0
    li   t5, 64                    # wait for R1: first byte with bit 7 = 0
1:  li   a0, 0xFF
    jal  spi_byte
    andi t0, a0, 0x80
    beqz t0, 2f
    addi t5, t5, -1
    bnez t5, 1b
    j    4f                        # no response, a0 = 0xFF
2:  mv   t1, a0                    # R1
    beqz t4, 3f
5:  li   a0, 0xFF
    jal  spi_byte
    slli a1, a1, 8
    or   a1, a1, a0
    addi t4, t4, -1
    bnez t4, 5b
3:  mv   a0, t1
4:  mv   ra, t6
    ret

# sd_stop: CMD12 (stop multi-block read) and wait for the card to release busy.
# CS must already be in HOLD. Uses s3, s4 and t0..t6.
sd_stop:
    mv   s4, ra
    li   a0, 12
    li   a1, 0
    li   a2, 0x01
    li   a3, 0
    jal  sd_cmd
    li   s3, 1000
1:  li   a0, 0xFF
    jal  spi_byte
    li   t0, 0xFF
    beq  a0, t0, 2f
    addi s3, s3, -1
    bnez s3, 1b
2:  mv   ra, s4
    ret

# spi_byte: send a0[7:0], return the received byte in a0. Uses t0.
spi_byte:
    sw   a0, SPI_TXDATA(s0)
1:  lw   a0, SPI_RXDATA(s0)
    bltz a0, 1b                    # bit 31 = RX FIFO empty
    andi a0, a0, 0xFF
    ret

# spi_word: clock in the next 4 card bytes, return them as a little-endian
# word in a0. Every 512 bytes: skip the 2 CRC bytes of the previous block and
# wait for the 0xFE data token of the next one. Uses t0, t2..t6.
spi_word:
    bnez s10, 2f
    mv   t6, ra
    li   t0, 2
    bne  s11, t0, 1f               # first block: no CRC to skip
    li   a0, 0xFF                  # CRC16 of the previous block, not checked
    jal  spi_byte
    li   a0, 0xFF
    jal  spi_byte
1:  li   t5, 100000                # wait for the data token
    li   t4, 0xFE
3:  li   a0, 0xFF
    jal  spi_byte
    beq  a0, t4, 4f
    addi t5, t5, -1
    bnez t5, 3b
    li   a1, 0xB00700E5            # token timeout
    j    boot_fail
4:  li   s10, 512
    li   s11, 2
    mv   ra, t6
2:  addi s10, s10, -4
    sw   zero, SPI_TXDATA(s0)      # 4 dummy bytes (TX FIFO is 8 deep)
    sw   zero, SPI_TXDATA(s0)
    sw   zero, SPI_TXDATA(s0)
    sw   zero, SPI_TXDATA(s0)
    li   a0, 0
    li   t2, 0
    li   t3, 32
5:  lw   t0, SPI_RXDATA(s0)
    bltz t0, 5b
    andi t0, t0, 0xFF
    sll  t0, t0, t2
    or   a0, a0, t0
    addi t2, t2, 8
    bne  t2, t3, 5b
    ret

rom_trap:
    j    rom_trap
