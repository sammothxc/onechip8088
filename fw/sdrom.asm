; sdrom.asm - option ROM: INT 13h hard disk 80h on the SD card, over the SPI port (2C0h)
;
; The card holds an ELKS (or any) hard-disk image from LBA 0, with the onechip8088 firmware in
; the MBR gap (tools/mksd.py). Init (called by the BIOS POST at C800:0003): initialize the card,
; move the old INT 13h to INT 40h, install ours, point INT 41h at a parameter table, and count
; one more hard disk. The card type is kept at 0040:00F0 (the BDA's inter-application area):
; low memory written by the boot ROM doesn't survive the BIOS RAM test.
; Geometry is fixed at build time (-DCYLS/-DHEADS/-DSPT; defaults 64 x 16 x 63, as linkdisk).
;
; Build: nasm -f bin -o sdrom.bin sdrom.asm, then tools/romsum.py fixes the checksum.

        cpu     8086
        bits    16
        org     0

%ifndef CYLS
%define CYLS    64
%endif
%ifndef HEADS
%define HEADS   16
%endif
%ifndef SPT
%define SPT     63
%endif

SPI_DATA        equ     2C0h
SPI_CTL         equ     2C1h
SPI_DIV         equ     2C2h
SPI_AUTO        equ     2C4h            ; read: last byte, and clock the next
SD_DMA          equ     2C8h            ; 2C8h-2CAh address, 2CBh 1 = card -> memory, 2 = memory -> card
DIV_SLOW        equ     54
DIV_FAST        equ     2
HCS             equ     04F0h           ; 0000:04F0 = 0040:00F0
SDHC            equ     04F1h

ROM_BLOCKS      equ     4

        db      55h, 0AAh, ROM_BLOCKS
        jmp     near init

fdpt:   dw      CYLS
        db      HEADS
        dw      0, 0FFFFh
        db      0, 0, 0
        dw      0FFFFh
        db      SPT, 0

banner: db      'onechip8088 SD disk: ', 0
nocard: db      'onechip8088 SD disk: no card', 13, 10, 0
crlf:   db      13, 10, 0
s_sdhc: db      ' (SDHC)', 0
s_sdsc: db      ' (SDSC)', 0

; ---------------------------------------------------------------------------------- init
init:
        push    ax
        push    bx
        push    cx
        push    dx
        push    si
        push    ds
        push    es
        xor     ax, ax
        mov     ds, ax
        call    sd_init
        jnc     .ok
        mov     si, nocard
        call    puts
        jmp     .done
.ok:    cli
        mov     ax, [13h*4]                     ; old INT 13h -> INT 40h
        mov     [40h*4], ax
        mov     ax, [13h*4+2]
        mov     [40h*4+2], ax
        mov     word [13h*4], int13
        mov     [13h*4+2], cs
        mov     word [41h*4], fdpt
        mov     [41h*4+2], cs
        sti
        inc     byte [0475h]
        call    wide_text
        mov     si, banner
        call    puts
        mov     ax, CYLS * HEADS * SPT / 2048
        call    putdec
        mov     al, 'M'
        call    putc
        mov     al, 'B'
        call    putc
        mov     si, s_sdsc
        cmp     byte [SDHC], 0
        je      .t
        mov     si, s_sdhc
.t:     call    puts
        mov     si, crlf
        call    puts
.done:  pop     es
        pop     ds
        pop     si
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        retf

; wide_text: if DIP SW2 is ON, switch to the 128x48 full-panel text layout: CRTC R1 = 128 and
; R6 = 48, BIOS data columns 128 / page size 12288 / rows - 1 = 47 (0040:0084), and move the
; 80-column text already on screen into 128-column rows. DS = 0.
; It also hooks INT 10h (the BIOS's own moves to INT 42h, as an EGA BIOS does it), so that a
; later text mode set (2 or 3, e.g. a graphics program restoring the console) comes back in
; 128x48 rather than the BIOS's 80x25.
wide_text:
        push    ax
        push    bx
        push    cx
        push    dx
        push    si
        push    di
        push    es
        mov     dx, 2C5h
        in      al, dx
        test    al, 02h
        jz      .out
        cli
        mov     ax, [10h*4]                     ; old INT 10h -> INT 42h
        mov     [42h*4], ax
        mov     ax, [10h*4+2]
        mov     [42h*4+2], ax
        mov     word [10h*4], int10
        mov     [10h*4+2], cs
        sti
        call    wide_regs
        push    ds
        mov     ax, 0B800h
        mov     ds, ax
        mov     es, ax
        cld
        mov     di, 25 * 256            ; rows 25-47: blank
        mov     cx, 23 * 128
        mov     ax, 0720h
        rep     stosw
        mov     bx, 24                  ; rows 24..0: 80 cells from row * 160 to row * 256
.row:   mov     ax, 160
        mul     bx
        mov     si, ax
        add     si, 158
        mov     di, bx
        mov     cl, 8
        shl     di, cl
        add     di, 158
        mov     cx, 80
        std                             ; backwards: the destination is above the source
        rep     movsw
        cld
        add     di, 2 + 160             ; columns 80-127: blank
        mov     cx, 48
        mov     ax, 0720h
        rep     stosw
        dec     bx
        jns     .row
        pop     ds
.out:   pop     es
        pop     di
        pop     si
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret

; wide_regs: CRTC and BIOS data for 128x48 (DS = 0)
wide_regs:
        push    ax
        push    dx
        mov     dx, 3D4h
        mov     ax, 8001h               ; R1 = 128
        out     dx, ax
        mov     ax, 3006h               ; R6 = 48
        out     dx, ax
        mov     word [044Ah], 128
        mov     word [044Ch], 128 * 48 * 2
        mov     byte [0484h], 47
        pop     dx
        pop     ax
        ret

; INT 10h while in 128x48: everything goes to the BIOS (INT 42h); after a set of mode 2 or 3,
; back to 128x48, and the whole 128x48 page cleared unless AL bit 7 asked to keep memory.
int10:  or      ah, ah
        jz      .set
        int     42h
        iret
.set:   push    ax
        int     42h
        pop     ax
        push    ax
        push    cx
        push    di
        push    ds
        push    es
        xor     cx, cx
        mov     ds, cx
        mov     cl, [0449h]             ; the mode the BIOS set
        cmp     cl, 2
        je      .wide
        cmp     cl, 3
        jne     .done
.wide:  call    wide_regs
        test    al, 80h
        jnz     .done
        mov     cx, 0B800h
        mov     es, cx
        xor     di, di
        mov     cx, 128 * 48
        mov     ax, 0720h
        cld
        rep     stosw
.done:  pop     es
        pop     ds
        pop     di
        pop     cx
        pop     ax
        iret

puts:   cs lodsb
        or      al, al
        jz      .r
        call    putc
        jmp     puts
.r:     ret

putc:   push    ax
        push    bx
        mov     ah, 0Eh
        mov     bx, 0007h
        int     10h
        pop     bx
        pop     ax
        ret

putdec: push    ax
        push    bx
        push    cx
        push    dx
        xor     cx, cx
.d:     xor     dx, dx
        mov     bx, 10
        div     bx
        push    dx
        inc     cx
        or      ax, ax
        jnz     .d
.p:     pop     ax
        add     al, '0'
        call    putc
        loop    .p
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret

; ---------------------------------------------------------------------------------- INT 13h
int13:
        cmp     dl, 80h
        je      .ours
        int     40h                             ; not our drive: the BIOS floppy code
        retf    2                               ; keep its flags (CF)
.ours:
        sti
        cmp     ah, 02h
        je      fn_rw
        cmp     ah, 03h
        je      fn_rw
        cmp     ah, 08h
        je      fn_params
        cmp     ah, 15h
        je      fn_type
        cmp     ah, 01h
        je      fn_status
        cmp     ah, 41h                         ; no EDD extensions
        je      fn_bad
        cmp     ah, 16h                         ; 04 verify, 00/0C/0D/10/11/14 no-ops
        jb      ok
fn_bad:
        mov     ah, 01h                         ; invalid function
        jmp     fail

fn_status:
        xor     ah, ah
        jmp     ok_ah

ok:     xor     ah, ah
ok_ah:  push    bp
        mov     bp, sp
        and     byte [bp+6], 0FEh               ; clear CF in the caller's flags
        pop     bp
        iret

fail:   push    bp
        mov     bp, sp
        or      byte [bp+6], 01h                ; set CF
        pop     bp
        iret

; AH=08h: CH = max cylinder low, CL = (max cylinder high << 6) | sectors,
;         DH = max head, DL = drives
fn_params:
        mov     ch, (CYLS - 1) & 0FFh
        mov     cl, (((CYLS - 1) >> 2) & 0C0h) | SPT
        mov     dh, HEADS - 1
        mov     dl, 1
        xor     ax, ax
        jmp     ok_ah

; AH=15h: AH = 3 (fixed disk), CX:DX = sectors
fn_type:
        mov     cx, (CYLS * HEADS * SPT) >> 16
        mov     dx, (CYLS * HEADS * SPT) & 0FFFFh
        mov     ah, 03h
        jmp     ok_ah

; AH=02h/03h: AL sectors, CH cylinder low, CL[7:6] cylinder high, CL[5:0] sector,
;             DH head, ES:BX buffer
fn_rw:
        push    bx
        push    cx
        push    dx
        push    si
        push    di
        push    ds
        push    es
        push    ax                              ; [sp] = AX (AL = count, AH = function)
        mov     si, ax
        ; LBA = (cyl * HEADS + head) * SPT + sector - 1
        mov     al, cl
        and     ax, 00C0h
        shl     ax, 1
        shl     ax, 1
        mov     al, ch
        mov     di, dx
        mov     dx, HEADS
        mul     dx
        mov     dx, di
        mov     dl, dh
        xor     dh, dh
        add     ax, dx
        mov     dx, SPT
        mul     dx
        and     cx, 003Fh
        dec     cx
        add     ax, cx
        adc     dx, 0                           ; DX:AX = LBA
        ; normalize ES:BX so each sector can step the segment by 32
        mov     cx, bx
        and     bx, 000Fh
        push    cx
        mov     cl, 4
        pop     di
        shr     di, cl
        mov     cx, es
        add     cx, di
        mov     es, cx
        xor     cx, cx
        mov     ds, cx
        mov     cx, si
        xor     ch, ch                          ; CX = sectors
        jcxz    .done
        cmp     cx, 1
        je      .next
        push    cx                              ; several: one multi-block command
        mov     cx, si
        cmp     ch, 03h
        pop     cx
        je      .mw
        call    sd_read_multi
        jnc     .done
        jmp     .next                           ; (failed: sector by sector, with retries)
.mw:    call    sd_write_multi
        jnc     .done
.next:  push    cx
        mov     cx, si
        cmp     ch, 03h
        je      .w
        call    sd_read_retry
        jmp     .chk
.w:     call    sd_write
.chk:   pop     cx
        jc      .err
        push    bx
        mov     bx, es
        add     bx, 32
        mov     es, bx
        pop     bx
        add     ax, 1
        adc     dx, 0
        loop    .next
.done:  pop     ax
        pop     es
        pop     ds
        pop     di
        pop     si
        pop     dx
        pop     cx
        pop     bx
        jmp     ok                              ; AL = sectors (as requested)
.err:   pop     ax
        pop     es
        pop     ds
        pop     di
        pop     si
        pop     dx
        pop     cx
        pop     bx
        mov     ax, 0400h                       ; sector not found
        jmp     fail

; ------------------------------------------------------------------ SPI and SD
spi:    push    dx                      ; AL out, AL in
        mov     dx, SPI_DATA
        out     dx, al
        inc     dx
.w:     in      al, dx
        test    al, 1
        jnz     .w
        dec     dx
        in      al, dx
        pop     dx
        ret

spi_ff: mov     al, 0FFh
        jmp     spi

cs_on:  push    ax
        push    dx
        mov     dx, SPI_CTL
        mov     al, 1
        out     dx, al
        pop     dx
        pop     ax
        ret

cs_off: push    ax
        push    dx
        mov     dx, SPI_CTL
        xor     al, al
        out     dx, al
        call    spi_ff                  ; 8 clocks with CS high
        pop     dx
        pop     ax
        ret

; sd_cmd: AL = command, AH = CRC byte, DX:BX = argument. CS must be on.
; Returns AL = R1 (FFh if none came). Keeps BX, DX; clobbers CX.
sd_cmd: push    ax
        call    spi_ff
        pop     ax
        push    ax
        or      al, 40h
        call    spi
        mov     al, dh
        call    spi
        mov     al, dl
        call    spi
        mov     al, bh
        call    spi
        mov     al, bl
        call    spi
        pop     ax
        mov     al, ah
        call    spi
        mov     cx, 10
.r:     call    spi_ff
        cmp     al, 0FFh
        jne     .x
        loop    .r
.x:     ret

; sd_init: CF set on failure; leaves SDHC (0/1) in the BDA. Needs DS = 0.
sd_init:
        mov     dx, SPI_DIV
        mov     al, DIV_SLOW
        out     dx, al
        call    cs_off
        mov     cx, 10
.c:     call    spi_ff                  ; >= 74 clocks with CS high
        loop    .c
        mov     si, 20
.cmd0:  call    cs_on
        xor     dx, dx
        xor     bx, bx
        mov     ax, 9500h               ; CMD0, CRC 95h
        call    sd_cmd
        call    cs_off
        cmp     al, 01h
        je      .cmd8
        dec     si
        jnz     .cmd0
        stc
        ret
.cmd8:  mov     byte [HCS], 0
        call    cs_on
        xor     dx, dx
        mov     bx, 01AAh
        mov     ax, 8708h               ; CMD8, CRC 87h
        call    sd_cmd
        test    al, 04h                 ; illegal command: a v1 card
        jnz     .v1
        call    spi_ff                  ; R7: 4 more bytes
        call    spi_ff
        call    spi_ff
        call    spi_ff
        mov     byte [HCS], 40h
.v1:    call    cs_off
        xor     si, si                  ; ACMD41 tries (65536)
.a41:   call    cs_on
        xor     dx, dx
        xor     bx, bx
        mov     ax, 0FF37h              ; CMD55
        call    sd_cmd
        call    cs_off
        call    cs_on
        mov     dh, [HCS]
        xor     dl, dl
        xor     bx, bx
        mov     ax, 0FF29h              ; ACMD41
        call    sd_cmd
        call    cs_off
        or      al, al
        jz      .ready
        dec     si
        jnz     .a41
        stc
        ret
.ready: mov     byte [SDHC], 0
        cmp     byte [HCS], 0
        je      .sdsc
        call    cs_on
        xor     dx, dx
        xor     bx, bx
        mov     ax, 0FF3Ah              ; CMD58: OCR
        call    sd_cmd
        call    spi_ff                  ; OCR[31:24]
        push    ax
        call    spi_ff
        call    spi_ff
        call    spi_ff
        call    cs_off
        pop     ax
        test    al, 40h                 ; CCS: block addressing
        jz      .sdsc
        mov     byte [SDHC], 1
        jmp     .fast
.sdsc:  call    cs_on
        xor     dx, dx
        mov     bx, 512
        mov     ax, 0FF10h              ; CMD16: 512-byte blocks
        call    sd_cmd
        call    cs_off
.fast:  mov     dx, SPI_DIV
        mov     al, DIV_FAST
        out     dx, al
        clc
        ret


; sd_addr: DX:AX LBA -> DX:BX command argument (byte address on SDSC). Needs DS = 0.
sd_addr:
        push    ax
        push    cx
        cmp     byte [SDHC], 0
        jne     .blk
        mov     cx, 9
.sh:    shl     ax, 1
        rcl     dx, 1
        loop    .sh
.blk:   mov     bx, ax
        pop     cx
        pop     ax
        ret

; sd_read_retry: sd_read, and on an error re-initialize the card and try again (3 more times).
sd_read_retry:
        push    si
        mov     si, 4
.try:   call    sd_read
        jnc     .ok
        dec     si
        jz      .bad
        push    ax
        push    bx
        push    cx
        push    dx
        push    si
        push    ds
        xor     cx, cx
        mov     ds, cx
        call    sd_init
        pop     ds
        pop     si
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        jmp     .try
.bad:   stc
.ok:    pop     si
        ret

; sd_read_multi: CX (> 1) sectors from LBA DX:AX to ES:BX (BX < 16) with one CMD18, then CMD12.
; CF on error (the caller then goes sector by sector). Keeps AX, BX, CX, DX, ES. DS = 0.
sd_read_multi:
        push    ax
        push    bx
        push    cx
        push    dx
        push    si
        push    di
        push    es
        mov     si, cx                          ; sectors left
        mov     di, bx                          ; DMA offset
        call    sd_addr
        call    cs_on
        mov     ax, 0FF12h                      ; CMD18
        call    sd_cmd
        or      al, al
        jnz     .err
.sec:   xor     cx, cx                          ; wait for this block's data token
.t:     call    spi_ff
        cmp     al, 0FEh
        je      .data
        loop    .t
        jmp     .err
.data:  mov     al, 1                           ; DMA: 512 bytes into ES:DI
        call    dma_go
        call    spi_ff                          ; CRC
        call    spi_ff
        mov     ax, es
        add     ax, 32
        mov     es, ax
        dec     si
        jnz     .sec
        call    rd_stop
        call    cs_off
        clc
        jmp     .out
.err:   call    rd_stop
        call    cs_off
        stc
.out:   pop     es
        pop     di
        pop     si
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret

; rd_stop: CMD12 (stop a multi-block read), then wait while the card is busy. Clobbers AX, BX, CX, DX.
rd_stop:
        xor     dx, dx
        xor     bx, bx
        mov     ax, 0FF0Ch                      ; CMD12
        call    sd_cmd
        call    spi_ff                          ; (a stuff byte may have come first)
        mov     cx, 0
.b:     call    spi_ff
        cmp     al, 0FFh
        je      .x
        loop    .b
.x:     ret

; sd_write_multi: CX (> 1) sectors from ES:BX (BX < 16) to LBA DX:AX with one CMD25. CF on
; error (the caller then goes sector by sector). Keeps AX, BX, CX, DX, ES. DS = 0.
sd_write_multi:
        push    ax
        push    bx
        push    cx
        push    dx
        push    si
        push    di
        push    es
        mov     si, cx
        mov     di, bx
        call    sd_addr
        call    cs_on
        mov     ax, 0FF19h                      ; CMD25
        call    sd_cmd
        or      al, al
        jnz     .err
.sec:   call    spi_ff                          ; gap
        mov     al, 0FCh                        ; multi-block data token
        call    spi
        mov     al, 2                           ; DMA: 512 bytes from ES:DI
        call    dma_go
        call    spi_ff                          ; CRC (ignored in SPI mode)
        call    spi_ff
        call    spi_ff                          ; data response
        and     al, 1Fh
        cmp     al, 05h
        jne     .err
        call    wr_busy
        mov     ax, es
        add     ax, 32
        mov     es, ax
        dec     si
        jnz     .sec
        mov     al, 0FDh                        ; stop token
        call    spi
        call    spi_ff
        call    wr_busy
        call    cs_off
        clc
        jmp     .out
.err:   mov     al, 0FDh
        call    spi
        call    spi_ff
        call    wr_busy
        call    cs_off
        stc
.out:   pop     es
        pop     di
        pop     si
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret

; wr_busy: wait while the card holds MISO low (programming). Clobbers AL.
wr_busy:
.b:     call    spi_ff
        or      al, al
        jz      .b
        ret

; dma_go: AL = 1 (card -> memory) or 2 (memory -> card) for the 512 bytes at ES:DI, by the SD
; DMA engine (rtl/sd_dma.v); returns when it's done. Keeps everything but AL.
dma_go: push    ax
        push    bx
        push    cx
        push    dx
        mov     bl, al                  ; the command
        mov     dx, es                  ; physical address = ES * 16 + DI, 20 bits: CL:DX
        mov     cl, 4
        rol     dx, cl
        mov     cx, dx
        and     dx, 0FFF0h
        and     cx, 000Fh
        add     dx, di
        adc     cx, 0
        mov     ax, dx
        mov     dx, SD_DMA
        out     dx, al                  ; 2C8h: bits 7:0
        inc     dx
        mov     al, ah
        out     dx, al                  ; 2C9h: bits 15:8
        inc     dx
        mov     al, cl
        out     dx, al                  ; 2CAh: bits 19:16
        inc     dx
        mov     al, bl
        out     dx, al                  ; 2CBh: go
.w:     in      al, dx
        test    al, 1
        jnz     .w
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret

; sd_read: DX:AX = LBA -> ES:BX (512 bytes). CF on error. Keeps AX, BX, CX, DX. DS = 0.
sd_read:
        push    ax
        push    bx
        push    cx
        push    dx
        push    di
        mov     di, bx
        call    sd_addr
        call    cs_on
        mov     ax, 0FF11h              ; CMD17
        call    sd_cmd
        or      al, al
        jnz     .err
        xor     cx, cx
.t:     call    spi_ff
        cmp     al, 0FEh
        je      .data
        loop    .t
        jmp     .err
.data:  mov     al, 1                   ; DMA: the 512 bytes into ES:DI
        call    dma_go
        call    spi_ff                  ; CRC
        call    spi_ff
        call    cs_off
        clc
        jmp     .out
.err:   call    cs_off
        stc
.out:   pop     di
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret

; sd_write: ES:BX (512 bytes) -> LBA DX:AX. CF on error. Keeps AX, BX, CX, DX. DS = 0.
sd_write:
        push    ax
        push    bx
        push    cx
        push    dx
        push    si
        push    ds
        mov     si, bx
        call    sd_addr
        call    cs_on
        mov     ax, 0FF18h              ; CMD24
        call    sd_cmd
        or      al, al
        jnz     .err
        call    spi_ff                  ; gap
        mov     al, 0FEh                ; data token
        call    spi
        push    di
        mov     di, si                  ; DMA: the 512 bytes from ES:SI
        mov     al, 2
        call    dma_go
        pop     di
        call    spi_ff                  ; CRC (ignored in SPI mode)
        call    spi_ff
        call    spi_ff                  ; data response
        and     al, 1Fh
        cmp     al, 05h
        jne     .err
        xor     cx, cx                  ; busy: MISO low (65536 x ~1 us; then try again)
.busy:  call    spi_ff
        or      al, al
        jnz     .done
        loop    .busy
        jmp     .busy                   ; cards may take up to ~250 ms
.done:  call    cs_off
        clc
        jmp     .out
.err:   call    cs_off
        stc
.out:   pop     ds
        pop     si
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret

        times   ROM_BLOCKS * 512 - 1 - ($ - $$) db 0FFh
        db      0                               ; checksum byte, fixed by tools/romsum.py
