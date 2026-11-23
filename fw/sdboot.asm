; sdboot.asm - onechip8088 boot ROM (1 KB, overlaid on F000:FC00-FFFF at power-up)
;
; Initializes the SD card over the SPI port (2C0h-2C2h), reads the firmware header at LBA 1,
; loads the pieces it lists into SDRAM (the BIOS at FC000 and the SD disk ROM at C8000; while
; the overlay is on, writes there go through), then switches the overlay off from a trampoline
; in RAM and jumps to the BIOS's reset vector. Status goes straight to CGA text memory: there is
; no BIOS yet.
;
; Firmware header (LBA 1, written by tools/mksd.py):
;   0   'OC86FW1', 0
;   8   number of entries (word)
;   16  entries, 8 bytes each: LBA (dword), sectors (byte), 0 (byte), load segment (word)
;
; RAM scratch: 0000:0600 cursor (word), 0602 HCS request, 0603 SDHC flag; stack below 7C00;
; header buffer at 0070:0000; trampoline at 0000:0500.
;
; Build: nasm -f bin -o sdboot.bin sdboot.asm   (exactly 1024 bytes)

        cpu     8086
        bits    16
        org     0FC00h

SPI_DATA        equ     2C0h
SPI_CTL         equ     2C1h            ; read: bit 0 busy; write: bit 0 card select
SPI_DIV         equ     2C2h
SPI_AUTO        equ     2C4h            ; read: last byte, and clock the next
BOOT_CTL        equ     2C3h            ; write 0: overlay off
DIV_SLOW        equ     54              ; 398 kHz for card init
DIV_FAST        equ     2               ; 10.7 MHz

CURSOR          equ     0600h
HCS             equ     0602h
SDHC            equ     0603h
HDR_SEG         equ     0070h
TRAMP           equ     0500h

start:
        cli
        cld
        xor     ax, ax
        mov     ss, ax
        mov     sp, 7C00h
        mov     ds, ax
        mov     word [CURSOR], 0
        mov     ax, 0B800h
        mov     es, ax
        xor     di, di
        mov     ax, 0720h
        mov     cx, 2000
        rep     stosw                   ; clear the screen
        mov     si, msg_hello
        call    puts

        ; upper memory is RAM now: no stale 55AAh for the BIOS's option ROM scan (C0000-F3FFF)
        mov     ax, 0C000h
.clr:   mov     es, ax
        mov     word [es:0], 0
        add     ax, 80h                 ; every 2 KB
        cmp     ax, 0F400h
        jb      .clr

        call    sd_init
        jc      fail_card
        mov     si, msg_sdsc
        cmp     byte [SDHC], 0
        je      .p
        mov     si, msg_sdhc
.p:     call    puts

        ; header -> 0070:0000
        mov     ax, HDR_SEG
        mov     es, ax
        xor     bx, bx
        mov     ax, 1
        xor     dx, dx
        call    sd_read_retry
        jc      fail_read
        mov     ax, HDR_SEG
        mov     ds, ax
        xor     si, si
        mov     di, hdr_magic
        mov     cx, 7
.cmp:   lodsb
        cmp     al, [cs:di]
        jne     fail_hdr
        inc     di
        loop    .cmp
        mov     cx, [8]                 ; entries
        or      cx, cx
        jz      fail_hdr
        mov     si, 16
.entry: push    cx
        mov     ax, [si]                ; LBA low
        mov     dx, [si+2]              ; LBA high
        mov     cl, [si+4]              ; sectors
        xor     ch, ch
        mov     bx, [si+6]              ; segment
        mov     es, bx
        xor     bx, bx
.sec:   call    sd_read_retry           ; ES:0 <- sector DX:AX
        jc      fail_read
        mov     bx, es
        add     bx, 32                  ; next 512 bytes
        mov     es, bx
        xor     bx, bx
        add     ax, 1
        adc     dx, 0
        loop    .sec
        pop     cx
        add     si, 8
        loop    .entry

        xor     ax, ax
        mov     ds, ax
        mov     si, msg_ok
        call    puts

        ; trampoline in RAM: overlay off, then the BIOS's own reset vector
        xor     ax, ax
        mov     es, ax
        mov     di, TRAMP
        mov     si, tramp
        mov     cx, tramp_end - tramp
.cp:    mov     al, [cs:si]
        stosb
        inc     si
        loop    .cp
        jmp     0000h:TRAMP

tramp:  mov     dx, BOOT_CTL
        xor     al, al
        out     dx, al
        jmp     0F000h:0FFF0h
tramp_end:

fail_card:
        mov     si, msg_nocard
        jmp     fail
fail_read:
        mov     si, msg_rderr
        jmp     fail
fail_hdr:
        mov     si, msg_nohdr
fail:   xor     ax, ax
        mov     ds, ax
        call    puts
.h:     hlt
        jmp     .h

; ------------------------------------------------------------------ screen
; puts: CS:SI string (0-terminated, 10 = newline) at the cursor, attribute 07h.
puts:   push    ax
        push    bx
        push    cx
        push    dx
        push    di
        push    ds
        push    es
        xor     ax, ax
        mov     ds, ax
        mov     ax, 0B800h
        mov     es, ax
        mov     di, [CURSOR]
.l:     mov     al, [cs:si]
        inc     si
        or      al, al
        jz      .d
        cmp     al, 10
        jne     .c
        mov     ax, di                  ; next row
        xor     dx, dx
        mov     cx, 160
        div     cx
        inc     ax
        mul     cx
        mov     di, ax
        jmp     .l
.c:     mov     ah, 07h
        stosw
        jmp     .l
.d:     mov     [CURSOR], di
        pop     es
        pop     ds
        pop     di
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret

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

; sd_init: CF set on failure; leaves SDHC (0/1) in RAM. Needs DS = 0.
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

; sd_read: DX:AX = LBA -> ES:BX (512 bytes). CF on error. Keeps AX, BX, CX, DX.
sd_read:
        push    ax
        push    bx
        push    cx
        push    dx
        push    di
        push    ds
        mov     di, bx
        xor     cx, cx
        mov     ds, cx
        cmp     byte [SDHC], 0
        jne     .blk
        mov     cx, 9                   ; SDSC: byte address = LBA * 512
.sh:    shl     ax, 1
        rcl     dx, 1
        loop    .sh
.blk:   mov     bx, ax
        call    cs_on
        mov     ax, 0FF11h              ; CMD17
        call    sd_cmd
        or      al, al
        jnz     .err
        xor     cx, cx                  ; wait for the data token (65536 tries)
.t:     call    spi_ff
        cmp     al, 0FEh
        je      .data
        loop    .t
        jmp     .err
.data:  mov     cx, 512
        mov     dx, SPI_AUTO
        in      al, dx                  ; (the token again) and clock in byte 0
.b:     in      al, dx                  ; byte k, and clock in k+1
        stosb
        loop    .b
        call    spi_ff                  ; CRC (the first byte was clocked by the last IN)
        call    cs_off
        clc
        jmp     .out
.err:   call    cs_off
        stc
.out:   pop     ds
        pop     di
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret

; ------------------------------------------------------------------ strings
hdr_magic:  db  'OC86FW1'
msg_hello:  db  'onechip8088 SD boot: ', 0
msg_sdhc:   db  'SDHC card, ', 0
msg_sdsc:   db  'SDSC card, ', 0
msg_ok:     db  'firmware loaded', 10, 0
msg_nocard: db  'no SD card, or it did not answer', 10, 0
msg_rderr:  db  'SD read error', 10, 0
msg_nohdr:  db  10, 'no onechip8088 firmware on this card (see tools/mksd.py)', 10, 0

        times   1024 - 16 - ($ - $$) db 0FFh
reset:  jmp     0F000h:start            ; F000:FFF0
        times   1024 - ($ - $$) db 0FFh
