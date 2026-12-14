; gfxtest: a boot sector that checks the CGA 640x200 graphics path (BIOS mode 6).
; It sets mode 6 through the BIOS, draws a frame round the screen, a diagonal and a
; checkerboard straight into the interleaved banks (even lines at B800:0000, odd at B800:2000),
; prints a line through the BIOS teletype (its 8x8 font in graphics), then sets the foreground
; to yellow through 3D9h and halts.
;   nasm -f bin -o gfxtest.img fw/gfxtest.asm     (boot it as the link disk: +disk=gfxtest.img)
; With -DRESTORE it then goes back to text mode 3, as a graphics program does on exit, and
; prints a line: with DIP SW2 on (128x48 at boot) the screen must come back as 128x48.
        cpu     8086
        org     7C00h
        bits    16

        cli
        xor     ax, ax
        mov     ds, ax
        mov     ss, ax
        mov     sp, 7C00h
        sti
        mov     ax, 0006h               ; mode 6: 640x200, 2 colours
        int     10h
        mov     ax, 0B800h
        mov     es, ax
        cld

        ; frame: lines 0 and 199 solid, every line's first and last pixel set
        xor     dx, dx                  ; DX = line
.line:  call    lineaddr                ; DI = start of line DX
        cmp     dx, 0
        je      .solid
        cmp     dx, 199
        je      .solid
        mov     byte [es:di], 80h
        mov     byte [es:di + 79], 01h
        jmp     .next
.solid: mov     cx, 80
        mov     al, 0FFh
        rep     stosb
.next:  inc     dx
        cmp     dx, 200
        jb      .line

        ; diagonal: pixel (3y, y) for y = 0..199
        xor     dx, dx
.diag:  call    lineaddr
        mov     ax, dx
        mov     bx, 3
        push    dx
        mul     bx                      ; AX = x
        pop     dx
        mov     cx, ax
        shr     ax, 1
        shr     ax, 1
        shr     ax, 1
        add     di, ax                  ; byte
        and     cl, 7
        mov     al, 80h
        shr     al, cl
        or      [es:di], al
        inc     dx
        cmp     dx, 200
        jb      .diag

        ; checkerboard of 8x8 squares: bytes 60-75, lines 120-183
        mov     dx, 120
.chk:   call    lineaddr
        add     di, 60
        mov     ax, dx
        mov     cl, 3
        shr     ax, cl
        and     al, 1
        mov     al, 0FFh
        jz      .even
        not     al
.even:  mov     cx, 16
.cb:    stosb
        not     al
        loop    .cb
        inc     dx
        cmp     dx, 184
        jb      .chk

        ; text through the BIOS at row 2, column 4
        mov     ah, 02h
        xor     bh, bh
        mov     dx, 0204h
        int     10h
        mov     si, msg
.txt:   lodsb
        test    al, al
        jz      .done
        mov     ah, 0Eh
        mov     bx, 0001h
        int     10h
        jmp     .txt
.done:  mov     dx, 3D9h                ; foreground: yellow
        mov     al, 0Eh
        out     dx, al
%ifdef RESTORE
        mov     ax, 0003h               ; back to text
        int     10h
        mov     si, msg2
.txt2:  lodsb
        test    al, al
        jz      .halt0
        mov     ah, 0Eh
        mov     bx, 0007h
        int     10h
        jmp     .txt2
.halt0:
%endif
        mov     al, 0E6h                ; POST code E6: finished
        out     80h, al
.halt:  hlt
        jmp     .halt

; DI = offset of line DX: (DX & 1) * 2000h + (DX >> 1) * 80
lineaddr:
        push    ax
        push    dx
        xor     di, di
        test    dl, 1
        jz      .even
        mov     di, 2000h
.even:
        mov     ax, dx
        shr     ax, 1
        mov     dx, 80
        mul     dx
        add     di, ax
        pop     dx
        pop     ax
        ret

msg:    db      "onechip8088 CGA 640x200 mode 6 test", 0
%ifdef RESTORE
msg2:   db      "back in text mode", 0
%endif

        times   510 - ($ - $$) db 0
        dw      0AA55h
