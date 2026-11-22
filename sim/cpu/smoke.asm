; CPU smoke test: runs from 0000:0100 after the reset vector's far jump.
; Expected OUTs: 80h=68h, 81h=05h, 82h=68h, 83h=AAh; then HLT.
        cpu 8086
        org 0x100
start:  mov ax, 0x1234
        mov bx, ax
        add ax, bx              ; 2468h
        mov [0x200], ax
        out 0x80, al            ; 68h
        xor dx, dx
        mov cx, 5
.l:     inc dx
        loop .l                 ; dx = 5
        mov ax, dx
        out 0x81, al            ; 05h
        mov sp, 0x0400
        mov ax, [0x200]
        push ax
        pop si
        mov ax, si
        out 0x82, al            ; 68h
        call sub1
        out 0x83, al            ; AAh
        hlt
sub1:   mov al, 0xAA
        ret
