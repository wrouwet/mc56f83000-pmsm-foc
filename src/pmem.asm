; Program memory reads for C (store.c): the 56800EX reads P space only with
; move.w P:(Rn)+. Calling convention as in the toolchain's libs/core:
; pointers in R2, R3 as byte addresses, a 16-bit argument in Y0.

        .text

; void pmem_read(int16_t *dst, const void *src, uint16_t n)
; src: the P word address times 2 (a byte address, like a pointer).
pmem_read:
        lsra    R2
        lsra    R3
        tfra    R3,R0
pmem_loop:
        tst.w   Y0
        beq     pmem_done
        move.w  P:(R0)+,X0
        move.w  X0,X:(R2)+
        dec.w   Y0
        bra     pmem_loop
pmem_done:
        rts
