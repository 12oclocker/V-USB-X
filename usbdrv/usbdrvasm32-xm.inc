/* Name: usbdrvasm32-xm.inc
 * Project: AVRxt V-USB, virtual USB port for Atmel's(r) AVR(r) AVRxm microcontrollers
 * Author: 12oClocker
 * Creation Date: 2026-12-19
 * Tabsize: 4
 * Copyright: (c) 2026 by 12oClocker and OBJECTIVE DEVELOPMENT Software GmbH
 * License: GNU GPL v2 (see License.txt) or GNU GPL v3
 */

/* Do not link this file! Link usbdrvasm.S instead, which includes the
 * appropriate implementation!
 */

/*
General Description:
This is the AVRxm 32 MHz version of the assembler part of the USB driver. It
requires a 32 MHz clock (21.333 cycles per bit at 1.5 Mbps Low-Speed USB,
implemented via a 21/21/22 leap-cycle cadence = 64 cycles per 3 bits).

See usbdrv.h for a description of the entire driver.

Low-Speed USB (1.5 Mbps) at 32 MHz by implementing a 21 / 21 / 22 cycle leap-cycle.
32 MHz / 1.5 MHz = 21.333 ... 64 cycles for 3 bits = 21.333 cycles/bit
Adapted from usbdrvasm315-xm.inc file.

How the 32 MHz Leap-Cycle Architecture Works

- Leap-Cycle Accumulator (leap = x4): Initializing leap = 0x55 (0b01010101)
  and adding 0x55 (subi leap, -0x55) generates a carry (C = 1) every 3rd bit
  (0x55 -> 0xAA -> 0xFF -> 0x54 [C=1]).
- Receive Path (brcs Leap): At the end of every bit path in the receiver,
  subi leap, -0x55 followed by brcs .+0 (2 cycles when C=1, 1 cycle when C=0 on
  AVRxm) stretches every 3rd bit from 21 cycles to 22 cycles—including stuffed bits.
- Transmit Path: x3 holds the USBMASK XOR toggle mask, while leap (x4) runs
  the exact same 0x55 leap-cycle accumulator (subi leap, -0x55 + brcs .+0)
  across txBitLoop, bit 7, bitstuffN, and bitstuff7.
- Sync & EOP Adjustments for 32 MHz:
	- waitForK uses .rept 11 (AVRxm sbis skip = 3 cycles: 11 * 3 = 33 cycles
	  = 1.55 bits at 32 MHz).
	- haveTwoBitsK is padded so the first data bit is sampled 22 cycles after
	  the second sync bit sample, so the first data bit averages 21.33 cycles.
	- se0Delay is adjusted to produce 43 cycles (2.016 bits at 32 MHz,
	  well inside the 2.0-bit USB Low-Speed EOP spec); 44 when the new
	  device address is assigned.

Since almost all of this code is timing critical, don't change unless you
really know what you are doing! Many parts require not only a maximum number
of CPU cycles, but even an exact number of cycles!

These are defined externally of this file:
#define usbNewDeviceAddr GPIO_GPIOR0
#define GPIO_REG1        GPIO_GPIOR1

register names
#define x1      r16
#define x2      r17
#define shift   r18
#define cnt     r19
#define x3      r20
#define x4      r21
#define x5		r22
#define bitcnt  x5
#define phase   x4
#define leap    x4

max stack usage: [ret(2), YL, SREG, YH, [sofError], bitcnt(x5), shift, x1, x2, x3, x4, cnt, ZL, ZH] = 14 bytes
nominal frequency: 32 MHz -> 21.333 cycles per bit (21 / 21 / 22 cadence = 64 cycles per 3 bits)
Numbers in brackets are clocks counted from center of last sync bit
when instruction starts (base 21-cycle frame; +1 cycle every 3rd bit via leap)
register use in receive loop to receive the data bytes:
shift     (r18) assembles the byte currently being received
x1        (r16) holds the D+ and D- line state (and unstuff return routing code)
x2        (r17) holds the previous line state
x3        (r20) is used as temporary delay/scratch register (free inside receive loop; delays < 9 cycles use nop/nop2)
leap/x4   (r21) holds the 3-bit leap-cycle accumulator (adds 0x55 per bit; Carry = +1 cycle every 3rd bit)
bitcnt/x5 (r22) counts consecutive 1-bits left before a stuff bit (and samples the stuff bit)
cnt       (r19) holds the number of bytes left in the receive buffer
YL/YH (r28:r29) points to the current write position in usbRxBuf
zl        (r30) lower crc value and crc table index (in asmcommon.inc)
zh        (r31) used for crc table accesses (in asmcommon.inc)

how leap works...
init the leap accumulator
  ldi leap, 0x55
advance the leap accumulator
  subi    leap, -0x55
  brcs    .+0
Bit	Value Advanced Carry
1	0x55	0xAA	0
2	0xAA	0xFF	0
3	0xFF	0x54	1
4	0x54	0xA9	0
5	0xA9	0xFE	0
6	0xFE	0x53	1
*/

macro POP_STANDARD ; 14 cycles on AVRxm
    pop     cnt
    pop     x4
    pop     x3
    pop     x2
    pop     x1
    pop     shift
    pop     bitcnt
    endm

macro POP_RETI     ; 7 cycles
    pop     YH
    pop     YL
    out     SREG, YL
    pop     YL
    endm

USB_INTR_VECTOR:
;order of registers pushed: YL, SREG, YH, [sofError], bitcnt, shift, x1, x2, x3, x4, cnt, ZL, ZH
    sbi     USB_INTR_PENDING, USB_INTR_PENDING_BIT ;[-33] AVRxm must clear pending interrupt flag
    push    YL                  ;[-32] push only what is necessary to sync with edge ASAP
    in      YL, SREG            ;[-31]
    push    YL                  ;[-30]
    push    YH                  ;[-29]
    ldi     YL, 0               ;[-28]
;----------------------------------------------------------------------------
; Synchronize with sync pattern:
;----------------------------------------------------------------------------
;sync byte (D-) pattern LSb to MSb: 01010100 [1 = idle = J, 0 = K]
;sync up with J to K edge during sync pattern -- use fastest possible loops

waitForJ:
    inc     YL
    sbis    USBIN, USBMINUS ;IMPORTANT: AVRxm +1 cycle than AVRxt (2,3,4 cycles)
    brne    waitForJ        ; just make sure we have ANY timeout

waitForK:
; 11 iterations * 3 cycles (AVRxm sbis skip = 3 cycles) = 33 cycles = 1.55 bits at 32 MHz
.rept 11
    sbis    USBIN, USBMINUS     ; 2 cycles if false (K), 3 cycles if true (skip rjmp)
    rjmp    foundK              ; 2 cycles when taken -> total 4 cycles after K edge
.endr

#if USB_COUNT_SOF
    lds     YL, usbSofCount
    inc     YL
    sts     usbSofCount, YL
#endif  /* USB_COUNT_SOF */
#ifdef USB_SOF_HOOK
    USB_SOF_HOOK
#endif
    rjmp    sofError

foundK:                         ; {4,6} cycles after the falling edge, average 5
; Brackets: cycle where the instruction starts, 0 = center of second K
    push    bitcnt              ;[-25]  (bitcnt is x5)
    lds     YL, usbInputBufOffset ;[-24,-23,-22]
    clr     YH                  ;[-21]
    subi    YL, lo8(-(usbRxBuf));[-20]
    sbci    YH, hi8(-(usbRxBuf));[-19]
    push    shift               ;[-18]
    ldi     shift, 0x40         ;[-17]  marker: falls out after 7 bits

    ;delay of 12 cycles
    ldi     bitcnt, 4           ;[-16] bitcnt not needed yet, so we repurpose it for delay
foundKDelay001:
    dec     bitcnt              ;[-15]     [-12]     [-9]    [-6]
    brne    foundKDelay001      ;[-14,-13] [-11,-10] [-8,-7] [-5]

    ldi     bitcnt, 5           ;[-4]   ones left before a stuff bit (sync ended in a 1)
    sbis    USBIN, USBMINUS     ;[-3,-2] second K? (2 cycles on AVRxm when false)
    rjmp    haveTwoBitsK        ;[-1,0]
    pop     shift               ;       no: undo and retry
    pop     bitcnt
    rjmp    waitForK

haveTwoBitsK:
    push    x1                  ;[1]
    push    x2                  ;[2]
    push    x3                  ;[3]
    push    x4                  ;[4]
    push    cnt                 ;[5]
    ldi     cnt, USB_BUFSIZE    ;[6]
    ldi     x2, 1<<USBPLUS      ;[7]    previous line state = K
    ldi     leap, 0x55          ;[8]    leap accumulator (x4): bit0=21, bit1=21, bit2=22 cycles

    ;delay of 13 cycles (bitloop starts at [22] for 32 MHz alignment)
    ldi     x3, 4               ;[9]
haveTwoBitsKDelay:
    dec     x3                  ;[10]    [13]    [16]    [19]
    brne    haveTwoBitsKDelay   ;[11,12] [14,15] [17,18] [20]
    nop                         ;[21]

;----------------------------------------------------------------------------
; receive loop, 21/21/22 cycles per bit (64 cycles / 3 bits = 21.333 cycles/bit)
;----------------------------------------------------------------------------
bitloop:
    in      x1, USBIN           ;[0]  sample
    andi    x1, USBMASK         ;[1]
    breq    rxSe0               ;[2]  SE0 = end of packet
    cpse    x1, x2              ;[3]
    rjmp    handle0             ;[4,5] line changed: data 0
    sec                         ;[5]  no change: data 1
    ror     shift               ;[6]
    brcs    b6checkUnstuff      ;[7]  marker out: this was bit 6

    ;delay of 8 cycles
    nop2                        ;[8,9]
    nop2                        ;[10,11]
    nop2                        ;[12,13]
    nop2                        ;[14,15]

    subi    leap, -0x55         ;[16] advance leap accumulator
    brcs    .+0                 ;[17(+1)] +1 cycle every 3rd bit
    dec     bitcnt              ;[18] count ones
    brne    bitloop             ;[19,20]
    ldi     x1, 0               ;[20] six ones after bit 0-5
    in      bitcnt, USBIN       ;[0]  sample stuff bit
    rjmp    unstuff             ;[1,2]

rxSe0:                          ; reply turnaround delay, ~32 cycles (1.5 bits at 32MHz)
    ldi     x2, 10              ; 1 cycle
rxSe0Wait:
    dec     x2                  ; 1 cycle ... dec with brne is 3*9 + 2 for last brne = 29 cycles
    brne    rxSe0Wait           ; 2 cycle if jumping back, 1 cycle if not
    rjmp    se0                 ; 2 cycles

handle0:
    mov     x2, x1              ;[6]
    ldi     bitcnt, 6           ;[7]
    lsr     shift               ;[8]
    brcs    bit7                ;[9]

    ;delay of 7 cycles
    nop2                        ;[10,11]
    nop2                        ;[12,13]
    nop2                        ;[14,15]
    nop                         ;[16]

    subi    leap, -0x55         ;[17] advance leap accumulator
    brcs    .+0                 ;[18(+1)] +1 cycle every 3rd bit
    rjmp    bitloop             ;[19,20]

b6checkUnstuff:
    dec     bitcnt              ;[9]
    breq    unstuff6            ;[10]
bit7:
    subi    cnt, 1              ;[11]
    brcs    rxOverflow          ;[12]

    ;delay of 5 cycles
    nop2                        ;[13,14]
    nop2                        ;[15,16]
    nop                         ;[17]

    subi    leap, -0x55         ;[18] advance leap accumulator for bit 6
    brcs    .+0                 ;[19(+1)] +1 cycle every 3rd bit
    in      x1, USBIN           ;[0]  sample bit 7
    andi    x1, USBMASK         ;[1]
    cpse    x1, x2              ;[2]
    rjmp    b7handle0           ;[3,4]
    sec                         ;[4]
    ror     shift               ;[5]
    st      y+, shift           ;[6]
    ldi     shift, 0x40         ;[7]

    ;delay of 8 cycles
    nop2                        ;[8,9]
    nop2                        ;[10,11]
    nop2                        ;[12,13]
    nop2                        ;[14,15]

    subi    leap, -0x55         ;[16] advance leap accumulator for bit 7
    brcs    .+0                 ;[17(+1)] +1 cycle every 3rd bit
    dec     bitcnt              ;[18]
    brne    bitloop             ;[19,20]
    ldi     x1, 1               ;[20] six ones after bit 7
    in      bitcnt, USBIN       ;[0]  sample stuff bit
    rjmp    unstuff             ;[1,2]

stuffErr:
rxOverflow:
    rjmp    overflow

b7handle0:
    mov     x2, x1              ;[5]
    ldi     bitcnt, 6           ;[6]
    lsr     shift               ;[7]
    st      y+, shift           ;[8]
    ldi     shift, 0x40         ;[9]

    ;delay of 7 cycles
    nop2                        ;[10,11]
    nop2                        ;[12,13]
    nop2                        ;[14,15]
    nop                         ;[16]

    subi    leap, -0x55         ;[17] advance leap accumulator for bit 7
    brcs    .+0                 ;[18(+1)] +1 cycle every 3rd bit
    rjmp    bitloop             ;[19,20]

unstuff6:                       ; six ones ending at bit 6
    ldi     x1, 0xFF            ;[12]

    ;delay of 5 cycles
    nop2                        ;[13,14]
    nop2                        ;[15,16]
    nop                         ;[17]

    subi    leap, -0x55         ;[18] advance leap accumulator for bit 6
    brcs    .+0                 ;[19(+1)] +1 cycle every 3rd bit
    in      bitcnt, USBIN       ;[0]  sample stuff bit
    nop2                        ;[1,2]

unstuff:                        ; x1: 0 = back to bitloop, 1 = after bit 7, 0xFF = go to bit 7
    andi    bitcnt, USBMASK     ;[3]
    eor     x2, bitcnt          ;[4]  x2 = previous state, stuff bit must differ
    breq    stuffErr            ;[5]  no transition: stuffing error
    mov     x2, bitcnt          ;[6]  stuff bit is the new previous state
    ldi     bitcnt, 6           ;[7]
    cpi     x1, 0               ;[8]
    brmi    bit7                ;[9]  note: bit7 advances leap for the stuff bit at [18..19(+1)]!
    nop                         ;[10]
    breq    unstuffDone         ;[11]
    nop                         ;[12]
unstuffDone:
    nop2                        ;[13,14]
    nop2                        ;[15,16]
    subi    leap, -0x55         ;[17] advance leap accumulator for the stuff bit
    brcs    .+0                 ;[18(+1)] +1 cycle every 3rd bit
    rjmp    bitloop             ;[19,20]

#include "asmcommon.inc"
; USB spec says:
; idle = J
; J = (D+ = 0), (D- = 1)
; K = (D+ = 1), (D- = 0)
; Spec allows 7.5 bit times from EOP to SOP for replies
; 7.5 bit times is 160 cycles at 32 MHz. ...there is plenty of time

sendNakAndReti:
    ldi     x3, USBPID_NAK  ;[-19]
    rjmp    sendX3AndReti   ;[-18,-17]
sendAckAndReti:
    ldi     cnt, USBPID_ACK ;[-18]
sendCntAndReti:
    mov     x3, cnt         ;[-17]
sendX3AndReti:
    out     GPIO_REG1, x3             ;[-16] put the x3 byte in GPIOR1
    ldi     YL, lo8(GPIO_REG1)        ;[-15]
    ldi     YH, hi8(GPIO_REG1)        ;[-14]
    ldi     cnt, 2                    ;[-13]
;   rjmp    usbSendAndReti      fallthrough

;usbSend:
;pointer to data in 'Y' (YL:YH, r28:r29)
;number of bytes in 'cnt' (r19) -- including sync byte [range 2 ... 12]
;uses:
; x1        (r16) output port mirror for USBOUT
; x2        (r17) 6-bit history for bit-stuffing (0xfc check), USBDDR setup, shifted usbNewDeviceAddr
; x3        (r20) USBMASK XOR toggle mask and no-pullup USBOUT mask in SE0
; leap/x4   (r21) 3-bit leap-cycle accumulator (0x55) and se0Delay countdown counter
; bitcnt/x5 (r22) 7-bit shifting counter (0x40 down to 0) for txBitLoop
; shift     (r18) current byte being shifted out LSB-first
; cnt       (r19) remaining bytes to transmit
; YL/YH (r28:r29) pointer to next transmit byte (or GPIO_REG1 for ACK/NAK)
;Numbers in brackets are time since first bit of sync pattern is sent (base 21; +1 every 3rd bit)
usbSendAndReti:             ; 12 cycles until SOP
    in      x2, USBDDR      ;[-12]
    ori     x2, USBMASK     ;[-11]
    sbi     USBOUT, USBMINUS;[-10] prepare idle state; D+ and D- must have been 0 (no pullups)
    ldi     leap, 0x55      ;[-9]  leap accumulator (x4): bit0=21, bit1=21, bit2=22 cycles
    in      x1, USBOUT      ;[-8]  port mirror for tx loop
    out     USBDDR, x2      ;[-7]  <- acquire bus
    ldi     x2, 0           ;[-6]  init x2 (bitstuff history) because sync starts with 0
    ldi     x3, USBMASK     ;[-5]  exor mask
    ldi     shift, 0x80     ;[-4]  sync byte is first byte sent
txByteLoop:
    ldi     bitcnt, 0x40    ;[-3]=[18]    binary 01000000
txBitLoop:                  ; the loop sends the first 7 bits of the byte
    sbrs    shift, 0        ;[-2]=[19] if we have to send a 1 don't change the line state
    eor     x1, x3          ;[-1]=[20]
    out     USBOUT, x1      ;[0]
    ror     shift           ;[1]
    ror     x2              ;[2] transfers the last sent bit to the stuffing history
didStuffN:
    ;delay of 9 cycles + 2-cycle leap check = 11 cycles (base)
    nop2                    ;[3,4]
    nop2                    ;[5,6]
    nop2                    ;[7,8]
    nop2                    ;[9,10]
    nop                     ;[11]
    subi    leap, -0x55     ;[12] advance leap accumulator
    brcs    .+0             ;[13(+1)] +1 cycle every 3rd bit

    cpi     x2, 0xfc        ;[14] if we sent six consecutive ones
    brcc    bitstuffN       ;[15]
    lsr     bitcnt          ;[16]
    brne    txBitLoop       ;[17] (2 cycles taken -> [17,18], 1 cycle fallthrough -> [17])
    ; transmit bit 7
    sbrs    shift, 0        ;[18]
    eor     x1, x3          ;[19]
didStuff7:
    ror     shift           ;[20]
    out     USBOUT, x1      ;[0] transfer bit 7 to the pins
    ror     x2              ;[1] move the bit into the stuffing history

    ;delay of 7 cycles + 2-cycle leap check = 9 cycles (base)
    nop2                    ;[2,3]
    nop2                    ;[4,5]
    nop2                    ;[6,7]
    nop                     ;[8]
    subi    leap, -0x55     ;[9] advance leap accumulator
    brcs    .+0             ;[10(+1)] +1 cycle every 3rd bit

    cpi     x2, 0xfc        ;[11]
    brcc    bitstuff7       ;[12]
    ld      shift, y+       ;[13,14] get next byte to transmit
    dec     cnt             ;[15] decrement byte counter
    brne    txByteLoop      ;[16] (2 cycles taken -> [16,17], 1 cycle fallthrough -> [16])
;make SE0:
    cbr     x1, USBMASK     ;[17]       prepare SE0 [2 bits = 42.67 cycles at 32 MHz]
    in      x2, usbNewDeviceAddr;[18]
    nop                     ;[19]
    lsl     x2              ;[20]       we compare with left shifted address
    out     USBOUT, x1      ;[0]        <-- out SE0 -- from now 43 cycles (44 on addr set) until bus idle
    subi    YL, lo8(GPIO_REG1 + 2)    ;[1] Only assign address on data packets, not ACK/NAK in x3
    sbci    YH, hi8(GPIO_REG1 + 2)    ;[2]
;2006-03-06: moved transfer of new address to usbDeviceAddr from C-Code to asm:
;set address only after data packet was sent, not after handshake
    breq    skipAddrAssign  ;[3]
    sts     usbDeviceAddr, x2       ;[4,5] if not skipped: SE0 is one cycle longer
skipAddrAssign:
;end of usbDeviceAddress transfer
    ldi     x2, 1<<USB_INTR_PENDING_BIT;[5] int0 occurred during TX -- clear pending flag
    USB_STORE_PENDING(x2)   ;[6]
    ori     x1, USBIDLE     ;[7]
    in      x2, USBDDR      ;[8]
    cbr     x2, USBMASK     ;[9] set both pins to input
    mov     x3, x1          ;[10]
    cbr     x3, USBMASK     ;[11] configure no pullup on both pins
    ldi     leap, 10        ;[12]
se0Delay:
    dec     leap            ;[13] ... [39] (10*3 - 1 = 29 cycles)
    brne    se0Delay        ;[14] ... [40,41]
    nop                     ;[42]
    out     USBOUT, x1      ;[43] <-- out J (idle) -- end of SE0 (EOP signal, 43 cycles = 2.016 bits)
    out     USBDDR, x2      ;[44] <-- release bus now
    out     USBOUT, x3      ;[45] <-- ensure no pull-up resistors are active
    rjmp    doReturn
bitstuffN:
    eor     x1, x3          ;[17] generate a zero
    ldi     x2, 0           ;[18] reset the bit stuffing history
    nop2                    ;[19,20]
    out     USBOUT, x1      ;[0] <-- send the stuffing bit
    rjmp    didStuffN       ;[1,2]
bitstuff7:
    eor     x1, x3          ;[14]
    ldi     x2, 0           ;[15] reset bit stuffing history
    clc                     ;[16] fill a zero into the shift register
    rol     shift           ;[17] compensate for ror shift at branch destination
    rjmp    didStuff7       ;[18,19]
