.include "m328pdef.inc"

; Register Definitions
.def temp       = r16       ; Temporary register for general use
.def temp2      = r17
.def flags      = r18       ; Stores front IR sensor states as 3-bit pattern
.def err        = r19       ; Current line position error
.def lastErr    = r20       ; Previous valid line error, used for recovery
.def spdA       = r21       ; Speed value for motor A / left motor side
.def spdB       = r22
.def parkMode   = r23       
.def markCount  = r24       ; C`ounts full black marker lines
.def ready      = r25       ; Used to prevent false marker detection at startup
.def lineLatch  = r14       ; Prevents same marker from being counted repeatedly
.def debounce   = r15       ; Debounce counter for marker detection
.def prevBay    = r13       ; Stores previous side bay sensor state

; Speed Constants for Normal Line Following.These values control motor PWM duty cycle
.equ BASESPD        = 90
.equ BOOSTSPD       = 100    ; Slightly higher speed when line is centered
.equ CORRECT        = 50     ; Reduced speed for correction movement
.equ SHARPSPD       = 100    ; Speed used for sharp correction
.equ PIVOTSPD       = 100    ; Speed used during pivot recovery
.equ INNERMID       = 50

; Speed Constants for Parking Mode
.equ PARK_BASESPD   = 45
.equ PARK_BOOSTSPD  = 50
.equ PARK_CORRECT   = 25      ; Reduced correction speed in parking zone
.equ PARK_SHARPSPD  = 50      ; Sharp correction speed in parking zone
.equ PARK_PIVOTSPD  = 55
.equ PARK_INNERMID  = 25

; Parking Marker and Turning Constants
.equ MARK_DEBOUNCE  = 2        ; Marker must be detected this many times before counting
.equ TURN90_COUNT   = 27       ; Delay loop count for approximate 90-degree turn

; Reset Vector
.org 0x0000
rjmp RESET

; RESET Section. It configures stack, sensor inputs, motor outputs, PWM
RESET:
ldi temp,HIGH(RAMEND)              ; Load high byte of RAMEND into temp
out SPH,temp                       ; Initialize high byte of stack pointer
ldi temp,LOW(RAMEND)
out SPL,temp

; Configure Front IR Sensors as Inputs
cbi DDRC,0          ; Set PC0/A0 as input for left IR sensor
cbi DDRC,1
cbi DDRC,2

sbi PORTC,0         ; Enable pull-up resistor on PC0/A0
sbi PORTC,1
sbi PORTC,2

cbi DDRB,4          ; Set PB4/D12 as input for side bay IR sensor
sbi PORTB,4

; Configure Motor Driver PWM and Standby Pins
; Arduino D5 = PD5 = OC0B = PWMA
; Arduino D6 = PD6 = OC0A = PWMB
sbi DDRD,5          ; Set PD5/D5 as output for PWM motor A
sbi DDRD,6
sbi DDRD,7

; Configure Motor Direction Pins as Outputs
sbi DDRB,0          ; Set PB0/D8 as output for AIN1
sbi DDRB,1          ; Set PB1/D9 as output for AIN2
sbi DDRB,2
sbi DDRB,3
sbi DDRB,5

; Enable Motor Driver and Clear LED
sbi PORTD,7           ; Set STBY HIGH to enable TB6612FNG motor driver
cbi PORTB,5           ; Turn OFF D13 LED initially

; Timer0 PWM Configuration in Fast PWM Mode. 
; OC0A and OC0B outputs are enabled for motor speed control.
ldi temp,(1<<WGM00)|(1<<WGM01)|(1<<COM0A1)|(1<<COM0B1)
out TCCR0A,temp      ; Set Fast PWM mode and enable OC0A/OC0B PWM outputs

ldi temp,(1<<CS01)
out TCCR0B,temp      ; Start Timer0 with prescaler 8

; Clear Control Variables
clr lastErr
clr parkMode
clr markCount
clr ready
clr lineLatch
clr debounce

; Read Initial Side Bay Sensor State
in temp,PINB            ; Read current state of PORTB input pins
andi temp,(1<<PB4)      ; Keep only PB4/D12 side sensor bit
mov prevBay,temp

; MAIN LOOP
MAIN:
clr flags

; Read Front IR Sensors
sbic PINC,0           ; Check left sensor on PC0/A0
ori flags,0b001       ; If HIGH, set bit 0 in flags
sbic PINC,1
ori flags,0b010
sbic PINC,2
ori flags,0b100

rcall UPDATE_PARK_MODE       ; Detect marker lines and enter/exit parking zone
rcall CHECK_BAY_SENSOR       ; Check side IR sensor only during park mode

; Convert Sensor Pattern into Error Value
cpi flags,0b001              ; Check if only left sensor detects black
breq ERR_N2                  ; If yes, error = -2
cpi flags,0b011              ; Check if left and center sensors detect black
breq ERR_N1                  ; If yes, error = -1
cpi flags,0b010
breq ERR_0
cpi flags,0b110
breq ERR_P1
cpi flags,0b100
breq ERR_P2
cpi flags,0b111
breq ERR_0

mov err,lastErr           ; If no known pattern, keep previous error    
rjmp CONTROL              ; Go to motor control decision section

; Error Labels
ERR_N2:
ldi err,0xFE      ; Load -2 in two's complement form
rjmp SAVEERR      ; Save this as last valid error

ERR_N1:
ldi err,0xFF      ; Load -1 in two's complement form
rjmp SAVEERR

ERR_0:
clr err
rjmp SAVEERR

ERR_P1:
ldi err,1
rjmp SAVEERR

ERR_P2:
ldi err,2

; Save Current Error
SAVEERR:
mov lastErr,err       ; Store current valid error as previous error

; Motor Control Decision Section
CONTROL:
cpi err,0
breq CASE0
cpi err,0xFF          ; Check if error = -1
breq CASE_N1          ; If yes, soft left correction
cpi err,1
breq CASE_P1
cpi err,0xFE           ; Check if error = -2
breq CASE_N2           ; If yes, sharp left correction
cpi err,2
breq CASE_P2
rjmp LOSTCHECK         ; If error unknown, check line lost condition

; Case 0: Line is Centered
CASE0:
sbrc flags,1             ; Skip next instruction if center sensor bit is clear
rjmp BOOST_FWD           ; If center sensor is HIGH, use boost speed
tst parkMode
brne CASE0_PARK
ldi temp,BASESPD
rcall FORWARD
rjmp LOSTCHECK

CASE0_PARK:
ldi temp,PARK_BASESPD
rcall FORWARD
rjmp LOSTCHECK

; Boost Forward. Used when center sensor clearly detects the line.
BOOST_FWD:
tst parkMode
brne BOOST_PARK
ldi temp,BOOSTSPD
rcall FORWARD
rjmp LOSTCHECK

BOOST_PARK:
ldi temp,PARK_BOOSTSPD      ; Load normal boost speed
rcall FORWARD               ; Move forward with boost speed
rjmp LOSTCHECK              ; Check if line is lost

; Error Cases for Line Correction
CASE_N1:
rcall LEFTSOFT              ; Slight left correction
rjmp LOSTCHECK              ; Check line state

CASE_P1:
rcall RIGHTSOFT
rjmp LOSTCHECK

CASE_N2:
rcall LEFTSHARP
rjmp LOSTCHECK

CASE_P2:
rcall RIGHTSHARP
rjmp LOSTCHECK

; Lost Line Check
; If flags = 000, none of the front sensors detect the line.
LOSTCHECK:
tst flags                 ; Test if flags = 0
breq LOST_DO_RECOVERY     ; If all sensors are LOW, line is lost
rjmp MAIN                 ; Otherwise continue main loop

; Lost Line Recovery
; If previous error was negative, pivot left. Otherwise pivot right.
LOST_DO_RECOVERY:
sbrc lastErr,7            ; Check sign bit of lastErr
rjmp DO_PLEFT             ; If negative, line was last seen on left
rjmp DO_PRIGHT            ; Otherwise line was last seen on right

DO_PLEFT:
rcall PIVOTLEFT
rjmp MAIN

DO_PRIGHT:
rcall PIVOTRIGHT
rjmp MAIN

UPDATE_PARK_MODE:         ; This subroutine detects full black marker lines using front sensors. ; When flags = 111, all three front sensors detect black.
cpi ready,1                    ; Check whether startup ready flag is set
breq UPM_READY                  ; If ready = 1, go to normal marker detection
cpi flags,0b111                 ; At startup, check if all sensors see black
breq UPM_DONE                   ; If yes, do not count it yet
ldi ready,1
rjmp UPM_DONE

UPM_READY:
cpi flags,0b111                 ; Check if all three sensors detect black marker
breq UPM_MARKER_BLACK           ; If yes, process marker detection
rjmp UPM_MARKER_NOTBLACK        ; If not, reset latch and debounce

UPM_MARKER_BLACK:             
tst lineLatch
brne UPM_DONE

inc debounce
mov temp,debounce
cpi temp,MARK_DEBOUNCE
brlo UPM_DONE

clr debounce
ldi temp,1
mov lineLatch,temp

inc markCount

cpi markCount,1
brne UPM_CHECK_EXIT

ldi parkMode,1
sbi PORTB,5
rjmp UPM_DONE

UPM_CHECK_EXIT:
cpi markCount,3
brne UPM_DONE

clr parkMode
clr markCount
cbi PORTB,5
rjmp UPM_DONE

UPM_MARKER_NOTBLACK:
clr lineLatch
clr debounce

UPM_DONE:
ret

CHECK_BAY_SENSOR:         ; Checks the side parking bay IR sensor on PB4/D12.
tst parkMode                      ; Check if parking mode is active
breq SAVE_BAY_STATE               ; If not active, only save sensor state

in temp,PINB
andi temp,(1<<PB4)

tst prevBay
brne SAVE_BAY_STATE

cpi temp,(1<<PB4)     ; Check if current bay sensor state is HIGH
brne SAVE_BAY_STATE   ; If not HIGH, do not park

rcall PARK_SEQUENCE    ; Rising edge detected: start parking sequence

SAVE_BAY_STATE:
in temp,PINB
andi temp,(1<<PB4)
mov prevBay,temp
ret

FORWARD:              ; Moves both motors forward at the speed stored in temp.
sbi PORTB,0
cbi PORTB,1
sbi PORTB,2
cbi PORTB,3
out OCR0B,temp
out OCR0A,temp
ret

LEFTSOFT:             ; Performs a soft left correction. ; The left-side motor is slowed and right-side motor moves faster.
tst parkMode
brne LEFTSOFT_PARK
sbrc flags,1            ; Check if center sensor also detects line
rjmp LSMID              ; If center active, use milder correction
ldi spdA,CORRECT        ; Load stronger correction speed
rjmp LSGO               ; Continue to set other motor speed

LSMID:
ldi spdA,INNERMID       ; Load milder inner motor speed

LSGO:
ldi spdB,BASESPD
rjmp LEFTSOFT_GO         ; Apply motor direction and PWM

LEFTSOFT_PARK:
sbrc flags,1
rjmp LSMID_PARK
ldi spdA,PARK_CORRECT
rjmp LSGO_PARK

LSMID_PARK:
ldi spdA,PARK_INNERMID

LSGO_PARK:
ldi spdB,PARK_BASESPD

LEFTSOFT_GO:
sbi PORTB,0
cbi PORTB,1
sbi PORTB,2
cbi PORTB,3
out OCR0B,spdA
out OCR0A,spdB
ret

RIGHTSOFT:                ; Performs a soft right correction. ; The right-side motor is slowed and left-side motor moves faster.
tst parkMode
brne RIGHTSOFT_PARK
sbrc flags,1              ; Check if center sensor also detects line
rjmp RSMID                ; If center active, use milder correction
ldi spdB,CORRECT          ; Load stronger correction speed
rjmp RSGO                 ; Continue to set other motor speed

RSMID:
ldi spdB,INNERMID         ; Load milder inner motor speed

RSGO:
ldi spdA,BASESPD          ; Load normal outer motor speed
rjmp RIGHTSOFT_GO         ; Apply motor direction and PWM

RIGHTSOFT_PARK:
sbrc flags,1
rjmp RSMID_PARK
ldi spdB,PARK_CORRECT
rjmp RSGO_PARK

RSMID_PARK:
ldi spdB,PARK_INNERMID

RSGO_PARK:
ldi spdA,PARK_BASESPD

RIGHTSOFT_GO:
sbi PORTB,0
cbi PORTB,1
sbi PORTB,2
cbi PORTB,3
out OCR0B,spdA
out OCR0A,spdB
ret

LEFTSHARP:            ; Performs a stronger left correction. ; One motor is slowed more while the other motor runs faster.
sbi PORTB,0               ; Set AIN1 HIGH
cbi PORTB,1               ; Set AIN2 LOW
sbi PORTB,2
cbi PORTB,3
tst parkMode              ; Check if parking mode is active
brne LEFTSHARP_PARK       ; If yes, use parking sharp speeds
ldi temp,CORRECT
out OCR0B,temp
ldi temp,SHARPSPD
out OCR0A,temp
ret

LEFTSHARP_PARK:
ldi temp,PARK_CORRECT
out OCR0B,temp
ldi temp,PARK_SHARPSPD
out OCR0A,temp
ret

RIGHTSHARP:   ; Performs a stronger right correction.
sbi PORTB,0
cbi PORTB,1
sbi PORTB,2
cbi PORTB,3
tst parkMode
brne RIGHTSHARP_PARK
ldi temp,SHARPSPD
out OCR0B,temp
ldi temp,CORRECT
out OCR0A,temp
ret

RIGHTSHARP_PARK:
ldi temp,PARK_SHARPSPD
out OCR0B,temp
ldi temp,PARK_CORRECT
out OCR0A,temp
ret

PIVOTLEFT:                   ; Used when the line is lost and lastErr was negative. ; The car pivots left to search for the line. 
cbi PORTB,0
sbi PORTB,1
sbi PORTB,2
cbi PORTB,3
tst parkMode                   ; Check if parking mode is active
brne PIVOTLEFT_PARK            ; If yes, use parking pivot speed
ldi temp,PIVOTSPD
out OCR0B,temp
out OCR0A,temp
ret

PIVOTLEFT_PARK:
ldi temp,PARK_PIVOTSPD
out OCR0B,temp
out OCR0A,temp
ret

PIVOTRIGHT:               ; Used when the line is lost and lastErr was positive or zero.
sbi PORTB,0
cbi PORTB,1
cbi PORTB,2
sbi PORTB,3
tst parkMode
brne PIVOTRIGHT_PARK
ldi temp,PIVOTSPD
out OCR0B,temp
out OCR0A,temp
ret

PIVOTRIGHT_PARK:
ldi temp,PARK_PIVOTSPD
out OCR0B,temp
out OCR0A,temp
ret

PARK_SEQUENCE:              ; Performs the complete parking movement after the side bay
rcall STOP_SHORT
rcall FORWARD_SHORT
rcall STOP_SHORT
rcall TURN_LEFT_90
rcall STOP_SHORT
rcall REVERSE_LONG

ldi temp,0                    ; Load zero speed
out OCR0B,temp                ; Stop motor A PWM
out OCR0A,temp                ; Stop motor B PWM

rjmp END_PARK

STOP_SHORT:
ldi temp,0
out OCR0B,temp
out OCR0A,temp

cbi PORTB,0                ; Clear AIN1
cbi PORTB,1                ; Clear AIN2
cbi PORTB,2                ; Clear BIN1
cbi PORTB,3                ; Clear BIN2

rcall DELAY_LONG            ; Wait while stopped
ret

FORWARD_SHORT:
sbi PORTB,0                ; Set AIN1 HIGH
cbi PORTB,1                ; Set AIN2 LOW
sbi PORTB,2                ; Set BIN1 HIGH
cbi PORTB,3                ; Set BIN2 LOW

ldi temp,120               ; Load parking forward speed
out OCR0B,temp             ; Apply speed to motor A
out OCR0A,temp           

rcall DELAY_FORWARD_SHORT

ldi temp,0
out OCR0B,temp
out OCR0A,temp
ret

TURN_LEFT_90:
cbi PORTB,0           ; Set AIN1 LOW
sbi PORTB,1           ; Set AIN2 HIGH
sbi PORTB,2
cbi PORTB,3

ldi temp,120          ; Load turning speed
out OCR0B,temp
out OCR0A,temp

rcall DELAY_TURN_90

ldi temp,0
out OCR0B,temp
out OCR0A,temp
ret

REVERSE_LONG:
cbi PORTB,0             ; Set AIN1 LOW
sbi PORTB,1             ; Set AIN2 HIGH
cbi PORTB,2
sbi PORTB,3

ldi temp,125            ; Load reverse speed for motor A
out OCR0B,temp          ; Apply speed to motor A
ldi temp,120
out OCR0A,temp

rcall DELAY_REVERSE_LONG

ldi temp,0
out OCR0B,temp
out OCR0A,temp
ret

; Final parked state.
; The car stays stopped and blinks the D13 LED forever.
END_PARK:
sbi PORTB,5            ; Turn ON D13 LED
rcall DELAY_LONG        
cbi PORTB,5            ; Turn OFF D13 LED
rcall DELAY_LONG
rjmp END_PARK

DELAY_FORWARD_SHORT:       ; Software delay for the short forward movement in parking.
ldi r24,25                      ; Outer loop count
L1:
ldi r25,200                     ; Middle loop count
L2:
ldi r26,200                     ; Inner loop count  
L3:
dec r26                         ; Decrease inner loop counter     
brne L3                         ; Repeat until r26 becomes zero
dec r25
brne L2
dec r24
brne L1
ret

DELAY_REVERSE_LONG:       ; Software delay for the long reverse movement into bay.
ldi r24,90                       ; Outer loop count
L4:
ldi r25,200                      ; Middle loop count
L5:
ldi r26,200                      ; Inner loop count
L6:
dec r26
brne L6
dec r25
brne L5
dec r24
brne L4
ret

DELAY_TURN_90:                     ; Software delay for approximate 90-degree left turn.
ldi r24,TURN90_COUNT                   ; Load outer loop count for 90-degree turn
L7:
ldi r25,200                            ; Middle loop count
L8:
ldi r26,200                            ; Inner loop count
L9: 
dec r26
brne L9
dec r25
brne L8
dec r24
brne L7
ret

DELAY_LONG:                  ; General long delay
ldi r24,100
L10:
ldi r25,200
L11:
ldi r26,200
L12:
dec r26
brne L12
dec r25
brne L11
dec r24
brne L10
ret
