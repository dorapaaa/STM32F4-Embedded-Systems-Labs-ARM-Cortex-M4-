        PRESERVE8
        THUMB

; ASCII constants

ASCII_0     EQU     0x30
ASCII_9     EQU     0x39
ASCII_A     EQU     0x41
ASCII_Z     EQU     0x5A
ASCII_a     EQU     0x61
ASCII_z     EQU     0x7A

; Global variables 

        AREA    |.data|, DATA, READWRITE
        ALIGN

        EXPORT  access_hash_value
        EXPORT  clearance_level_value
        EXPORT  lucas_value
        EXPORT  checksum_value

access_hash_value
        DCD     0

clearance_level_value
        DCD     0

lucas_value
        DCD     0

checksum_value
        DCD     0


; Look-up table for digits 0-9

        AREA    |.constdata|, DATA, READONLY
        ALIGN

digit_lut
        DCD     2, 3, 5, 7, 11, 13, 17, 19, 23, 29


; Code section

        AREA    |.text|, CODE, READONLY
        ALIGN

; uint32_t Access_Hash(const char *pin)

        EXPORT  Access_Hash

Access_Hash PROC
        PUSH    {R4, R5}

        MOVS    R3, #0 ; R3 = hash

hash_loop
        LDRB    R2, [R0]  ; R2 = current character
        ADDS    R0, R0, #1 ; move pointer to next char

        CMP     R2, #0
        BEQ     hash_done

        ADDS    R3, R3, #1 ; count character for string length

        ; Check uppercase: 'A' <= c <= 'Z'
        CMP     R2, #ASCII_A
        BLT     check_digit

        CMP     R2, #ASCII_Z
        BLE     is_uppercase

        ; Check lowercase: 'a' <= c <= 'z'
        CMP     R2, #ASCII_a
        BLT     check_digit

        CMP     R2, #ASCII_z
        BLE     is_lowercase

        B       hash_loop

is_uppercase
        ; hash += ASCII * 2
        LSLS    R4, R2, #1
        ADD     R3, R3, R4
        B       hash_loop

is_lowercase
        ; Convert lowercase to uppercase using AND mask 0xDF
        MOVS    R4, #0xDF
        ANDS    R4, R4, R2
        ADD     R3, R3, R4
        B       hash_loop

check_digit
        ; Check digit: '0' <= c <= '9'
        CMP     R2, #ASCII_0
        BLT     hash_loop

        CMP     R2, #ASCII_9
        BGT     hash_loop

        ; digit index = c - '0'
        SUBS    R4, R2, #ASCII_0

        ; hash += digit_lut[index]
        LDR     R5, =digit_lut
        LDRB    R4, [R5, R4] ; R4 = digit_lut[index]
        ADD     R3, R3, R4

        B       hash_loop

hash_done
        LDR     R4, =access_hash_value
        STR     R3, [R4]

        MOV     R0, R3 ; return hash

        POP     {R4, R5}
        BX      LR

        ENDP

; uint32_t Clearance_Level(uint32_t hash)

        EXPORT  Clearance_Level

Clearance_Level PROC
        MOVS    R1, #0 ; R1 = number of 1 bits

count_bits_loop
        CMP     R0, #0
        BEQ     modulo

        ANDS    R2, R0, #1
        ADDS    R1, R1, R2

        LSRS    R0, R0, #1
        B       count_bits_loop


modulo
        MOVS    R2, #6
        UDIV    R3, R1, R2 ; R3 = R1 / 6
        MLS     R1, R3, R2, R1 ; R1 = R1 - (R3 * 6)

clearance_done
        LDR     R3, =clearance_level_value
        STR     R1, [R3]

        MOV     R0, R1 ; return clearance level
        BX      LR

        ENDP


; uint32_t Lucas(uint32_t n)

        EXPORT  Lucas

Lucas PROC
        PUSH    {R4, R5, R6, LR}

        CMP     R0, #0
        BEQ     lucas_base_0

        CMP     R0, #1
        BEQ     lucas_base_1

        MOV     R4, R0 ; save n

        SUBS    R0, R4, #1
        BL      Lucas  ; R0 = Lucas(n-1)

        MOV     R5, R0 ; save Lucas(n-1)

        SUBS    R0, R4, #2
        BL      Lucas  ; R0 = Lucas(n-2)

        ADD     R0, R0, R5 ; R0 = Lucas(n-2) + Lucas(n-1)

        B       lucas_store

lucas_base_0
        MOVS    R0, #2
        B       lucas_store

lucas_base_1
        MOVS    R0, #1

lucas_store
        LDR     R6, =lucas_value
        STR     R0, [R6]

        POP     {R4, R5, R6, PC}

        ENDP

; uint32_t Salted_Checksum(const char *pin)

        EXPORT  Salted_Checksum

Salted_Checksum PROC
        MOVS    R1, #0 ; R1 = checksum
        MOVS    R3, #0xAA ; R3 = salt

checksum_loop
        LDRB    R2, [R0]
        ADDS    R0, R0, #1

        CMP     R2, #0
        BEQ     checksum_done

        EORS    R2, R2, R3 ; character ^ 0xAA
        EORS    R1, R1, R2 ; checksum ^= salted character

        B       checksum_loop

checksum_done
        LDR     R3, =checksum_value
        STR     R1, [R3]

        MOV     R0, R1
        BX      LR

        ENDP

        END