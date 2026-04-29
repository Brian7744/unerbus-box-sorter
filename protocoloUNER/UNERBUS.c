/*
 * UNERBUS.c
 * Libreria de comunicacion protocolo UNER
 * Reescrita - diseniado limpio sin iiTXw conflictivo
 */
#include "UNERBUS.h"
#include <stdlib.h>

#ifdef AVRGCC_ATMEGA
#include <avr/pgmspace.h>
#endif

typedef union{
    uint8_t     u8[4];
    uint8_t     i8[4];
    uint16_t    u16[2];
    int16_t     i16[2];
    uint32_t    u32;
    int32_t     i32;
    float       f;
}_uUNERBUSWork;

static _uUNERBUSWork w;

/* Header fijo: U N E R <LENGTH> : <CMD> */
static const uint8_t HEADER_MAGIC[4] = {'U', 'N', 'E', 'R'};

/*=====================================================================
 * Helpers internos para buffer circular TX
 *===================================================================*/
static void _txPutByte(_sUNERBUSHandle *aBus, uint8_t val){
    aBus->tx.buf[aBus->tx.iWrite] = val;
    aBus->tx.iWrite++;
    aBus->tx.iWrite &= aBus->tx.maxIndexRingBuf;
}

/*=====================================================================
 * UNERBUS_Init
 *===================================================================*/
void UNERBUS_Init(_sUNERBUSHandle *aBus){
    aBus->rx.header  = 0;
    aBus->rx.iRead   = 0;
    aBus->rx.iWrite  = 0;
    aBus->rx.newData = 0;
    aBus->tx.iRead   = 0;
    aBus->tx.iWrite  = 0;
    aBus->iiTXw      = 7;   /* payload empieza en posicion 7 */
}

/*=====================================================================
 * UNERBUS_WriteByte / UNERBUS_Write
 * Escribe payload en la zona reservada del buffer TX.
 * iiTXw apunta al inicio del payload (posicion 7 del paquete).
 *===================================================================*/
void UNERBUS_WriteByte(_sUNERBUSHandle *aBus, uint8_t value){
    aBus->tx.buf[aBus->iiTXw] = value;
    aBus->iiTXw++;
    aBus->iiTXw &= aBus->tx.maxIndexRingBuf;
}

void UNERBUS_Write(_sUNERBUSHandle *aBus, uint8_t *buf, uint8_t lenBuf){
    for(uint8_t i = 0; i < lenBuf; i++){
        aBus->tx.buf[aBus->iiTXw] = buf[i];
        aBus->iiTXw++;
        aBus->iiTXw &= aBus->tx.maxIndexRingBuf;
    }
}

void UNERBUS_WriteConstString(_sUNERBUSHandle *aBus, const char *buf, uint8_t lastString){
    uint8_t i = 0, value;
    #ifdef AVRGCC_ATMEGA
    value = pgm_read_byte(buf);
    #else
    value = buf[i];
    #endif
    while(value){
        aBus->tx.buf[aBus->iiTXw] = value;
        aBus->iiTXw++;
        aBus->iiTXw &= aBus->tx.maxIndexRingBuf;
        i++;
        #ifdef AVRGCC_ATMEGA
        value = pgm_read_byte(buf + i);
        #else
        value = buf[i];
        #endif
    }
    (void)lastString; /* ya no se necesita, iiTXw siempre actualizado */
}

/*=====================================================================
 * UNERBUS_Send
 *
 * Arma y encola el paquete completo en tx.buf.
 *
 * Formato:
 *   [0..3] = 'U','N','E','R'
 *   [4]    = LENGTH = 1(CMD) + lenCMD(payload) + 1(CKS)
 *   [5]    = ':'
 *   [6]    = cmdID
 *   [7..7+lenCMD-1] = payload (ya escrito por WriteByte antes de llamar)
 *   [7+lenCMD] = CKS (XOR de todos los bytes anteriores)
 *
 * Uso SIN payload:
 *   aBus->iiTXw = (aBus->tx.iWrite + 7) & aBus->tx.maxIndexRingBuf;
 *   UNERBUS_Send(&Bus, CMD, 0);
 *
 * Uso CON payload:
 *   UNERBUS_WriteByte(&Bus, dato1);
 *   UNERBUS_WriteByte(&Bus, dato2);
 *   UNERBUS_Send(&Bus, CMD, 2);
 *===================================================================*/
void UNERBUS_Send(_sUNERBUSHandle *aBus, uint8_t cmdID, uint8_t lenCMD){
    uint8_t cks = 0;
    uint8_t base = aBus->tx.iWrite; /* posicion de inicio del paquete */

    /* --- Escribir header magic U N E R --- */
    for(uint8_t i = 0; i < 4; i++){
        _txPutByte(aBus, HEADER_MAGIC[i]);
        cks ^= HEADER_MAGIC[i];
    }

    /* --- LENGTH: 1(CMD) + N(payload) + 1(CKS) --- */
    uint8_t length = lenCMD + 2;
    _txPutByte(aBus, length);
    cks ^= length;

    /* --- TOKEN ':' --- */
    _txPutByte(aBus, ':');
    cks ^= ':';

    /* --- CMD --- */
    _txPutByte(aBus, cmdID);
    cks ^= cmdID;

    /* --- Payload: ya esta en tx.buf desde iiTXw hacia atras --- */
    /* Necesitamos leer los bytes de payload que WriteByte deposito   */
    /* en la zona a partir de (base + 7)                              */
    uint8_t payloadStart = (base + 7) & aBus->tx.maxIndexRingBuf;
    for(uint8_t i = 0; i < lenCMD; i++){
        uint8_t val = aBus->tx.buf[(payloadStart + i) & aBus->tx.maxIndexRingBuf];
        /* ya esta en el buffer, solo actualizar iWrite y cks */
        (void)val;
        cks ^= aBus->tx.buf[(payloadStart + i) & aBus->tx.maxIndexRingBuf];
    }
    /* Avanzar iWrite sobre el payload */
    aBus->tx.iWrite = (payloadStart + lenCMD) & aBus->tx.maxIndexRingBuf;

    /* --- Checksum --- */
    _txPutByte(aBus, cks);

    /* Preparar iiTXw para el proximo paquete */
    aBus->iiTXw = (aBus->tx.iWrite + 7) & aBus->tx.maxIndexRingBuf;
}

/*=====================================================================
 * UNERBUS_SendToBuf - igual logica que Send pero a buffer externo
 *===================================================================*/
void UNERBUS_SendToBuf(_sUNERBUSHandle *aBus, uint8_t cmdID, uint8_t lenCMD, uint8_t *bufForSend){
    uint8_t cks = 0;
    uint8_t idx = 0;

    bufForSend[idx++] = 'U'; cks ^= 'U';
    bufForSend[idx++] = 'N'; cks ^= 'N';
    bufForSend[idx++] = 'E'; cks ^= 'E';
    bufForSend[idx++] = 'R'; cks ^= 'R';

    uint8_t length = lenCMD + 2;
    bufForSend[idx++] = length; cks ^= length;
    bufForSend[idx++] = ':';   cks ^= ':';
    bufForSend[idx++] = cmdID; cks ^= cmdID;

    for(uint8_t i = 0; i < lenCMD; i++){
        uint8_t val = aBus->tx.buf[aBus->tx.iWrite];
        bufForSend[idx++] = val;
        cks ^= val;
        aBus->tx.iWrite++;
        aBus->tx.iWrite &= aBus->tx.maxIndexRingBuf;
    }

    bufForSend[idx] = cks;
    aBus->iiTXw = (aBus->tx.iWrite + 7) & aBus->tx.maxIndexRingBuf;
}

/*=====================================================================
 * Recepcion
 *===================================================================*/
void UNERBUS_ReceiveByte(_sUNERBUSHandle *aBus, uint8_t value){
    aBus->rx.buf[aBus->rx.iWrite] = value;
    aBus->rx.iWrite++;
    aBus->rx.iWrite &= aBus->rx.maxIndexRingBuf;
}

void UNERBUS_ReceiveBuf(_sUNERBUSHandle *aBus, uint8_t *buf, uint8_t lenBuf){
    for(uint8_t i = 0; i < lenBuf; i++){
        aBus->rx.buf[aBus->rx.iWrite] = buf[i];
        aBus->rx.iWrite++;
        aBus->rx.iWrite &= aBus->rx.maxIndexRingBuf;
    }
}

/*=====================================================================
 * Decodificador de header (maquina de estados RX)
 *
 * Estados:
 *  0 = esperando 'U'
 *  1 = esperando 'N'
 *  2 = esperando 'E'
 *  3 = esperando 'R'
 *  4 = LENGTH recibido
 *  5 = esperando ':'
 *  6 = recibiendo CMD + payload + CKS
 *===================================================================*/
static void UNERBUS_DecodeHeader(_sUNERBUSHandle *aBus){
    uint8_t value;
    uint8_t index = aBus->rx.iWrite;

    while(aBus->rx.iRead != index){
        value = aBus->rx.buf[aBus->rx.iRead];

        switch(aBus->rx.header){
            case 0:
                if(value == 'U'){
                    aBus->rx.header  = 1;
                    aBus->rx.timeout = 5;
                    aBus->rx.cks     = value;
                }
                break;

            case 1:
                if(value == 'N'){ aBus->rx.cks ^= value; aBus->rx.header = 2; }
                else             { aBus->rx.header = 0; }
                break;

            case 2:
                if(value == 'E'){ aBus->rx.cks ^= value; aBus->rx.header = 3; }
                else             { aBus->rx.header = 0; }
                break;

            case 3:
                if(value == 'R'){ aBus->rx.cks ^= value; aBus->rx.header = 4; }
                else             { aBus->rx.header = 0; }
                break;

            case 4: /* LENGTH */
                aBus->rx.cks   ^= value;
                aBus->rx.nBytes = value;    /* cuantos bytes quedan (CMD+payload+CKS) */
                /* iData apunta al byte CMD (posicion actual + 2: salta el ':') */
                aBus->rx.iData  = (aBus->rx.iRead + 2) & aBus->rx.maxIndexRingBuf;
                aBus->rx.newData = 0;
                aBus->rx.header  = 5;
                break;

            case 5:
                if(value == ':'){ aBus->rx.cks ^= value; aBus->rx.header = 6; }
                else             { aBus->rx.header = 0; }
                break;

            case 6: /* CMD + payload + CKS */
                aBus->rx.nBytes--;
                if(aBus->rx.nBytes > 0){
                    /* todavia no es el CKS */
                    aBus->rx.cks ^= value;
                } else {
                    /* ultimo byte = CKS recibido */
                    aBus->rx.header = 0;
                    if(value == aBus->rx.cks){
                        if(aBus->MyDataReady != NULL)
                            aBus->MyDataReady(aBus, aBus->rx.iData);
                        else
                            aBus->rx.newData = 1;
                    }
                }
                break;

            default:
                aBus->rx.header = 0;
                break;
        }

        aBus->rx.iRead++;
        aBus->rx.iRead &= aBus->rx.maxIndexRingBuf;
    }
}

/*=====================================================================
 * Getters para leer payload recibido
 *===================================================================*/
void UNERBUS_GetBuf(_sUNERBUSHandle *aBus, uint8_t *buf, uint8_t lenBuf){
    for(uint8_t i = 0; i < lenBuf; i++){
        buf[i] = aBus->rx.buf[aBus->rx.iData];
        aBus->rx.iData++;
        aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    }
}

uint8_t UNERBUS_GetUInt8(_sUNERBUSHandle *aBus){
    w.u8[0] = aBus->rx.buf[aBus->rx.iData];
    aBus->rx.iData++;
    aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    return w.u8[0];
}

int8_t UNERBUS_GetInt8(_sUNERBUSHandle *aBus){
    w.i8[0] = aBus->rx.buf[aBus->rx.iData];
    aBus->rx.iData++;
    aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    return w.i8[0];
}

uint16_t UNERBUS_GetUInt16(_sUNERBUSHandle *aBus){
    w.u8[0] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[1] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    return w.u16[0];
}

int16_t UNERBUS_GetInt16(_sUNERBUSHandle *aBus){
    w.u8[0] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[1] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    return w.i16[0];
}

uint32_t UNERBUS_GetUInt32(_sUNERBUSHandle *aBus){
    w.u8[0] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[1] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[2] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[3] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    return w.u32;
}

int32_t UNERBUS_GetInt32(_sUNERBUSHandle *aBus){
    w.u8[0] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[1] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[2] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[3] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    return w.i32;
}

float UNERBUS_GetFloat(_sUNERBUSHandle *aBus){
    w.u8[0] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[1] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[2] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    w.u8[3] = aBus->rx.buf[aBus->rx.iData++]; aBus->rx.iData &= aBus->rx.maxIndexRingBuf;
    return w.f;
}

uint8_t UNERBUS_GetIndexRead(_sUNERBUSHandle *aBus){
    return aBus->rx.iData;
}

void UNERBUS_MoveIndexRead(_sUNERBUSHandle *aBus, int8_t offset){
    aBus->rx.iData = (aBus->rx.iData + offset) & aBus->rx.maxIndexRingBuf;
}

void UNERBUS_ResetNewData(_sUNERBUSHandle *aBus){
    aBus->rx.newData = 0;
}

/*=====================================================================
 * UNERBUS_Task  - llamar en el main loop lo mas seguido posible
 *===================================================================*/
void UNERBUS_Task(_sUNERBUSHandle *aBus){
    /* Procesar bytes recibidos */
    if(aBus->rx.iRead != aBus->rx.iWrite)
        UNERBUS_DecodeHeader(aBus);

    /* Enviar un byte pendiente */
    if(aBus->WriteUSARTByte != NULL){
        if(aBus->tx.iRead != aBus->tx.iWrite){
            if(aBus->WriteUSARTByte(aBus->tx.buf[aBus->tx.iRead])){
                aBus->tx.iRead++;
                aBus->tx.iRead &= aBus->tx.maxIndexRingBuf;
            }
        }
    }
}

/*=====================================================================
 * UNERBUS_Timeout - llamar desde ISR de timer periodico
 *===================================================================*/
void UNERBUS_Timeout(_sUNERBUSHandle *aBus){
    if(aBus->rx.timeout){
        aBus->rx.timeout--;
        if(!aBus->rx.timeout)
            aBus->rx.header = 0;
    }
}