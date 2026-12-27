// One-shot, 3.3 V UART on Arduino D1, which is P1.10 on Nano 33 BLE.
// Reuse the idle receiver buffer. No RF, antenna, or second output pin.
#include <Arduino.h>
#include <nrf.h>
#include "prach.h"
#include "wired.h"
namespace wired {
static bool waitEvent(volatile uint32_t &flag,uint32_t maxUs){
    uint32_t start=micros();
    while(!flag)if(micros()-start>=maxUs)return false;
    return true;
}
void sendOnce(const uint32_t *words, uint32_t *readback){
    constexpr uint32_t index=10,mask=1UL<<index,pin=32+index;
    constexpr size_t bytes=4*prach::length;
    if(uint32_t(digitalPinToPinName(D1))!=pin){
        Serial.println("PIN1 ERR unexpected_pin_mapping");return;
    }
    auto *u=NRF_UARTE1;
    if(u->ENABLE || u->INTEN || (NRF_P1->DIR&mask)){
        Serial.println("PIN1 ERR peripheral_or_pin_busy");return;
    }
    const uint32_t cfg=NRF_P1->PIN_CNF[index],oldOut=NRF_P1->OUT&mask;
    // Check both weak pulls before permitting push-pull output.
    NRF_P1->PIN_CNF[index]=GPIO_PIN_CNF_PULL_Pulldown<<GPIO_PIN_CNF_PULL_Pos;
    delayMicroseconds(500);
    bool low=(NRF_P1->IN&mask)==0;
    NRF_P1->PIN_CNF[index]=GPIO_PIN_CNF_PULL_Pullup<<GPIO_PIN_CNF_PULL_Pos;
    delayMicroseconds(500);
    if(!low || !(NRF_P1->IN&mask)){
        NRF_P1->PIN_CNF[index]=cfg;
        Serial.println("PIN1 ERR line_not_floating");return;
    }
    uint32_t oldTx=u->PSEL.TXD,oldRx=u->PSEL.RXD,oldRts=u->PSEL.RTS,oldCts=u->PSEL.CTS;
    uint32_t oldBaud=u->BAUDRATE,oldConf=u->CONFIG,oldShorts=u->SHORTS;
    memset(readback,0,bytes);
    NRF_P1->OUTSET=mask;
    // Keep the input buffer enabled so the same pad can sample its own bits.
    NRF_P1->PIN_CNF[index]=GPIO_PIN_CNF_DIR_Output<<GPIO_PIN_CNF_DIR_Pos;
    u->PSEL.TXD=pin;u->PSEL.RXD=pin;
    u->PSEL.RTS=0xffffffff;u->PSEL.CTS=0xffffffff;
    u->CONFIG=0;u->SHORTS=0;
    u->BAUDRATE=UARTE_BAUDRATE_BAUDRATE_Baud115200;
    u->ENABLE=UARTE_ENABLE_ENABLE_Enabled;
    u->EVENTS_ENDTX=0;u->EVENTS_ENDRX=0;
    u->EVENTS_TXSTOPPED=0;u->EVENTS_RXTO=0;
    u->EVENTS_ERROR=0;u->ERRORSRC=u->ERRORSRC;
    u->TXD.PTR=uint32_t(words);u->TXD.MAXCNT=bytes;
    u->RXD.PTR=uint32_t(readback);u->RXD.MAXCNT=bytes;
    __DMB();
    u->TASKS_STARTRX=1;
    delayMicroseconds(200);
    uint32_t start=micros();
    u->TASKS_STARTTX=1;
    bool sent=waitEvent(u->EVENTS_ENDTX,1000000);
    uint32_t elapsed=micros()-start;
    bool received=waitEvent(u->EVENTS_ENDRX,3000);
    u->TASKS_STOPTX=1;u->TASKS_STOPRX=1;
    waitEvent(u->EVENTS_TXSTOPPED,3000);waitEvent(u->EVENTS_RXTO,3000);
    __DMB();
    uint32_t tx=u->TXD.AMOUNT,rx=u->RXD.AMOUNT,err=u->ERRORSRC;
    u->ENABLE=0;
    NRF_P1->PIN_CNF[index]=cfg;
    if(!oldOut)NRF_P1->OUTCLR=mask;
    u->PSEL.TXD=oldTx;u->PSEL.RXD=oldRx;
    u->PSEL.RTS=oldRts;u->PSEL.CTS=oldCts;
    u->CONFIG=oldConf;u->BAUDRATE=oldBaud;u->SHORTS=oldShorts;
    bool match=sent && received && !err && rx==bytes && tx==bytes && !memcmp(words,readback,bytes);
    char msg[150];
    snprintf(msg,sizeof(msg),"PIN1 P1.10 TX=%lu RX=%lu US=%lu ERR=%lu MATCH=%d DONE=%d",
        (unsigned long)tx,(unsigned long)rx,(unsigned long)elapsed,(unsigned long)err,match,sent);
    Serial.println(msg);
    if(match)for(size_t k=0;k<bytes && Serial;k+=256)
        Serial.write(reinterpret_cast<const uint8_t *>(readback)+k,256);
    Serial.println("END");
}
}
