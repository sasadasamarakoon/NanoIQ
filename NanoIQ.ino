// Receive only. Based on iracigt and biemster's nrf52-iqcap (MIT, LICENSE.txt).
// Do not run a BLE stack at the same time. The test registers are undocumented.
#include <Arduino.h>
#include <nrf.h>
#include "pbch.h"
#include "sib.h"
#include "baseband.h"
#include "prach.h"
#include "wired.h"
#include "model.h"
#if !defined(NRF52840_XXAA)
#error "Requires the nRF52840"
#endif
constexpr size_t countIQ = 16384;
alignas(8192) static uint32_t samples[countIQ];
static uint32_t packet[16];
static volatile uint32_t &regIQ(unsigned offset) {
  return *reinterpret_cast<volatile uint32_t *>(NRF_RADIO_BASE + offset);
}
constexpr unsigned triggerIQ=0x060, endIQ=0x160, startIQ=0x164,
    confIQ=0xa30, ptrIQ=0xa34, lenIQ=0xa38, amountIQ=0xa3c,
    clearIQ=0xa40, dmaIQ=0xa44;

static bool receive(unsigned mhz, bool raw) {
  NRF_CLOCK->TASKS_HFCLKSTART = 1;
  uint32_t t = micros();
  while (!(NRF_CLOCK->HFCLKSTAT & CLOCK_HFCLKSTAT_SRC_Msk))
    if (micros()-t > 10000) return false;
  NRF_RADIO->POWER=1;
  NRF_RADIO->MODE=RADIO_MODE_MODE_Ble_1Mbit;
  NRF_RADIO->FREQUENCY=mhz<2400 ? RADIO_FREQUENCY_MAP_Msk | (mhz-2360) : mhz-2400;
  NRF_RADIO->PCNF0=6 | (1<<8) | (2<<16);
  NRF_RADIO->PCNF1=(3<<16) | RADIO_PCNF1_WHITEEN_Msk;
  NRF_RADIO->DATAWHITEIV=38;
  NRF_RADIO->RXADDRESSES=0;
  NRF_RADIO->PACKETPTR=(uint32_t)packet;
  NRF_RADIO->CRCCNF=3 | RADIO_CRCCNF_SKIPADDR_Msk;
  NRF_RADIO->CRCPOLY=0x65b;
  NRF_RADIO->CRCINIT=0x555555;
  NRF_RADIO->SHORTS=RADIO_SHORTS_READY_START_Msk;
  if (raw) {
    regIQ(endIQ)=0;
    regIQ(startIQ)=0;
    regIQ(confIQ)=0;
    regIQ(clearIQ)=0;
    regIQ(ptrIQ)=(uint32_t)samples;
    regIQ(lenIQ)=countIQ;
    regIQ(dmaIQ)=1;
    regIQ(confIQ)=1;
  }
  NRF_RADIO->TASKS_RXEN=1;
  t=micros();
  while (NRF_RADIO->STATE!=RADIO_STATE_STATE_Rx)
    if (micros()-t>5000) return false;
  delayMicroseconds(100);
  return true;
}
static void stopRX() {
  NRF_RADIO->TASKS_DISABLE=1;
  uint32_t t=micros();
  while (NRF_RADIO->STATE && micros()-t<3000) {}
  regIQ(confIQ)=0;
  regIQ(dmaIQ)=0;
  NRF_RADIO->POWER=0;
  delayMicroseconds(10);
}
static uint32_t stamp,scheduled,epoch;
static bool timed=false,locked=false;
static bool acquire(unsigned mhz, unsigned &elapsed, unsigned &amount) {
  memset(samples,0,sizeof(samples));
  if(timed) while(int32_t(scheduled-micros())>440){}
  if (!receive(mhz,true)) { stopRX(); return false; }
  uint32_t t=micros();
  if(timed){
    while(int32_t(scheduled-micros())>2){}
    timed=false;
  }
  stamp=micros();
  regIQ(triggerIQ)=1;
  while (!regIQ(endIQ) && micros()-t<8000) {}
  __DMB();
  elapsed=micros()-t; amount=regIQ(amountIQ);
  bool ok=regIQ(endIQ);
  stopRX();
  return ok && amount==countIQ;
}
static void capture(unsigned mhz) {
  unsigned elapsed,amount;
  if (!acquire(mhz,elapsed,amount)) { Serial.println("ERR IQ"); return; }
  Serial.print("IQ "); Serial.print(mhz); Serial.print(" ");
  Serial.print(countIQ); Serial.print(" "); Serial.print(elapsed);
  Serial.print(" "); Serial.println(amount);
  for (size_t k=0; k<sizeof(samples) && Serial; k+=256)
    Serial.write(((uint8_t*)samples)+k,256);
  Serial.println("END");
}
static void sweep() {
  Serial.println("MHz,mean_dBm,peak_dBm");
  for(unsigned f=2360; f<=2500 && Serial; ++f) {
    if(!receive(f,false)) { stopRX(); Serial.println("ERR RX"); return; }
    int sum=0, peak=-128;
    for(int n=0;n<32;n++) {
      NRF_RADIO->EVENTS_RSSIEND=0;
      NRF_RADIO->TASKS_RSSISTART=1;
      uint32_t t=micros();
      while(!NRF_RADIO->EVENTS_RSSIEND)
        if(micros()-t>2000) {stopRX(); Serial.println("ERR RSSI"); return;}
      int db=-(int)NRF_RADIO->RSSISAMPLE;
      sum+=db;
      if(db>peak) peak=db;
      delayMicroseconds(10);
    }
    stopRX();
    Serial.print(f); Serial.print(","); Serial.print(sum/32.0,1);
    Serial.print(","); Serial.println(peak);
  }
  Serial.println("END");
}
// Standalone receive loop. The USB console is optional. Old host commands
// pause streaming so replies never mix with binary data.
static bool listening=true;
static unsigned bursts=0,hits=0;
static uint32_t ledAt=0;
static bool lit=false;
static bool networkKnown=false;
static uint32_t lastNetwork=0;
static bool attemptNetwork=false;
static int probePCI,probeFreq,scanIndex=0,scanCount=0;
static uint32_t nextNear=0,nextFocus=0,focusEpoch=0;
static int pending=0,independent=0;
static unsigned rounds=0;
static int delta=0;
static bool focused=false;
static void planSI(int freq,int id,const pbch::Result &r){
  if((r.payload>>21)!=4 || r.ports!=2)return;
  bool primary=freq==23925 && id==47;
  if(primary && networkKnown && millis()-lastNetwork<60000)return;
  if(!primary && freq==23925 && int32_t(millis()-nextNear)<0)return;
  if(!primary && freq==23925)nextNear=millis()+15000;
  focused=freq==23925 && (id==46 || id==188);
  delta=0;
  probePCI=id;probeFreq=freq;
  epoch=stamp+(r.position+1)/2-933-(r.sfn%16)*10000;
  locked=true;
  attemptNetwork=true;
}
static void reportCell(int freq,const pbch::Detection &d,bool nearCell){
  if(Serial){
    char msg[136];
    snprintf(msg,sizeof(msg),"CELL F=%d PCI=%d KIND=%s SCORE=%d SFN=%d BW=%d PORTS=%d",
      freq,d.pci,nearCell?"NEAR":(d.hasMib?"MIB":"SYNC"),int(d.secondary*1000),
      d.mib.sfn,int(d.mib.payload>>21),d.mib.ports);
    Serial.println(msg);
  }
  if(d.hasMib && !attemptNetwork)planSI(freq,d.pci,d.mib);
}
// Visit 2.5 MHz centres first, then fill the 500 kHz and 100 kHz gaps.
// A sweep is interleaved with the original high-sensitivity reference path.
static int centre(int index){
  int group=index/16;
  int gap=group<5?5*group:5*((group-5)/4)+1+(group-5)%4;
  return 23600+25*((index+13)%16)+gap;
}
static void searchBurst(){
  int freq=centre(scanIndex),tune=(freq+4)/10+1;
  if(!scanCount && Serial){
    char msg[64];
    snprintf(msg,sizeof(msg),"SEARCH F=%d INDEX=%d TOTAL=400",freq,scanIndex+1);
    Serial.println(msg);
  }
  unsigned elapsed,amount;
  if(!acquire(tune,elapsed,amount)){if(Serial)Serial.println("ERR IQ");return;}
  pbch::Detection d={};
  int offset=freq+10-10*tune;
  if(pbch::search(samples,offset,d)){
    reportCell(freq,d,false);
    uint32_t origin=stamp+(d.mib.position+1)/2-d.half*5000-650;
    for(int k=0;k<3 && !d.hasMib;k++){
      if(Serial && Serial.available())break;
      scheduled=origin+((micros()-origin+12999)/10000)*10000;
      timed=true;
      bool ok=acquire(tune,elapsed,amount);
      timed=false;
      if(ok && pbch::follow(samples,offset,1300-2*int32_t(stamp-scheduled),d))
        reportCell(freq,d,false);
    }
  }
  if(++scanCount>=14){
    scanCount=0;
    scanIndex=(scanIndex+1)%400;
  }
}
static void processBlock(bool replay){
  pbch::Result r={};
  uint32_t t=micros();
  bool ok=pbch::readBlock(samples,r);
  unsigned us=micros()-t;
  if(!replay && ok){
    epoch=stamp+(r.position+1)/2-933-(r.sfn%16)*10000;
    locked=true;
    planSI(23925,47,r);
    pbch::Detection d={};
    if(pbch::neighbour(r,d))reportCell(23925,d,true);
    if(int32_t(millis()-nextFocus)>=0 && (r.payload>>21)==4 && r.ports==2){
      focusEpoch=epoch;
      pending=3;
      if(focused && attemptNetwork)pending&=probePCI==46?2:1;
      nextFocus=millis()+16000;
      rounds++;
    }
  }else if(!replay){
    pbch::Detection d={};
    if(pbch::target(independent++%2?188:46,d))reportCell(23925,d,false);
  }
  if(!replay){
    bursts++;
    if(ok){
      hits++;
      digitalWrite(LED_BUILTIN,HIGH);
      lit=true;
      ledAt=millis();
    }
  }
  if(!Serial) return;
  if(ok){
    const char *bw[]={"1.4","3","5","10","15","20"};
    const int rb[]={6,15,25,50,75,100};
    const char *ng[]={"1/6","1/2","1","2"};
    unsigned idx=r.payload>>21;
    char msg[208];
    snprintf(msg,sizeof(msg),"%s PCI=47 MIB=%06lX CRC=%04X PASS MHz=%s RB=%d ports=%d SFN=%d PHICH=%s Ng=%s score=%d/1000 us=%u",
        replay?"REPLAY":"LIVE",(unsigned long)r.payload,r.crc,bw[idx],rb[idx],r.ports,r.sfn,
        (r.payload&(1UL<<20))?"extended":"normal",ng[(r.payload>>18)&3],int(r.score*1000),us);
    if(replay){
      pbch::Detection d={};
      if(pbch::neighbour(r,d)){
        size_t n=strlen(msg);
        snprintf(msg+n,sizeof(msg)-n," NEAR PCI=%d MIB=%06lX CRC=%04X PASS SFN=%d",
          d.pci,(unsigned long)d.mib.payload,d.mib.crc,d.mib.sfn);
      }
    }
    Serial.println(msg);
  }else if(replay) Serial.println("REPLAY no valid MIB");
  if(!replay && bursts%100==0){
    Serial.print("RX bursts="); Serial.print(bursts);
    Serial.print(" valid="); Serial.println(hits);
  }
}
// Timed subframe 5 in SFN mod 8 = 0 for SI-RNTI RV0.
// The reference epoch includes the capture trigger latency, common to both tunes.
static bool receiveSI(int mhz,int &late){
  uint32_t rel=micros()-epoch;
  if(!locked || rel>10000000UL) return false;
  scheduled=epoch+4990+((rel+80000+3000-4990)/80000)*80000;
  timed=true;
  unsigned elapsed,amount;
  bool ok=acquire(mhz,elapsed,amount);
  timed=false;
  late=int32_t(stamp-scheduled);
  return ok;
}
// An unconfirmed target is a timing hypothesis only. Do not send a CELL
// report for a trial, or use the timing source's identity or CRC as its own.
static void focusSI(){
  probePCI=(pending&1)?46:188;
  pending&=probePCI==46?2:1;
  probeFreq=23925;
  focused=true;
  // PCI 46 was previously synchronous. Also check the other even frame
  // phases for PCI 188. Only RV0 is decoded in this build.
  const int phases[]={0,0,4,2,6};
  delta=probePCI==46?0:phases[(rounds-1)%5];
  epoch=focusEpoch+delta*10000;
  attemptNetwork=true;
}
static void progressSI(const char *phase){
  if(!Serial || !focused)return;
  char msg[120];
  snprintf(msg,sizeof(msg),"PROBE PCI=%d STATE=%s USED=%u CLEAN=%u DELTA=%d",probePCI,phase,sib::combined(),sib::cancelled(),delta);
  Serial.println(msg);
}
static void findNetwork(){
  attemptNetwork=false;
  int mhz=(probeFreq+76)/10;
  sib::reset(probePCI,(probeFreq-10*mhz)*100000+7120000);
  sib::Network net={};
  progressSI("START");
  for(int i=0;i<(focused?14:8);i++){
    if(focused && i && i%4==0)progressSI("RX");
    if(Serial && Serial.available()) return;
    int late;
    if(!receiveSI(mhz,late)) continue;
    if(!sib::add(samples,late,net))continue;
    if(probePCI==47 && probeFreq==23925){
      networkKnown=true;
      lastNetwork=millis();
    }
    if(Serial && probePCI==47 && probeFreq==23925){
      Serial.print("BCCH1 ");
      for(unsigned j=0;j<25;j++){
        char hex[3];snprintf(hex,3,"%02X",net.block[j]);Serial.print(hex);
      }
      Serial.println();
    }
    progressSI("PASS");
    if(Serial)for(int j=0;j<net.size;j++){
      char msg[128];
      snprintf(msg,sizeof(msg),"SIB1 PCI=%d MCC=%s MNC=%s CRC24A=%06lX PASS combined=%u F=%d",
        probePCI,net.ids[j].mcc,net.ids[j].mnc,(unsigned long)net.crc,net.count,probeFreq);
      Serial.println(msg);
    }
    return;
  }
  progressSI("END");
  if(Serial){
    char msg[64];
    snprintf(msg,sizeof(msg),"MISS F=%d PCI=%d",probeFreq,probePCI);
    Serial.println(msg);
  }
}
static void getSlot(int mhz,int rv){
  if(!locked || uint32_t(micros()-epoch)>60000000UL){Serial.println("NO LOCK");return;}
  uint32_t now=micros();
  uint32_t rel=now-epoch;
  uint32_t delta=rv<4?5000+20000*rv-10:((rv-4)*1000+159990)%160000;
  uint32_t period=rv<4?80000:160000;
  scheduled=epoch+delta+((rel+period+3000-delta)/period)*period;
  scheduled-=int32_t(int64_t(scheduled-epoch)*nanoiq::offsetHz/2392500000LL);
  timed=true;
  unsigned elapsed,amount;
  if(!acquire(mhz,elapsed,amount)){timed=false;Serial.println("ERR IQ");return;}
  Serial.print("SF "); Serial.print(stamp-epoch); Serial.print(" ");
  Serial.print(int32_t(stamp-scheduled)); Serial.print(" "); Serial.println(stamp);
  for(size_t k=0;k<sizeof(samples) && Serial;k+=256)
    Serial.write(((uint8_t*)samples)+k,256);
  Serial.println("END");
}
void setup(){
  pinMode(LED_BUILTIN,OUTPUT);
  digitalWrite(LED_BUILTIN,LOW);
  Serial.begin(115200);
  Serial.setTimeout(250);
}
void loop(){
  if(lit && millis()-ledAt>=100){digitalWrite(LED_BUILTIN,LOW); lit=false;}
  if(!Serial || !Serial.available()){
    if(!listening){delay(2);return;}
    if(attemptNetwork){findNetwork();return;}
    if(pending){focusSI();return;}
    unsigned elapsed,amount;
    static unsigned turn=0;
    if(turn++%2)searchBurst();
    else if(acquire(2393,elapsed,amount)) processBlock(false);
    else {if(Serial) Serial.println("ERR IQ");delay(500);}
    // Dither the start to avoid always missing the same 10 ms frame slot.
    static uint32_t jitter=0x1754623;
    jitter=1664525UL*jitter+1013904223UL;
    delayMicroseconds((jitter>>8)%10000);
    return;
  }
  listening=false;
  char cmd[24];
  size_t n=Serial.readBytesUntil('\n',cmd,sizeof(cmd)-1);
  cmd[n]=0;
  if(n && cmd[n-1]=='\r') cmd[--n]=0;
  if(!strcmp(cmd,"mib")){
    networkKnown=false;attemptNetwork=false;
    bursts=hits=0;nextNear=nextFocus=millis();
    rounds=pending=independent=0;
    focused=false;
    sib::clearAnchor();
    scanIndex=scanCount=0;
    listening=true;
    Serial.println("NanoIQ onboard LTE RX PCI=47 tune=2393 IF=500000 SIB1 AUTO FOCUS");
  }
  else if(!strcmp(cmd,"stop")) Serial.println("IDLE");
  else if(!strcmp(cmd,"model")){
    static_assert(model::length+model::length/8<=countIQ,"Model exceeds receiver workspace");
    if(NRF_RADIO->STATE!=RADIO_STATE_STATE_Disabled){Serial.println("ERR RADIO busy");return;}
    prach::generate(samples);
    uint32_t started=micros();
    model::compare(samples);
    uint32_t elapsed=micros()-started;
    Serial.print("MODEL 16000000 14464 SC16LE USB_ONLY ");
    Serial.println(elapsed);
    for(size_t k=0;k<model::length*4 && Serial;k+=256)
      Serial.write(reinterpret_cast<uint8_t *>(samples)+k,256);
    Serial.println("END");
  }
  else if(!strcmp(cmd,"pin1")){
    // One explicit request only. No pin output at reset or during scanning.
    static_assert(2*prach::length<=countIQ,"Need two non-overlapping buffers");
    prach::generate(samples);
    wired::sendOnce(samples,samples+prach::length);
  }
  else if(!strcmp(cmd,"prach")){
    // Receiver is idle. Share its buffers for a USB-only baseband test.
    static_assert(prach::length<=countIQ,"USB vector exceeds buffer");
    uint32_t started=micros();
    prach::generate(samples);
    uint32_t elapsed=micros()-started;
    Serial.print("PRACH 0 129 1920000 1920 SC16LE USB_ONLY ");
    Serial.println(elapsed);
    for(size_t k=0;k<prach::length*4 && Serial;k+=256)
      Serial.write(reinterpret_cast<uint8_t *>(samples)+k,256);
    Serial.println("END");
  }
  else if(!strcmp(cmd,"replay")){
    Serial.println("READY 65536");
    size_t got=0;
    uint32_t start=millis();
    while(got<sizeof(samples) && Serial && millis()-start<7000){
      size_t part=sizeof(samples)-got;
      if(part>256) part=256;
      got+=Serial.readBytes((char*)samples+got,part);
    }
    if(got==sizeof(samples)) processBlock(true);
    else Serial.println("ERR replay size");
  }
  else if(!strncmp(cmd,"sf ",3)){
    int mhz=0,q=0;
    if(sscanf(cmd+3,"%d %d",&mhz,&q)==2 && mhz>=2385 && mhz<=2400 && q>=0 && q<164) getSlot(mhz,q);
    else Serial.println("ERR SF");
  }
  else if(!strcmp(cmd,"scan")) sweep();
  else if(!strncmp(cmd,"iq ",3) && n==7 && strspn(cmd+3,"0123456789")==4
          && atoi(cmd+3)>=2360 && atoi(cmd+3)<=2500) capture(atoi(cmd+3));
  else Serial.println("NanoIQ 1 RX only | mib | stop | scan | iq 2360..2500 (binary)");
}
