/*
 UniversalRC | classic ESP32-WROOM-32UE | Arduino ESP32 Dev Module
 Bench prototype. Native ESP-NOW only. No FlySky binding or servo outputs.
 Attach the UE's 2.4 GHz antenna before power. Power sticks from 3V3 and
 share GND. All six switches connect their GPIO to GND when active.

 1. Upload unchanged to remote. Set MONITOR=true on a second ESP32.
    Read both station MACs at 115200 baud. Zero address = local test only.
 2. Enter the remote MAC in TX_MAC and the second board's MAC in RX_MAC,
    e.g. {0x24,0x6F,0x28,0x01,0x02,0x03}. Reflash each with its role.
 3. Check raw endpoints and centers. Adjust calibration and REVERSE below.
    Positive = right/up. Test with propulsion disconnected. Monitor prints
    packets and echoes acknowledgments only. It cannot operate a vehicle.
 4. MODE cycles profiles while disarmed. ARM must start OFF. With link OK,
    hold throttle at idle and other axes centered, then switch ARM on.
    Link loss locks out arming until ARM is turned off and on again.
    Use a friction throttle for plane mode. A spring returns to half power!

 Custom receiver contract: little-endian Frame, same channel and peer MAC.
 Accept only matching profile, fresh sequence and valid ranges. Echo each
 accepted Frame with kind=2. Independently enforce idle at startup, disarm
 and timeout, require a fresh disarmed handshake after loss. Configure and
 test vehicle-specific safe outputs. MAC filtering is not authentication.
 This demo uses unencrypted unicast. Do not use for flight.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_idf_version.h>

constexpr bool MONITOR = false;
constexpr uint8_t TX_MAC[6] = {0,0,0,0,0,0};
constexpr uint8_t RX_MAC[6] = {0,0,0,0,0,0};
constexpr uint8_t CHANNEL = 1;
constexpr uint8_t AXIS[4] = {35,33,34,32}; // LX LY RX RY
constexpr int LOW_END[4] = {0,0,0,0};
constexpr int MID[4] = {2048,2048,2048,2048};
constexpr int HIGH_END[4] = {4095,4095,4095,4095};
constexpr bool REVERSE[4] = {false,false,false,false};
constexpr uint8_t MODE_PIN=27, BOOST_PIN=26, ARM_PIN=25;
constexpr uint8_t LEFT_CLICK=13, RIGHT_CLICK=14, AUX_PIN=4;
constexpr uint32_t TIMEOUT_MS=150;
constexpr uint32_t MAGIC=0x31435255;
const char* const names[]={"ROVER","CAR","PLANE"};

// Wire format v1. Buttons bits 0..3 = boost, left click, right click, aux.
// Rover/car: ch = steering RX, drive LY, LX, RY. Drive is bidirectional.
// Plane: ch = aileron RX, elevator RY, throttle LY, rudder LX.
// All axes -1000..1000 except plane throttle 0..1000. No automatic boost.
// Disarmed frames contain zeros. Local console shows live inputs anyway.
struct Frame {
  uint32_t magic, session, seq;
  int16_t ch[4];
  uint8_t kind, profile, armed, buttons;
};
static_assert(sizeof(Frame)==24,"Unexpected frame layout");
const uint8_t* const peer=MONITOR?TX_MAC:RX_MAC;
QueueHandle_t inbox;
bool configured=false, armed=false, ready=false, linked=false;
uint32_t sessionId, sequenceNo=0, lastAck=0, lastSeen=0, lastPrint=0;
uint8_t profile=0;
int raw[4], axisValue[4];

struct RadioCallback {
#if ESP_IDF_VERSION_MAJOR >= 5
static void receiveFrame(const esp_now_recv_info_t* info,const uint8_t* bytes,int len){
  const uint8_t* src=info->src_addr;
#else
static void receiveFrame(const uint8_t* src,const uint8_t* bytes,int len){
#endif
  if(len!=sizeof(Frame) || memcmp(src,peer,6)) return;
  Frame f;
  memcpy(&f,bytes,sizeof f);
  if(f.magic!=MAGIC || f.kind!=(MONITOR?1:2) || f.profile>2 || f.armed>1) return;
  for(int i=0;i<4;i++) if(abs((int)f.ch[i])>1000) return;
  if(f.profile==2 && f.ch[2]<0) return;
  xQueueOverwrite(inbox,&f);
}
};

void checkRadio(bool ok){
  if(!ok){
    Serial.println("Radio setup failed. Check peer address and restart.");
    while(true) delay(1000);
  }
}

void setup(){
  Serial.begin(115200);
  delay(400);
  if(!MONITOR){
    analogReadResolution(12);
    for(uint8_t pin : {MODE_PIN,BOOST_PIN,ARM_PIN,LEFT_CLICK,RIGHT_CLICK,AUX_PIN})
      pinMode(pin,INPUT_PULLUP);
  }
  checkRadio(WiFi.mode(WIFI_STA));
  WiFi.setSleep(false);
  Serial.printf("%s STA MAC %s\n",MONITOR?"MONITOR":"TX",WiFi.macAddress().c_str());
  sessionId=esp_random();
  for(int i=0;i<6;i++) configured |= peer[i]!=0;
  if(!configured){Serial.println("Local test only. Set peer MAC.");return;}
  checkRadio(!(peer[0]&1));
  inbox=xQueueCreate(1,sizeof(Frame));
  checkRadio(inbox!=nullptr);
  checkRadio(esp_wifi_set_channel(CHANNEL,WIFI_SECOND_CHAN_NONE)==ESP_OK);
  checkRadio(esp_now_init()==ESP_OK);
  esp_now_peer_info_t p={};
  memcpy(p.peer_addr,peer,6);
  p.channel=CHANNEL;
  p.ifidx=WIFI_IF_STA;
  checkRadio(esp_now_add_peer(&p)==ESP_OK);
  checkRadio(esp_now_register_recv_cb(RadioCallback::receiveFrame)==ESP_OK);
}

int readAxis(int i){
  int sum=0;
  for(int n=0;n<8;n++) sum+=analogRead(AXIS[i]);
  raw[i]=sum/8;
  int delta=raw[i]-MID[i];
  int span=delta>0?HIGH_END[i]-MID[i]:MID[i]-LOW_END[i];
  const int dead=110;
  if(abs(delta)<=dead || span<=dead) return 0;
  int value=(abs(delta)-dead)*1000/(span-dead);
  if(value>1000) value=1000;
  return ((delta<0)!=REVERSE[i])?-value:value;
}

void updateControls(){
  static uint8_t offCount=0,onCount=0,modeCount=0;
  static bool modeHeld=false;
  bool armSwitch=!digitalRead(ARM_PIN);
  if(!armSwitch){
    armed=false;
    onCount=0;
    if(offCount<10) ++offCount;
    ready=(offCount==10 && linked);
  }else{
    offCount=0;
    if(!linked) ready=armed=false;
    if(onCount<5 && ++onCount==5){
      bool idle=profile==2 ? axisValue[1]<=-950 : axisValue[1]==0;
      armed=ready && idle && !axisValue[0] && !axisValue[2] && !axisValue[3];
      ready=false;
    }
  }
  if(!digitalRead(MODE_PIN)){
    if(modeCount<5) ++modeCount;
    if(modeCount==5 && !modeHeld){
      modeHeld=true;
      if(!armSwitch && offCount==10){
        profile=(profile+1)%3;
        ready=linked=false;
        offCount=0;
      }
    }
  }else{
    if(modeCount) --modeCount;
    if(!modeCount) modeHeld=false;
  }
}

void loop(){
  uint32_t now=millis();
  Frame f={};
  if(configured && xQueueReceive(inbox,&f,0)==pdTRUE){
    if(MONITOR){
      f.kind=2;
      esp_now_send(peer,(const uint8_t*)&f,sizeof f);
      linked=true;
      lastSeen=now;
      if(now-lastPrint>=200){
        lastPrint=now;
        Serial.printf("%s arm=%u CH=%d %d %d %d buttons=%X seq=%lu\n",
          names[f.profile],f.armed,f.ch[0],f.ch[1],f.ch[2],f.ch[3],(unsigned long)f.seq);
      }
    }else if(f.session==sessionId && f.profile==profile &&
             sequenceNo-f.seq<10 && (int32_t)(f.seq-lastAck)>0){
      lastAck=f.seq;
      linked=true;
      lastSeen=now;
    }
  }
  if(linked && now-lastSeen>=TIMEOUT_MS){
    linked=armed=ready=false;
    Serial.println("LINK LOST / DISARMED");
  }
  if(MONITOR){delay(1);return;}
  static uint32_t tick=0;
  if(now-tick<10){delay(1);return;}
  tick=now;
  for(int i=0;i<4;i++) axisValue[i]=readAxis(i);
  updateControls();
  Frame out={};
  out.magic=MAGIC; out.session=sessionId; out.seq=++sequenceNo;
  out.kind=1; out.profile=profile; out.armed=armed;
  uint8_t buttons=(!digitalRead(BOOST_PIN)) | ((!digitalRead(LEFT_CLICK))<<1)
       | ((!digitalRead(RIGHT_CLICK))<<2) | ((!digitalRead(AUX_PIN))<<3);
  if(armed){
    out.buttons=buttons;
    out.ch[0]=axisValue[2];
    out.ch[1]=profile==2?axisValue[3]:axisValue[1];
    out.ch[2]=profile==2?(axisValue[1]<=-950?0:(axisValue[1]+1000)/2):axisValue[0];
    out.ch[3]=profile==2?axisValue[0]:axisValue[3];
  }
  if(configured) esp_now_send(peer,(const uint8_t*)&out,sizeof out);
  if(now-lastPrint>=200){
    lastPrint=now;
    Serial.printf("%s link=%d switch=%d armed=%d raw=%d,%d,%d,%d LX LY RX RY=%d %d %d %d buttons=%X\n",
      names[profile],linked,!digitalRead(ARM_PIN),armed,raw[0],raw[1],raw[2],raw[3],
      axisValue[0],axisValue[1],axisValue[2],axisValue[3],buttons);
  }
}
