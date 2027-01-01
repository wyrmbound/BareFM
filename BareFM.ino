/*
  ============================================================================
  BareFM v3.0  -  Transmisor FM en un ESP32 pelado, SIN chip de FM
  FLUJO: arranca en modo WiFi (panel de control) -> configuras -> "GO LIVE"
         -> apaga WiFi, enciende Bluetooth, le pasas musica desde el telefono.
  UN SOLO RADIO A LA VEZ (asi no pelean WiFi y BT). Recuerda los ajustes en
  la memoria flash (frecuencia, volumen, nombre).
  Todo corre en loop() (arquitectura del ToneTest que SI funciono). Sin tareas
  extra, sin vigilante, sin disableCore1WDT.
  ============================================================================

  *** IMPORTANTE - PARTICION ***
  Como lleva Bluetooth, el programa es grande. ANTES de subir:
     Tools -> Partition Scheme -> "Huge APP (3MB No OTA/1MB SPIFFS)"
  Si no, dira "Sketch too big".

  LIBRERIA: "ESP32-A2DP" de Phil Schatzmann. La carpeta "audio-tools" NO debe
  estar en tus librerias.

  USO:
    1) Sube. Abre Serial Monitor (115200, New Line). Presiona EN.
    2) En el telefono, conecta al WiFi "BareFM" (clave: changeme123).
    3) Abre http://192.168.4.1  -> configura frecuencia/volumen/nombre -> Aplicar.
    4) Presiona GO LIVE. El WiFi se apaga.
    5) En el telefono, empareja Bluetooth con "BareFM" y pon musica.
    6) Para reconfigurar: presiona EN (reinicia) y vuelve al paso 2.
  ============================================================================
*/

#include <Arduino.h>
#include "driver/i2s.h"
#include "soc/rtc.h"
#include "esp_cpu.h"
#include "driver/gpio.h"
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include "BluetoothA2DPSink.h"

#if __has_include("soc/regi2c_apll.h")
  #include "soc/regi2c_apll.h"
#endif
#ifndef I2C_APLL
  #define I2C_APLL 0x6D
  #define I2C_APLL_HOSTID 3
  #define I2C_APLL_DSDM2 7
  #define I2C_APLL_DSDM2_MSB 5
  #define I2C_APLL_DSDM2_LSB 0
  #define I2C_APLL_DSDM1 8
  #define I2C_APLL_DSDM0 9
#endif
extern "C" {
  void rom_i2c_writeReg(uint8_t,uint8_t,uint8_t,uint8_t);
  void rom_i2c_writeReg_Mask(uint8_t,uint8_t,uint8_t,uint8_t,uint8_t,uint8_t);
}

// ---------------- Ajustes ----------------
#define DEFAULT_FREQ_MHZ 106.1
#define FREQ_TRIM_PPM    0.0
#define MCLK_PIN   GPIO_NUM_0
#define SAMPLE_RATE 44100
#define XTAL_HZ    40000000.0
#define BATCH      1024
#define AP_SSID    "BareFM"
#define AP_PASS    "changeme123"
#define RING_SIZE  16384
#define RING_MASK  (RING_SIZE-1)
// -----------------------------------------

static const double STEP_HZ = (XTAL_HZ / 4.0) / 65536.0;
static const float  PRE_A   = 75e-6f * SAMPLE_RATE;

enum State { ST_SETUP, ST_LIVE };
enum Preview { PV_CARRIER, PV_TONE };

static State   state   = ST_SETUP;
static Preview preview = PV_CARRIER;      // en setup: silencio (carrier) o tono de prueba

static int32_t baseWord = 0;
static float   devSteps = 0, devKHz = 75.0f, toneHz = 1000.0f;
static float   volume = 1.0f;
static char    psName[9] = "BareFM  ";
static float   setFreqMHz = DEFAULT_FREQ_MHZ;
static bool    retune = true;
static uint32_t statSamples = 0, statUnderrun = 0;

static bool     goLivePending = false;
static uint32_t goLiveAt = 0;

static float sinTab[256];
static uint32_t curWord = 0xFFFFFFFF;

static volatile int16_t ring[RING_SIZE];
static volatile uint32_t ringHead=0, ringTail=0;
static inline void ringPush(int16_t s){ uint32_t h=ringHead; if(((h+1)&RING_MASK)!=(ringTail&RING_MASK)){ ring[h&RING_MASK]=s; ringHead=h+1; } }
static inline bool ringPop(int16_t &s){ uint32_t t=ringTail; if((t&RING_MASK)==(ringHead&RING_MASK)) return false; s=ring[t&RING_MASK]; ringTail=t+1; return true; }

WebServer server(80);
Preferences prefs;
BluetoothA2DPSink a2dp;

static void btData(const uint8_t *d,uint32_t len){ const int16_t *s=(const int16_t*)d; uint32_t fr=len/4; for(uint32_t i=0;i<fr;i++) ringPush((int16_t)(((int)s[2*i]+(int)s[2*i+1])/2)); }

static void apllWriteFull(uint32_t w){ rtc_clk_apll_coeff_set(1,w&0xFF,(w>>8)&0xFF,(w>>16)&0x3F); curWord=w; }
static inline void apllWriteFast(uint32_t w){
  uint32_t d=w^curWord;
  if(d&0x3F0000) rom_i2c_writeReg_Mask(I2C_APLL,I2C_APLL_HOSTID,I2C_APLL_DSDM2,I2C_APLL_DSDM2_MSB,I2C_APLL_DSDM2_LSB,(w>>16)&0x3F);
  if(d&0x00FF00) rom_i2c_writeReg(I2C_APLL,I2C_APLL_HOSTID,I2C_APLL_DSDM1,(w>>8)&0xFF);
  if(d&0x0000FF) rom_i2c_writeReg(I2C_APLL,I2C_APLL_HOSTID,I2C_APLL_DSDM0,w&0xFF);
  curWord=w;
}
static bool setFrequency(float mhz){
  if(mhz<88.0f||mhz>107.0f) return false;
  setFreqMHz=mhz;
  double effXtal=XTAL_HZ*(1.0+(double)FREQ_TRIM_PPM/1e6);
  double n=(mhz*1e6)/(effXtal/4.0)-4.0;
  baseWord=(int32_t)lround(n*65536.0); retune=true; return true;
}
static void setDeviation(float khz){ devKHz=khz; devSteps=(float)((khz*1000.0)/STEP_HZ); }

static inline float compress(float x,float &env){
  const float thr=0.25f,ratio=4.0f,makeup=2.2f,atk=0.01f,rel=0.0005f;
  float a=fabsf(x); env+=(a>env?atk:rel)*(a-env);
  float g=1.0f; if(env>thr) g=(thr+(env-thr)/ratio)/env;
  float y=x*g*makeup; if(y>1)y=1; else if(y<-1)y=-1; return y;
}

static bool startClockOutput(){
  i2s_config_t c={}; c.mode=(i2s_mode_t)(I2S_MODE_MASTER|I2S_MODE_TX); c.sample_rate=125000;
  c.bits_per_sample=I2S_BITS_PER_SAMPLE_16BIT; c.channel_format=I2S_CHANNEL_FMT_RIGHT_LEFT;
  c.communication_format=I2S_COMM_FORMAT_STAND_I2S; c.dma_buf_count=2; c.dma_buf_len=64;
  c.use_apll=true; c.tx_desc_auto_clear=true; c.fixed_mclk=32000000; c.mclk_multiple=I2S_MCLK_MULTIPLE_256;
  if(i2s_driver_install(I2S_NUM_0,&c,0,NULL)!=ESP_OK) return false;
  i2s_pin_config_t p={}; p.mck_io_num=MCLK_PIN; p.bck_io_num=I2S_PIN_NO_CHANGE;
  p.ws_io_num=I2S_PIN_NO_CHANGE; p.data_out_num=I2S_PIN_NO_CHANGE; p.data_in_num=I2S_PIN_NO_CHANGE;
  if(i2s_set_pin(I2S_NUM_0,&p)!=ESP_OK) return false;
  gpio_set_drive_capability(MCLK_PIN,GPIO_DRIVE_CAP_3);
  return true;
}

// ---- memoria flash ----
static void saveSettings(){
  prefs.begin("barefm",false);
  prefs.putFloat("freq",setFreqMHz);
  prefs.putFloat("vol",volume);
  prefs.putString("ps",String(psName));
  prefs.end();
}
static void loadSettings(){
  prefs.begin("barefm",true);
  setFreqMHz = prefs.getFloat("freq",DEFAULT_FREQ_MHZ);
  volume     = prefs.getFloat("vol",1.0f);
  String ps  = prefs.getString("ps","BareFM");
  prefs.end();
  for(int i=0;i<8;i++) psName[i]=i<ps.length()?ps[i]:' '; psName[8]=0;
}

// ---- pagina de control ----
static const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head><meta name=viewport content="width=device-width,initial-scale=1">
<title>BareFM</title><style>
body{font-family:sans-serif;max-width:460px;margin:18px auto;padding:0 16px;color:#111}
h1{font-size:22px}label{display:block;margin:14px 0 4px;font-weight:600}
input,select{font-size:17px;width:100%;padding:9px;box-sizing:border-box;border:1px solid #bbb;border-radius:8px}
.btn{font-size:18px;width:100%;padding:13px;margin-top:14px;border:0;border-radius:10px;color:#fff;cursor:pointer}
.apply{background:#2a6}.live{background:#d33;margin-top:22px}
.s{font-size:14px;color:#555;margin-top:18px;white-space:pre-line;line-height:1.5}
</style></head><body>
<h1>BareFM &mdash; Panel</h1>
<label>Frecuencia MHz (88-107)</label><input id=f type=number step=0.05 value=106.1>
<label>Volumen</label><input id=v type=range min=0.1 max=8 step=0.1 value=1>
<label>Nombre de estacion</label><input id=p maxlength=8 value=BareFM>
<label>Prueba en setup</label><select id=pv><option value=carrier>silencio (carrier)</option><option value=tono>tono de prueba</option></select>
<button class="btn apply" onclick=apply()>Aplicar y guardar</button>
<button class="btn live" onclick=golive()>&#9654; GO LIVE (pasar a Bluetooth)</button>
<div class=s id=st>cargando...</div>
<script>
function apply(){fetch(`/set?f=${f.value}&v=${v.value}&p=${encodeURIComponent(p.value)}&pv=${pv.value}`).then(u)}
function golive(){ if(confirm('Se apagara el WiFi y pasara a Bluetooth. Para reconfigurar tendras que reiniciar la placa (boton EN). Continuar?')){
  st.textContent='Apagando WiFi... en unos segundos, en tu telefono empareja Bluetooth con "BareFM" y pon musica.';
  fetch('/golive'); } }
function u(){fetch('/status').then(r=>r.json()).then(d=>{st.textContent=
`al aire: ${d.freq.toFixed(2)} MHz\nvolumen: ${d.vol}\nestacion: ${d.ps}\nmuestras: ${d.samp}`}).catch(()=>{})}
setInterval(()=>{if(!window.live)u()},1500);u();
</script></body></html>)HTML";

static void handleRoot(){ server.send_P(200,"text/html",PAGE); }
static void handleSet(){
  if(server.hasArg("f")) setFrequency(server.arg("f").toFloat());
  if(server.hasArg("v")) volume=constrain(server.arg("v").toFloat(),0.1f,8.0f);
  if(server.hasArg("p")){ String s=server.arg("p"); for(int i=0;i<8;i++) psName[i]=i<s.length()?s[i]:' '; psName[8]=0; }
  if(server.hasArg("pv")) preview = (server.arg("pv")=="tono")?PV_TONE:PV_CARRIER;
  saveSettings();
  server.send(200,"text/plain","ok");
}
static void handleStatus(){
  char b[160];
  snprintf(b,sizeof(b),"{\"freq\":%.2f,\"vol\":%.1f,\"ps\":\"%s\",\"samp\":%lu}",
    setFreqMHz,volume,psName,(unsigned long)statSamples);
  server.send(200,"application/json",b);
}
static void handleGoLive(){
  server.send(200,"text/plain","going live");
  goLivePending=true; goLiveAt=millis();      // el cambio real ocurre en loop(), tras enviar la respuesta
}

static void doGoLive(){
  Serial.println(">>> GO LIVE: apagando WiFi, encendiendo Bluetooth...");
  Serial.flush();
  saveSettings();
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(200);
  a2dp.set_stream_reader(btData,false);
  a2dp.start("BareFM");
  state=ST_LIVE;
  Serial.println(">>> EN VIVO. Empareja Bluetooth con 'BareFM' y pon musica.");
  Serial.flush();
}

void setup(){
  Serial.begin(115200);
  delay(2000);
  Serial.println("\n========== BareFM v3.0 ==========");
  loadSettings();
  for(int i=0;i<256;i++) sinTab[i]=sinf(2.0f*PI*i/256.0f);

  if(!startClockOutput()){ Serial.println("ERROR: reloj I2S no arranco."); while(true) delay(1000); }
  setFrequency(setFreqMHz); setDeviation(75.0f);

  WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID,AP_PASS);
  server.on("/",handleRoot); server.on("/set",handleSet);
  server.on("/status",handleStatus); server.on("/golive",handleGoLive);
  server.begin();

  Serial.printf("MODO SETUP (WiFi). Conecta al WiFi '%s' (clave %s) y abre http://%s\n",
    AP_SSID,AP_PASS,WiFi.softAPIP().toString().c_str());
  Serial.printf("Frecuencia guardada: %.2f MHz\n",setFreqMHz);
  Serial.println(">>> LISTO.");
  Serial.flush();
}

void loop(){
  if(state==ST_SETUP){
    server.handleClient();
    if(goLivePending && (millis()-goLiveAt)>1500){ goLivePending=false; doGoLive(); return; }
  }

  if(retune){ apllWriteFull(baseWord); retune=false; }

  // en setup con carrier = silencio: solo manten la portadora y atiende la web
  if(state==ST_SETUP && preview==PV_CARRIER){ delay(3); return; }

  // lote de muestras con tiempo preciso
  static uint32_t next=0; static bool init=false; static float phase=0, env=0, xPrev=0, lastBt=0;
  const uint32_t period=(uint32_t)getCpuFrequencyMhz()*1000000UL/SAMPLE_RATE;
  if(!init){ next=esp_cpu_get_cycle_count()+period; init=true; }

  for(int i=0;i<BATCH;i++){
    while((int32_t)(esp_cpu_get_cycle_count()-next)<0){}
    if((int32_t)(esp_cpu_get_cycle_count()-next)>(int32_t)period) next=esp_cpu_get_cycle_count();
    next+=period;

    float a=0;
    if(state==ST_LIVE){
      int16_t s; if(ringPop(s)) lastBt=s/32768.0f*volume; else { statUnderrun++; lastBt*=0.98f; }
      a=compress(lastBt,env);
      float y=a+PRE_A*(a-xPrev); xPrev=a; a=y;
    } else { // setup + tono de prueba
      phase+=toneHz/SAMPLE_RATE; if(phase>=1)phase-=1; a=0.9f*sinTab[(int)(phase*256)&255];
    }
    if(a>1)a=1; else if(a<-1)a=-1;
    apllWriteFast((uint32_t)(baseWord+(int32_t)lrintf(a*devSteps)));
    statSamples++;
  }
}
