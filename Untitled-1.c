#include <WiFi.h>
#include <esp_now.h>
#include "esp_wifi.h"
#include <PubSubClient.h>
#include <math.h>

static const char* WIFI_SSID = "Test";
static const char* WIFI_PASS = "123456789";
static const char* MQTT_HOST = "test.mosquitto.org";
static const uint16_t MQTT_PORT = 1883;

typedef struct __attribute__((packed)) {
  uint8_t  tail24[3];
  int16_t  tCx100;
  uint16_t humx100;
  uint8_t  status;
  uint32_t msg_counter;
} thermal_pkt_t;

enum CmdType : uint8_t { CMD_CLEAR=10, CMD_EXTEND=11, CMD_SET_LIMITS=12 };
typedef struct __attribute__((packed)) {
  uint8_t  type;
  uint32_t ms;
  float    high;
  float    low;
} cmd_pkt_t;

class GW {
public:
  static void setup() {
    Serial.begin(115200); delay(250);
    Serial.printf("[WiFi] Connecting to %s\n", WIFI_SSID);
    WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID, WIFI_PASS);
    while (WiFi.status() != WL_CONNECTED) { Serial.print("."); delay(250); }
    Serial.printf("\n[WiFi] Connected. IP=%s CH=%d\n",
                  WiFi.localIP().toString().c_str(), WiFi.channel());

    if (esp_now_init() != ESP_OK) { Serial.println("[ESP-NOW] init FAIL"); while(1) delay(1000); }
    esp_now_register_recv_cb(onNowRecv);
    esp_now_peer_info_t peer{}; memcpy(peer.peer_addr, BROADCAST, 6); peer.channel=0; peer.encrypt=false;
    esp_now_add_peer(&peer);
    Serial.println("[ESP-NOW] Ready.");

    mqtt.setServer(resolveHost(), MQTT_PORT);
    mqtt.setCallback(mqttCallback);
    ensureMqtt();
    Serial.println("[GATEWAY] Ready (multi-command + instant broadcast).");
  }

  static void loop() {
    if (WiFi.status()!=WL_CONNECTED) WiFi.reconnect();
    if (!mqtt.connected()) ensureMqtt();
    mqtt.loop();

    uint32_t t = millis();
    for (int i=0;i<MAX_BCAST;i++) {
      if (bcastQ[i].in_use && (long)(bcastQ[i].expiry_ms - t) <= 0) bcastQ[i].in_use = false;
    }
  }

private:
  static inline WiFiClient net;
  static inline PubSubClient mqtt{net};
  static inline uint8_t BROADCAST[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

  struct NodeCmdItem { bool in_use; cmd_pkt_t cmd; uint32_t expiry_ms; };
  static const int MAX_NODE_CMDS = 4;

  struct NodeEntry {
    uint8_t   tail24[3];
    uint32_t  last_seen_ms;
    NodeCmdItem q[MAX_NODE_CMDS];
    uint32_t  last_bcast_seq_served;
  };
  static const int MAX_NODES = 64;
  static inline NodeEntry nodes[MAX_NODES];

  struct BcastItem { bool in_use; uint32_t seq; cmd_pkt_t cmd; uint32_t expiry_ms; };
  static const int MAX_BCAST = 8;
  static inline BcastItem bcastQ[MAX_BCAST];
  static inline uint32_t bcast_next_seq = 1;

  static inline uint32_t nowMs(){ return millis(); }
  static inline bool tailEq(const uint8_t a[3], const uint8_t b[3]){ return a[0]==b[0] && a[1]==b[1] && a[2]==b[2]; }
  static void tailToStr(const uint8_t t[3], char out[7]){ snprintf(out,7,"%02X%02X%02X",t[0],t[1],t[2]); }
  static String nodeName(const uint8_t t[3]){ char s[7]; tailToStr(t,s); return String("node-")+s; }
  static String topicFor(const uint8_t t[3]){ char s[7]; tailToStr(t,s); return String("home/thermal/node-")+s; }

  static IPAddress resolveHost(){
    IPAddress ip;
    if (WiFi.hostByName(MQTT_HOST, ip)) {
      Serial.printf("[DNS] %s -> %s\n", MQTT_HOST, ip.toString().c_str());
      return ip;
    }
    Serial.printf("[DNS] resolve FAILED for %s\n", MQTT_HOST);
    return IPAddress(0,0,0,0);
  }

  static const char* mqttErr(int8_t s){
    switch(s){
      case MQTT_CONNECTION_TIMEOUT: return "timeout";
      case MQTT_CONNECTION_LOST:    return "conn_lost";
      case MQTT_CONNECT_FAILED:     return "connect_failed";
      case MQTT_DISCONNECTED:       return "disconnected";
      case MQTT_CONNECTED:          return "connected";
      case MQTT_CONNECT_BAD_PROTOCOL: return "bad_protocol";
      case MQTT_CONNECT_BAD_CLIENT_ID: return "bad_client_id";
      case MQTT_CONNECT_UNAVAILABLE: return "unavailable";
      case MQTT_CONNECT_BAD_CREDENTIALS: return "bad_credentials";
      case MQTT_CONNECT_UNAUTHORIZED: return "unauthorized";
      default: return "unknown";
    }
  }

  static void ensureMqtt(){
    static unsigned long next_try=0;
    unsigned long now = millis();
    if (mqtt.connected()) return;
    if (now < next_try) return;
    Serial.print("[MQTT] Connecting...");
    String cid="gw-"+String((uint32_t)ESP.getEfuseMac(),HEX);
    mqtt.setKeepAlive(30); mqtt.setSocketTimeout(5); mqtt.setBufferSize(1024);
    if (mqtt.connect(cid.c_str())) {
      Serial.println("OK");
      mqtt.subscribe("home/thermal/cmd");
      next_try = now + 5000;
    } else {
      Serial.printf("FAIL (%s)\n", mqttErr(mqtt.state()));
      static uint32_t backoff=2000; next_try = now + backoff; backoff = min<uint32_t>(backoff*2, 60000);
      mqtt.setServer(resolveHost(), MQTT_PORT);
    }
  }

  static NodeEntry* getOrAddByTail(const uint8_t tail[3]){
    uint32_t t=nowMs();
    for(int i=0;i<MAX_NODES;i++) {
      if (tailEq(nodes[i].tail24, tail)){
        nodes[i].last_seen_ms=t; return &nodes[i];
      }
    }
    for(int i=0;i<MAX_NODES;i++) {
      if (nodes[i].tail24[0]==0 && nodes[i].tail24[1]==0 && nodes[i].tail24[2]==0){
        memcpy(nodes[i].tail24, tail, 3);
        nodes[i].last_seen_ms=t;
        return &nodes[i];
      }
    }
    int oldest=0; for(int i=1;i<MAX_NODES;i++) if(nodes[i].last_seen_ms<nodes[oldest].last_seen_ms) oldest=i;
    memset(&nodes[oldest], 0, sizeof(NodeEntry));
    memcpy(nodes[oldest].tail24, tail, 3);
    nodes[oldest].last_seen_ms=t;
    return &nodes[oldest];
  }

  static bool enqueueNodeCmd(NodeEntry* n, const cmd_pkt_t& c, uint32_t ttl_ms){
    for(int i=0;i<MAX_NODE_CMDS;i++){
      if(!n->q[i].in_use){
        n->q[i].in_use=true; n->q[i].cmd=c; n->q[i].expiry_ms=nowMs()+ttl_ms;
        return true;
      }
    }
    return false;
  }

  static void enqueueBroadcast(const cmd_pkt_t& c, uint32_t ttl_ms){
    for(int i=0;i<MAX_BCAST;i++){
      if(!bcastQ[i].in_use){
        bcastQ[i].in_use=true;
        bcastQ[i].seq=bcast_next_seq++; if(bcast_next_seq==0) bcast_next_seq=1;
        bcastQ[i].cmd=c;
        bcastQ[i].expiry_ms=nowMs()+ttl_ms;
        Serial.printf("[BCAST-QUEUE] add seq=%lu type=%u ttl=%lu ms\n",
          (unsigned long)bcastQ[i].seq, c.type, (unsigned long)ttl_ms);
        return;
      }
    }
    int oldest=-1; uint32_t oldest_exp=UINT32_MAX;
    for(int i=0;i<MAX_BCAST;i++){
      if(bcastQ[i].in_use && bcastQ[i].expiry_ms<oldest_exp){ oldest=i; oldest_exp=bcastQ[i].expiry_ms; }
    }
    if(oldest<0) oldest=0;
    bcastQ[oldest].in_use=true;
    bcastQ[oldest].seq=bcast_next_seq++; if(bcast_next_seq==0) bcast_next_seq=1;
    bcastQ[oldest].cmd=c;
    bcastQ[oldest].expiry_ms=nowMs()+ttl_ms;
    Serial.printf("[BCAST-QUEUE] replaced oldest -> seq=%lu\n",(unsigned long)bcastQ[oldest].seq);
  }

  static void publishTelemetry(const thermal_pkt_t &p){
    if(!mqtt.connected()) return;
    float tC=(p.tCx100==INT16_MIN)?NAN:(p.tCx100/100.0f);
    float h =p.humx100/100.0f;
    const char* st=(p.status==1)?"high_alert":(p.status==2)?"low_alert":"ok";
    char js[220], name[7]; tailToStr(p.tail24,name);
    snprintf(js,sizeof(js),
      "{\"node\":\"node-%s\",\"tempC\":%.2f,\"hum\":%.2f,\"status\":\"%s\",\"msg_counter\":%lu}",
      name, tC, h, st, (unsigned long)p.msg_counter);
    String topic=topicFor(p.tail24);
    mqtt.publish(topic.c_str(), js);
    Serial.printf("[BRIDGE] node-%s -> %s\n", name, topic.c_str());
  }

  static void deliverToNodeNow(const uint8_t mac[6], NodeEntry* n){
    uint32_t t=nowMs();

    for(uint32_t next_seq = n->last_bcast_seq_served + 1; ; next_seq++){
      int idx=-1;
      for(int i=0;i<MAX_BCAST;i++){
        if(bcastQ[i].in_use && bcastQ[i].seq==next_seq){ idx=i; break; }
      }
      if(idx==-1) break;
      if ((long)(bcastQ[idx].expiry_ms - t) > 0){
        esp_now_send(BROADCAST, (uint8_t*)&bcastQ[idx].cmd, sizeof(bcastQ[idx].cmd));
        n->last_bcast_seq_served = bcastQ[idx].seq;
        Serial.printf("[DELIVER] BCAST seq=%lu -> %s\n",
                      (unsigned long)bcastQ[idx].seq, nodeName(n->tail24).c_str());
      } else {
        n->last_bcast_seq_served = bcastQ[idx].seq;
      }
    }

    for(int i=0;i<MAX_NODE_CMDS;i++){
      if(n->q[i].in_use){
        if((long)(n->q[i].expiry_ms - t) > 0){
          esp_now_send((uint8_t*)mac, (uint8_t*)&n->q[i].cmd, sizeof(n->q[i].cmd));
          Serial.printf("[DELIVER] UNICAST type=%u -> %s\n", n->q[i].cmd.type, nodeName(n->tail24).c_str());
        } else {
          Serial.printf("[QUEUE] expired per-node for %s\n", nodeName(n->tail24).c_str());
        }
        n->q[i].in_use=false;
      }
    }
  }

  static bool parseOneCommand(const String& s, int startPos, int endPos){
    cmd_pkt_t c; memset(&c, 0, sizeof(c)); bool ok=false;

    if (s.indexOf("\"EXTEND\"", startPos) != -1 && s.indexOf("\"EXTEND\"", startPos) < endPos){
      c.type=CMD_EXTEND; ok=true;
      int p=s.indexOf("\"ms\":", startPos); c.ms=(p!=-1 && p<endPos)? s.substring(p+5, endPos).toInt() : 30000;
    } else if (s.indexOf("\"CLEAR\"", startPos) != -1 && s.indexOf("\"CLEAR\"", startPos) < endPos){
      c.type=CMD_CLEAR; ok=true;
    } else if (s.indexOf("\"SET_LIMITS\"", startPos) != -1 && s.indexOf("\"SET_LIMITS\"", startPos) < endPos){
      c.type=CMD_SET_LIMITS; ok=true;
      int ph=s.indexOf("\"high\":", startPos), pl=s.indexOf("\"low\":", startPos);
      c.high=(ph!=-1 && ph<endPos)? s.substring(ph+7, endPos).toFloat() : NAN;
      c.low =(pl!=-1 && pl<endPos)? s.substring(pl+6, endPos).toFloat() : NAN;
    }
    if(!ok) return false;

    int pt=s.indexOf("\"ttl\":", startPos);
    uint32_t ttl_ms = (pt!=-1 && pt<endPos) ? (uint32_t)(s.substring(pt+6, endPos).toInt()*1000UL) : 60000UL;

    bool isBcast = (s.indexOf("\"broadcast\"", startPos)!=-1 && s.indexOf("\"broadcast\"", startPos)<endPos);
    uint8_t target_tail[3] = {0,0,0};
    int pn=s.indexOf("\"node\"", startPos);
    if(pn!=-1 && pn<endPos){
      int q1=s.indexOf('"', pn+6), q2=s.indexOf('"', q1+1);
      if(q1!=-1 && q2!=-1 && q2<endPos){
        String node=s.substring(q1+1,q2);
        if(node.startsWith("node-") && node.length()==11){
          target_tail[0]=strtol(node.substring(5,7).c_str(),nullptr,16);
          target_tail[1]=strtol(node.substring(7,9).c_str(),nullptr,16);
          target_tail[2]=strtol(node.substring(9,11).c_str(),nullptr,16);
        }
      }
    }

    if (isBcast && target_tail[0]==0 && target_tail[1]==0 && target_tail[2]==0){
      esp_now_send(BROADCAST, (uint8_t*)&c, sizeof(c));
      enqueueBroadcast(c, ttl_ms);
    } else if (!(target_tail[0]==0 && target_tail[1]==0 && target_tail[2]==0)){
      NodeEntry* n=getOrAddByTail(target_tail);
      if(!enqueueNodeCmd(n, c, ttl_ms)){
        Serial.printf("[QUEUE] per-node full for %s\n", nodeName(n->tail24).c_str());
      }
    } else {
      esp_now_send(BROADCAST, (uint8_t*)&c, sizeof(c));
      enqueueBroadcast(c, ttl_ms);
    }
    return true;
  }

  static void mqttCallback(char* topic, byte* payload, unsigned int len){
    String s; s.reserve(len); for(unsigned i=0;i<len;i++) s+=(char)payload[i];
    Serial.print("[MQTT] cmd "); Serial.println(s);

    int ca = s.indexOf("\"commands\"");
    if(ca!=-1){
      int lb = s.indexOf('[', ca), rb = s.lastIndexOf(']');
      if(lb!=-1 && rb!=-1 && rb>lb){
        int pos=lb+1;
        while(pos<rb){
          int ob = s.indexOf('{', pos); if(ob==-1 || ob>rb) break;
          int cb = s.indexOf('}', ob); if(cb==-1 || cb>rb) break;
          parseOneCommand(s, ob, cb+1);
          pos = cb+1;
        }
        return;
      }
    }
    parseOneCommand(s, 0, s.length());
  }

  static void onNowRecv(const esp_now_recv_info *info, const uint8_t *data, int len){
    if(len != (int)sizeof(thermal_pkt_t)) { Serial.printf("[NOW] unexpected len=%d\n", len); return; }
    thermal_pkt_t p; memcpy(&p, data, sizeof(p));

    publishTelemetry(p);

    if (p.status==1){
      cmd_pkt_t ext; memset(&ext,0,sizeof(ext)); ext.type=CMD_EXTEND; ext.ms=120000;
      esp_now_send(BROADCAST,(uint8_t*)&ext,sizeof(ext));
      Serial.println("[COOP] HIGH -> EXTEND broadcast");
    }

    NodeEntry* n = getOrAddByTail(p.tail24);
    deliverToNodeNow(info->src_addr, n);
  }
};

void setup(){ GW::setup(); }
void loop(){  GW::loop();  }
