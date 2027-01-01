/* Bridge notifications for both Shelly and D-Bus modes. */
#include "notifications.h"
#include "truma_lin.h"
#include "storage_sleep.h"
#include "event_log.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_random.h"

typedef struct { uint16_t code; char cls; const char *text; } truma_code_t;

/* Source: Truma CP plus operating instructions, document 34020-01385, 01, 11/2022,
 * section 13.1 Heater Combi / Combi E (H), pp. 57-59, and
 * section 13.2 Heater Combi D / Combi D E (H), pp. 59-62.
 * https://www.truma.com/download/cp-plus-operating-instructions-3/?wpdmdl=51132 */
static const truma_code_t s_gas[] = {
    {17, 'W', "Water overheat condition"},
    {18, 'W', "Air overheat condition"},
    {24, 'W', "Imminent low voltage: battery voltage too low (below 10.4 V)"},
    {29, 'E', "Power consumption of the FrostControl heating element too high"},
    {42, 'W', "Window switch detects open window"},
    {43, 'E', "12 V power supply faulty (overvoltage)"},
    {45, 'W', "230 V power supply faulty"},
    {111, 'E', "Fault in the electronics"},
    {112, 'E', "Flame out or not detected, flame unstable, or gas supply interrupted"},
    {121, 'E', "Flame out or not detected, flame unstable, or gas supply interrupted"},
    {122, 'E', "Flame out or not detected, flame unstable, or gas supply interrupted"},
    {202, 'E', "Flame out or not detected, flame unstable, or gas supply interrupted"},
    {211, 'E', "Flame out or not detected, flame unstable, or gas supply interrupted"},
    {212, 'E', "Flame out or not detected, flame unstable, or gas supply interrupted"},
    {255, 'W', "Heater has no 12 V power supply or no connection to control panel"},
    {301, 'W', "12 V power supply faulty (overvoltage)"},
    {302, 'W', "12 V power supply faulty (low voltage)"},
    {303, 'W', "Risk of low voltage: battery voltage too low (below 10.4 V)"},
    {401, 'W', "Hot water mode with empty water container"},
    {402, 'W', "Air overheat condition"},
    {407, 'W', "230 V power supply faulty"},
    {408, 'W', "Gas supply interrupted in mixed mode"},
    {411, 'W', "Risk of low voltage: battery voltage too low (below 10.4 V)"},
    {412, 'W', "Window switch detects open window"},
    {417, 'W', "12 V power supply faulty (overvoltage)"},
    {418, 'W', "12 V power supply faulty (low voltage)"},
    {507, 'E', "Gas supply interrupted"},
    {516, 'E', "Gas supply interrupted"},
    {517, 'E', "Gas supply interrupted"},
    {607, 'E', "Maximum number of fault resets reached; heater is blocked"},
    {621, 'E', "Room temperature sensor or cable faulty"},
    {624, 'E', "FrostControl heating element has a short circuit"},
    {632, 'E', "230 V overheating protection has triggered"},
    {0, 0, NULL}
};
static const truma_code_t s_diesel[] = {
    {111, 'E', "Room temperature sensor or cable faulty"},
    {121, 'E', "Interruption in the metering pump - temperature switch has triggered"},
    {122, 'E', "Lack of fuel due to low tank level, empty tank, or vehicle on a slope"},
    {131, 'E', "No connection between heater and control panel"},
    {132, 'E', "FrostControl heating element has a short circuit"},
    {150, 'W', "Warm air temperature exceeded"},
    {151, 'W', "Water temperature exceeded in heater mode"},
    {152, 'E', "Water temperature exceeded in hot water mode"},
    {160, 'W', "12 V power supply faulty (low voltage)"},
    {161, 'W', "12 V power supply faulty (low voltage)"},
    {162, 'E', "Window above cowl open (window switch)"},
    {163, 'W', "One of the temperature switches has opened"},
    {164, 'W', "230 V power supply faulty"},
    {170, 'W', "Imminent low voltage (below 11.5 V)"},
    {255, 'W', "No connection between heater and control panel or heater has no 12 V power supply"},
    {301, 'W', "12 V power supply faulty (overvoltage)"},
    {302, 'W', "12 V power supply faulty (low voltage)"},
    {303, 'W', "Risk of low voltage: battery voltage too low (below 10.8 V)"},
    {411, 'W', "Risk of low voltage: battery voltage too low (below 10.8 V)"},
    {417, 'W', "12 V power supply faulty (overvoltage)"},
    {418, 'W', "12 V power supply faulty (low voltage)"},
    {423, 'W', "Initial filling required (filling function at initial start-up)"},
    {424, 'W', "Initial filling active"},
    {540, 'E', "12 V power supply faulty (overvoltage)"},
    {541, 'E', "12 V power supply faulty (low voltage)"},
    {560, 'E', "Heater will not start"},
    {561, 'E', "Cannot restart heater; operating lock is activated"},
    {565, 'E', "Heater will not start, flame repeatedly not detected"},
    {0, 0, NULL}
};


static const char *const keys[NOTIF_COUNT] = {
 "water_hot","","link_restored","truma_warning",
 "freeze_risk","link_lost","truma_fault","freezing","room_not_reaching"
};
static const char *const labels[NOTIF_COUNT] = {
 "Water hot","","Heater link restored","Truma warnings",
 "Freeze risk","Heater link lost","Truma faults","Freezing","Room not reaching setpoint"
};
static const char *level(int i) {
 return i == NOTIF_ROOM_NOT_REACHING ? "warning" : i <= NOTIF_LINK_RESTORED ? "info" : i <= NOTIF_LINK_LOST ? "warning" : "alarm";
}

typedef struct {
 bool active;
 uint32_t id;
 char level[8];
 char text[160];
 int64_t ms;
 int64_t time;
} note_t;
typedef struct {
 note_t n;
 char event[10];
} hist_t;

#define HIST_N 30
static SemaphoreHandle_t s_mx;
static note_t s_notes[NOTIF_COUNT];
static hist_t s_hist[HIST_N];
static unsigned s_hist_count, s_hist_next;
static uint32_t s_seq;
static uint32_t s_boot;

static const truma_code_t *find_code(const truma_code_t *t, uint16_t code) {
 for (; t->text; t++) if (t->code == code) return t;
 return NULL;
}

static char translate(uint16_t code, uint8_t op, bool diesel, char *out, size_t len, char *display, size_t dlen) {
 out[0]=0;
 if(display) display[0]=0;
 if (!code) {
   if (op == 1) {
     snprintf(out,len,"Truma warning");
     return 'W';
   }
   return 0;
 }
 const truma_code_t *e=find_code(diesel?s_diesel:s_gas,code);
 const char *suffix="";
 if(!e) {
   e=find_code(diesel?s_gas:s_diesel,code);
   if(e) suffix=diesel?" (Combi / Combi E)":" (Combi D / Combi D E)";
 }
 /* The 0x33 error bytes carry only the number. Known codes get their class
  * from Truma's table; for unknown codes operating status 1 means warning. */
 char cls=e?e->cls:(op==1?'W':'E');
 if(display) snprintf(display,dlen,"%c%u",cls,(unsigned)code);
 if(e) snprintf(out,len,"%c%u: %s%s",cls,(unsigned)code,e->text,suffix);
 else if(cls=='W') snprintf(out,len,"Truma warning W%u",(unsigned)code);
 else snprintf(out,len,"Truma error E%u",(unsigned)code);
 return cls;
}


static void history(const note_t *n,const char *event,int64_t now) {
 hist_t *h=&s_hist[s_hist_next];
 h->n=*n;
 h->n.ms=now;
 h->n.time=(int64_t)time(NULL);
 strlcpy(h->event,event,sizeof(h->event));
 s_hist_next=(s_hist_next+1)%HIST_N;
 if(s_hist_count<HIST_N) s_hist_count++;
 event_log_add("NOTE","%s: %s",event,n->text);
}

static void set_note(int i,bool on,const char *text,const app_config_t *cfg,int64_t now) {
 note_t *n=&s_notes[i];
 on=on && i!=NOTIF_RESERVED_1 && (cfg->notify_mask & (1U<<i));
 if(on) {
   char full[160];
   snprintf(full,sizeof(full),"%s%s",cfg->demo_mode?"DEMO: ":"",text);
   if(!n->active || strcmp(n->text,full)!=0) {
      if(n->active) history(n,"cleared",now);
      n->active=true;
      n->id=++s_seq;
      strlcpy(n->level,level(i),sizeof(n->level));
      strlcpy(n->text,full,sizeof(n->text));
      n->ms=now;
      n->time=(int64_t)time(NULL);
      history(n,"active",now);
   }
 } else if(n->active) {
   history(n,"cleared",now);
   n->active=false;
 }
}

static void fmt_temp(char *out,size_t len,float c,bool f) {
 snprintf(out,len,"%.1f %s",(double)(f?c*9.0f/5.0f+32.0f:c),f?"F":"C");
}

static bool initialized=false, prev_demo=false;
static bool seen_link=false, lost=false;
static bool prev_heat=false, prev_water=false;
static uint8_t prev_heat_target=0, prev_water_target=0;
static bool wait_water=false;
static bool rm_heat=false, rm_timing=false, rm_late=false, rm_sim=false;
static uint8_t rm_target=0;
static int64_t rm_start=0;
static float rm_sim_temp=0;
static uint8_t remembered_room=0;
static bool was_room_risk=false, was_water_risk=false, was_freezing=false;

static bool below(bool valid,float value,float threshold,bool active) {
 if(!valid) return false;
 return active ? value < threshold+0.5f : value < threshold;
}

static void update(void) {
 app_config_t cfg;
 app_config_get(&cfg);
 truma_state_t st;
 truma_lin_get_state(&st);
 int64_t now=esp_timer_get_time()/1000;
 bool demo=cfg.demo_mode;
 int sim=demo?truma_lin_demo_simulation():0;
 uint8_t save_room=0;

 xSemaphoreTake(s_mx,portMAX_DELAY);
 if(prev_demo!=demo) {
   for(int i=0;i<NOTIF_COUNT;i++) set_note(i,false,"",&cfg,now);
   initialized=false; seen_link=false; lost=false;
   wait_water=false; remembered_room=0;
   rm_heat=rm_timing=rm_late=rm_sim=false;
   was_room_risk=was_water_risk=was_freezing=false;
   prev_demo=demo;
 }

 bool link=demo || (st.lin_alive && st.has_status);
 if(demo && sim==DEMO_SIM_LINK) link=false;

 if(link) {
   if(lost) {
      set_note(NOTIF_LINK_LOST,false,"",&cfg,now);
      set_note(NOTIF_LINK_RESTORED,true,"Heater link restored",&cfg,now);
      lost=false;
   }
   seen_link=true;
 } else if(seen_link) {
   lost=true;
   set_note(NOTIF_LINK_RESTORED,false,"",&cfg,now);
   set_note(NOTIF_LINK_LOST,true,"Heater link lost: CP Plus is not answering",&cfg,now);
 }

 if(link) {
   char err[128];
   char cls=translate(st.error_code,st.operating_status,cfg.heater_diesel,err,sizeof(err),NULL,0);
   set_note(NOTIF_TRUMA_WARNING,cls=='W',err,&cfg,now);
   set_note(NOTIF_TRUMA_FAULT,cls=='E',err,&cfg,now);

   bool heat=st.target_temp_room_c>=5;
   bool water=st.target_temp_water_c!=TRUMA_WATER_OFF;
   if(!initialized) {
      prev_heat=heat; prev_water=water;
      prev_heat_target=st.target_temp_room_c;
      prev_water_target=st.target_temp_water_c;
      wait_water=demo && water;
      initialized=true;
   } else {
      if(water && (!prev_water || (st.target_temp_water_c!=prev_water_target && st.target_temp_water_c!=TRUMA_WATER_OFF))) wait_water=true;
   }
   float wt=st.target_temp_water_c==TRUMA_WATER_ECO?40.0f:60.0f;
   char msg[128],a[24],b[24];

   if(!water) { wait_water=false; set_note(NOTIF_WATER_HOT,false,"",&cfg,now); }
   else if(wait_water && st.water_temp_valid && st.current_temp_water_c>=wt) {
      wait_water=false;
      fmt_temp(a,sizeof(a),st.current_temp_water_c,cfg.temp_fahrenheit);
      snprintf(msg,sizeof(msg),"Water hot (%s)",a);
      set_note(NOTIF_WATER_HOT,false,"",&cfg,now);
      set_note(NOTIF_WATER_HOT,true,msg,&cfg,now);
   }
   bool sim_room=demo && sim==DEMO_SIM_ROOM;
   if(!heat) {
      rm_timing=false; rm_late=false; rm_sim=false;
   } else {
      bool start=!rm_heat || st.target_temp_room_c>rm_target;
      if(start || (sim_room && !rm_sim)) {
         rm_timing=false; rm_late=false;
      }
      float current=st.current_temp_room_c;
      bool valid=st.room_temp_valid;
      if(sim_room) {
         float limit=(float)st.target_temp_room_c-cfg.room_tolerance_c;
         if(start || !rm_sim) {
            rm_sim_temp=limit-2.0f;
            float floor_temp=cfg.freezing_c+1.0f;
            if(rm_sim_temp<floor_temp && floor_temp<limit) rm_sim_temp=floor_temp;
         }
         current=rm_sim_temp; valid=true;
      }
      rm_sim=sim_room;
      if(!valid) {
         rm_timing=false;
      } else if((float)st.target_temp_room_c-current > cfg.room_tolerance_c+0.0001f) {
         if(!rm_timing) { rm_timing=true; rm_start=now; }
         int64_t timeout=(int64_t)cfg.room_timeout_min*60000;
         if(sim_room && timeout>10000) timeout=10000;
         if(now-rm_start>=timeout) rm_late=true;
      } else {
         rm_timing=false; rm_late=false;
      }
   }
   rm_heat=heat; rm_target=st.target_temp_room_c;
   fmt_temp(a,sizeof(a),(float)st.target_temp_room_c,cfg.temp_fahrenheit);
   snprintf(b,sizeof(b),"%.1f %s",(double)(cfg.temp_fahrenheit?cfg.room_tolerance_c*9.0f/5.0f:cfg.room_tolerance_c),cfg.temp_fahrenheit?"F":"C");
   if(sim_room)
      snprintf(msg,sizeof(msg),"Room not reaching setpoint: more than %s below %s for 10 seconds (simulated)",b,a);
   else
      snprintf(msg,sizeof(msg),"Room not reaching setpoint: more than %s below %s for %u min",b,a,(unsigned)cfg.room_timeout_min);
   set_note(NOTIF_ROOM_NOT_REACHING,rm_late,msg,&cfg,now);
   prev_heat=heat; prev_water=water;
   prev_heat_target=st.target_temp_room_c;
   prev_water_target=st.target_temp_water_c;

   float room=st.current_temp_room_c, water_t=st.current_temp_water_c;
   bool room_v=st.room_temp_valid, water_v=st.water_temp_valid;
   bool risk_heat=heat, risk_water=water;
   if(sim==DEMO_SIM_FREEZE_RISK) {
      room=cfg.freeze_risk_c-1.0f; room_v=true; risk_heat=false;
   } else if(sim==DEMO_SIM_FREEZING) {
      room=cfg.freezing_c-1.0f; room_v=true;
   }

   bool rr=!risk_heat && below(room_v,room,cfg.freeze_risk_c,was_room_risk);
   bool wr=!risk_water && below(water_v,water_t,cfg.freeze_risk_c,was_water_risk);
   was_room_risk=rr; was_water_risk=wr;
   was_freezing=below(room_v,room,cfg.freezing_c,was_freezing);

   fmt_temp(b,sizeof(b),cfg.freeze_risk_c,cfg.temp_fahrenheit);
   snprintf(msg,sizeof(msg),"Freeze risk: %s below %s while heat is off",
            rr&&wr?"room and water":rr?"room":"water",b);
   set_note(NOTIF_FREEZE_RISK,rr||wr,msg,&cfg,now);
   fmt_temp(b,sizeof(b),cfg.freezing_c,cfg.temp_fahrenheit);
   snprintf(msg,sizeof(msg),"Freezing: room below %s",b);
   set_note(NOTIF_FREEZING,was_freezing,msg,&cfg,now);

   if(!demo && !st.heater_update_pending && st.target_temp_room_c>=5 && st.target_temp_room_c<=30) {
      if(remembered_room!=st.target_temp_room_c) {
         remembered_room=st.target_temp_room_c;
         if(cfg.last_room_target_c!=remembered_room) save_room=remembered_room;
      }
   }
 }

 if(!link) rm_timing=false;
 for(int i=0;i<NOTIF_COUNT;i++) {
   note_t *n=&s_notes[i];
   if(n->active) {
      bool disabled=!(cfg.notify_mask&(1U<<i));
      bool expired=i<=NOTIF_LINK_RESTORED && now-n->ms>=120000;
      if(disabled||expired) set_note(i,false,"",&cfg,now);
   }
 }
 xSemaphoreGive(s_mx);
 if(save_room) {
   truma_state_t check;
   truma_lin_get_state(&check);
   if(!check.heater_update_pending && check.target_temp_room_c==save_room)
      app_config_set_last_room_target(save_room);
 }
}

static cJSON *note_json(int unused,const note_t *n) {
 (void)unused;
 cJSON *o=cJSON_CreateObject();
 cJSON_AddNumberToObject(o,"id",n->id);
 cJSON_AddStringToObject(o,"level",n->level);
 cJSON_AddStringToObject(o,"text",n->text);
 cJSON_AddNumberToObject(o,"ms",(double)n->ms);
 cJSON_AddNumberToObject(o,"time",(double)n->time);
 return o;
}

void notifications_add_json(cJSON *o) {
 app_config_t cfg; app_config_get(&cfg);
 truma_state_t st; truma_lin_get_state(&st);
 char text[128],display[12];
 char cls=translate(st.error_code,st.operating_status,cfg.heater_diesel,text,sizeof(text),display,sizeof(display));
 cJSON_AddStringToObject(o,"error_text",cls?text:"");
 cJSON_AddStringToObject(o,"error_class",cls=='W'?"W":cls=='E'?"E":"");
 cJSON_AddNumberToObject(o,"demo_simulation",cfg.demo_mode?truma_lin_demo_simulation():0);
 cJSON_AddNumberToObject(o,"heater_diesel",cfg.heater_diesel?1:0);
 cJSON *active=cJSON_AddArrayToObject(o,"notifications");
 cJSON *hist=cJSON_AddArrayToObject(o,"notification_history");
 if(!s_mx) return;
 xSemaphoreTake(s_mx,portMAX_DELAY);
 cJSON_AddNumberToObject(o,"notification_boot",s_boot);
 for(int i=NOTIF_COUNT-1;i>=0;i--) if(s_notes[i].active) {
   cJSON *n=note_json(i,&s_notes[i]);
   cJSON_AddStringToObject(n,"key",keys[i]);
   cJSON_AddItemToArray(active,n);
 }
 for(unsigned j=0;j<s_hist_count;j++) {
   unsigned k=(s_hist_next+HIST_N-1-j)%HIST_N;
   cJSON *n=note_json(0,&s_hist[k].n);
   cJSON_AddStringToObject(n,"event",s_hist[k].event);
   cJSON_AddItemToArray(hist,n);
 }
 xSemaphoreGive(s_mx);
}

void notifications_config_get_json(cJSON *o) {
 app_config_t cfg; app_config_get(&cfg);
 cJSON_AddNumberToObject(o,"freeze_risk_c",cfg.freeze_risk_c);
 cJSON_AddNumberToObject(o,"freezing_c",cfg.freezing_c);
 cJSON_AddNumberToObject(o,"room_timeout_min",cfg.room_timeout_min);
 cJSON_AddNumberToObject(o,"room_tolerance_c",cfg.room_tolerance_c);
 cJSON_AddStringToObject(o,"heater_type",cfg.heater_diesel?"diesel":"gas");
 cJSON *en=cJSON_AddObjectToObject(o,"notify_enabled");
 cJSON *ls=cJSON_AddArrayToObject(o,"notification_options");
 for(int i=0;i<NOTIF_COUNT;i++) {
   if(i==NOTIF_RESERVED_1) continue;
   cJSON_AddBoolToObject(en,keys[i],(cfg.notify_mask&(1U<<i))!=0);
   cJSON *n=cJSON_CreateObject();
   cJSON_AddStringToObject(n,"key",keys[i]);
   cJSON_AddStringToObject(n,"label",labels[i]);
   cJSON_AddStringToObject(n,"level",level(i));
   cJSON_AddItemToArray(ls,n);
 }
}

const char *notifications_config_validate(const cJSON *root) {
 if(!root) return NULL;
 app_config_t cfg; app_config_get(&cfg);
 const cJSON *r=cJSON_GetObjectItemCaseSensitive(root,"freeze_risk_c");
 const cJSON *f=cJSON_GetObjectItemCaseSensitive(root,"freezing_c");
 const cJSON *h=cJSON_GetObjectItemCaseSensitive(root,"heater_type");
 const cJSON *e=cJSON_GetObjectItemCaseSensitive(root,"notify_enabled");
 float rv=cfg.freeze_risk_c,fv=cfg.freezing_c;
 if(r) {
   if(!cJSON_IsNumber(r)||r->valuedouble < -20||r->valuedouble>20) return "Freeze risk threshold must be between -20 and 20 C";
   rv=(float)r->valuedouble;
 }
 if(f) {
   if(!cJSON_IsNumber(f)||f->valuedouble < -30||f->valuedouble>20) return "Freezing threshold must be between -30 and 20 C";
   fv=(float)f->valuedouble;
 }
 if((r||f)&&fv>rv) return "Freezing threshold must not be higher than freeze risk threshold";
 const cJSON *rt=cJSON_GetObjectItemCaseSensitive(root,"room_timeout_min");
 const cJSON *rd=cJSON_GetObjectItemCaseSensitive(root,"room_tolerance_c");
 if(rt && (!cJSON_IsNumber(rt)||!isfinite(rt->valuedouble)||rt->valuedouble<1||rt->valuedouble>1440||rt->valuedouble!=(double)(int)rt->valuedouble))
   return "Room timeout must be a whole number from 1 to 1440 minutes";
 if(rd && (!cJSON_IsNumber(rd)||!isfinite(rd->valuedouble)||rd->valuedouble<0.1||rd->valuedouble>20))
   return "Room tolerance must be between 0.1 and 20 C";
 if(h && (!cJSON_IsString(h)||(strcmp(h->valuestring,"gas")&&strcmp(h->valuestring,"diesel")))) return "heater_type must be gas or diesel";
 if(e) {
   if(!cJSON_IsObject(e)) return "notify_enabled must be an object";
   const cJSON *v;
   cJSON_ArrayForEach(v,e) {
     bool found=false;
     for(int i=0;i<NOTIF_COUNT;i++) if(i!=NOTIF_RESERVED_1&&v->string&&!strcmp(v->string,keys[i])) found=true;
     if(!found||!cJSON_IsBool(v)) return "Invalid notification option";
   }
 }
 return NULL;
}

void notifications_config_apply(const cJSON *root,void *ptr) {
 app_config_t *cfg=ptr;
 const cJSON *r=cJSON_GetObjectItemCaseSensitive(root,"freeze_risk_c");
 const cJSON *f=cJSON_GetObjectItemCaseSensitive(root,"freezing_c");
 const cJSON *h=cJSON_GetObjectItemCaseSensitive(root,"heater_type");
 const cJSON *e=cJSON_GetObjectItemCaseSensitive(root,"notify_enabled");
 if(cJSON_IsNumber(r)) cfg->freeze_risk_c=(float)r->valuedouble;
 const cJSON *rt=cJSON_GetObjectItemCaseSensitive(root,"room_timeout_min");
 const cJSON *rd=cJSON_GetObjectItemCaseSensitive(root,"room_tolerance_c");
 if(cJSON_IsNumber(rt)) cfg->room_timeout_min=(uint16_t)rt->valuedouble;
 if(cJSON_IsNumber(rd)) cfg->room_tolerance_c=(float)rd->valuedouble;
 if(cJSON_IsNumber(f)) cfg->freezing_c=(float)f->valuedouble;
 if(cJSON_IsString(h)) cfg->heater_diesel=!strcmp(h->valuestring,"diesel");
 if(cJSON_IsObject(e)) for(int i=0;i<NOTIF_COUNT;i++) {
   if(i==NOTIF_RESERVED_1) continue;
   const cJSON *v=cJSON_GetObjectItemCaseSensitive(e,keys[i]);
   if(cJSON_IsBool(v)) {
     if(cJSON_IsTrue(v)) cfg->notify_mask|=(1U<<i);
     else cfg->notify_mask&=~(1U<<i);
   }
 }
}

static void task(void *arg) {
 (void)arg;
 for(;;) { update(); vTaskDelay(pdMS_TO_TICKS(300)); }
}
void notifications_init(void) {
 if(!s_mx) s_mx=xSemaphoreCreateMutex();
 s_boot=esp_random();
}
void notifications_start(void) {
 notifications_init();
 xTaskCreate(task,"notifications",6144,NULL,3,NULL);
}
