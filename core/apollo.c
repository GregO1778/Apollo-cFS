#include "apollo.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static double clamp(double x, double lo, double hi) { return fmin(hi, fmax(lo, x)); }
static void event(ApolloState *s, const char *text) { snprintf(s->event, sizeof(s->event), "%s", text); }
#include "mission_dynamics.h"
int agc_decode(uint16_t w) { w &= 0x7fff; return w & 0x4000 ? -(int)((~w) & 0x3fff) : (int)w; }
int agc_encode(int v, uint16_t *w) {
    if (!w || v < -16383 || v > 16383) return 0;
    *w = v < 0 ? (uint16_t)((~(-v)) & 0x7fff) : (uint16_t)v; return 1;
}
uint16_t agc_add(uint16_t a, uint16_t b) {
    uint32_t v = (a & 0x7fff) + (b & 0x7fff);
    return (uint16_t)(((v & 0x7fff) + (v >> 15)) & 0x7fff); /* Preserve negative zero. */
}
uint32_t lvdc_vote(uint32_t a, uint32_t b, uint32_t c, uint16_t *fault) {
    uint32_t v = (a & b) | (a & c) | (b & c);
    if (fault) *fault = (uint16_t)((a != v) | ((b != v) << 1) | ((c != v) << 2));
    return v;
}
int ags_parse(const char *address, const char *value, uint16_t *addr, double *fraction) {
    unsigned int a = 0, v = 0; int i;
    if (!address || !value || !addr || !fraction || strlen(address) != 3 || strlen(value) != 6 ||
        (value[0] != '+' && value[0] != '-')) return 0;
    for (i = 0; i < 3; ++i) { if (address[i] < '0' || address[i] > '7') return 0; a = a * 8 + address[i] - '0'; }
    for (i = 1; i < 6; ++i) { if (value[i] < '0' || value[i] > '7') return 0; v = v * 8 + value[i] - '0'; }
    *addr = (uint16_t)a; *fraction = (value[0] == '-' ? -1.0 : 1.0) * v / 32768.0; return 1;
}
uint32_t ags_encode(double x) { return (uint32_t)(int32_t)llround(clamp(x, -1, 131071.0 / 131072) * 131072) & 0x3ffff; }
double ags_decode(uint32_t w) { w &= 0x3ffff; return ((w & 0x20000) ? (int32_t)w - 262144 : (int32_t)w) / 131072.0; }
uint16_t apollo_crc(const unsigned char *p, size_t n) {
    uint16_t crc = 0xffff; size_t i; int b;
    for (i = 0; i < n; ++i) { crc ^= (uint16_t)p[i] << 8; for (b = 0; b < 8; ++b) crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0)); }
    return crc;
}
int dsky_format(double v, char out[8]) {
    if (!isfinite(v) || fabs(v) > 99999.49) { memcpy(out, " ------", 8); return 0; }
    snprintf(out, 8, "%c%05u", signbit(v) ? '-' : '+', (unsigned)floor(fabs(v) + 0.5)); return 1;
}
void apollo_init(ApolloState *s) {
    memset(s, 0, sizeof(*s)); s->pos[0] = -600; s->pos[2] = 2400;
    s->vel[0] = 15; s->vel[2] = -35;
    memcpy(s->nav_pos, s->pos, sizeof(s->pos)); memcpy(s->nav_vel, s->vel, sizeof(s->vel));
    s->mass = 15000; s->dry_mass = 6800; s->fuel = 8200; s->authority = 1;
    s->noun = 68; s->tmr[0] = s->tmr[1] = s->tmr[2] = 0xa55a;
    s->voted = 0xa55a; event(s, "Ready. Start P63 descent or select an LVDC handoff demonstration.");
    dsky_format(s->pos[2], s->registers[0]); dsky_format(s->vel[2] * 10, s->registers[1]); dsky_format(0, s->registers[2]);
}
size_t apollo_size(void) { return sizeof(ApolloState); }
int apollo_valid(const ApolloState *s) {
    int i; size_t offset;
    if (!s) return 0;
    if(s->demo.scenario) {
        const MissionDemo *d=&s->demo;
        for(offset=0;offset<offsetof(ApolloState,ticks);offset+=sizeof(double)) {
            double value;memcpy(&value,(const unsigned char *)s+offset,sizeof(value));
            if(!isfinite(value)||fabs(value)>1e12)return 0;
        }
        if(!memchr(s->event,0,sizeof(s->event)))return 0;
        for(i=0;s->event[i];++i)if(s->event[i]<' ' || s->event[i]=='"' || s->event[i]=='\\')return 0;
        for(i=0;i<3;i++)if(!memchr(s->registers[i],0,sizeof(s->registers[i])))return 0;
        for(offset=0;offset<offsetof(MissionDemo,scenario);offset+=sizeof(double)) {
            double value;memcpy(&value,(const unsigned char *)d+offset,sizeof(value));
            if(!isfinite(value)||fabs(value)>1e15)return 0;
        }
        return d->scenario>=1 && d->scenario<=7 && d->stage>=0 && d->stage<=2 &&
            d->fuel>=0 && d->fuel<=3000000 && d->dry>0 && d->dry<4000000 &&
            d->radius>1000000 && d->mu>1e12 && d->isp>=1 && d->isp<=1000 &&
            d->thrust>=0 && d->thrust<=50000000 && d->thrust_scale>=0 && d->thrust_scale<=1 &&
            d->elapsed>=0 && d->elapsed<=2401 && d->chute>=0 && d->chute<=2 &&
            (d->autopilot==0 || d->autopilot==1) && (d->done==0 || d->done==1) &&
            (d->failed==0 || d->failed==1) && (d->cutoff==0 || d->cutoff==1) &&
            (d->chute_failed==0 || d->chute_failed==1);
    }
    /* All numeric fields before ticks are doubles; memcpy avoids aliasing assumptions. */
    for (offset=0;offset<offsetof(ApolloState,ticks);offset+=sizeof(double)) {
        double value;memcpy(&value,(const unsigned char *)s+offset,sizeof(value));
        if(!isfinite(value) || fabs(value)>1e12)return 0;
    }
    if (!s || !isfinite(s->t) || s->t < 0 || s->t > 1e7 || !isfinite(s->mass) || s->mass < 1 || s->mass > 20000 ||
        !isfinite(s->fuel) || s->fuel < 0 || s->fuel > 10000 || !isfinite(s->throttle) || s->throttle < 0 || s->throttle > 100 ||
        s->authority < 0 || s->authority > 2 || s->entry_mode < 0 || s->entry_mode > 3 ||
        s->entry_digits < 0 || s->entry_digits > 2 || s->ags_mode < 0 || s->ags_mode > 2 ||
        !(s->program == 0 || s->program == 11 || s->program == 63 || s->program == 64 || s->program == 65)) return 0;
    for (i=0;i<3;++i) if (!isfinite(s->pos[i]) || !isfinite(s->vel[i]) || !isfinite(s->nav_pos[i]) ||
        !isfinite(s->nav_vel[i]) || !isfinite(s->target[i]) || fabs(s->pos[i]) > 1e8 || fabs(s->vel[i]) > 1e5) return 0;
    if (!memchr(s->event,0,sizeof(s->event)))return 0;
    for(i=0;s->event[i];++i)if(s->event[i]<' ' || s->event[i]=='"' || s->event[i]=='\\')return 0;
    for(i=0;i<3;++i)if(!memchr(s->registers[i],0,sizeof(s->registers[i])))return 0;
    return 1;
}
int apollo_pulses(ApolloState *s, uint32_t seq, const int p[3], double dt) {
    int i; uint32_t delta = seq - s->accepted_sequence;
    if (delta == 0 || delta > 0x7fffffff || !isfinite(dt) || dt <= 0 || dt > .1) return 0;
    for (i=0;i<3;++i) if (p[i] < -16383 || p[i] > 16383) return 0;
    for (i=0;i<3;++i) {
        double dv = p[i] * APOLLO_PIPA_SCALE - (i == 2 ? APOLLO_G * dt : 0);
        s->nav_pos[i] += (s->nav_vel[i] + .5 * dv) * dt; s->nav_vel[i] += dv;
    }
    s->accepted_sequence = seq; return 1;
}
double ags_guidance(int active, double h, double v, double mass) {
    (void)v; (void)mass;
    /* Deliberate vertical escape demonstration, not orbit/rendezvous guidance. */
    return active && h < 50000 ? 100 : 0;
}
static void guidance(ApolloState *s) {
    double h, desired_v, az, ax, ay, norm, tgo;
    s->gnc_ticks++;
    if (s->authority != 1 || !s->engine || s->contact) return;
    h = fmax(0, s->nav_pos[2] - s->target[2]);
    if (s->program == 63 && h < 500) { s->program = 64; event(s, "P64 approach. Landing-site redesignation enabled."); }
    if (s->program == 64 && h < 30) { s->program = 65; event(s, "P65 terminal descent. Target vertical speed -1 m/s."); }
    desired_v = s->program == 65 ? -1 : -fmin(35, sqrt(1 + .8 * h));
    az = APOLLO_G + clamp((desired_v - s->nav_vel[2]) * .6, -.6, 1.0);
    /* Cubic boundary-value acceleration (zero target velocity); bounded horizontal control. */
    tgo = fmax(12, h / fmax(1, -desired_v));
    ax = clamp(6 * (s->target[0]-s->nav_pos[0])/(tgo*tgo)-4*s->nav_vel[0]/tgo, -.35, .35);
    ay = clamp(6 * (s->target[1]-s->nav_pos[1])/(tgo*tgo)-4*s->nav_vel[1]/tgo, -.35, .35);
    norm = sqrt(ax*ax + ay*ay + az*az);
    s->throttle = clamp(norm*s->mass/44000*100, 10, 100);
    s->accel[0] = ax/norm; s->accel[1] = ay/norm; s->accel[2] = az/norm;
    s->pitch = atan2(ax, az)*57.295779513; s->roll = atan2(ay, az)*57.295779513;
    s->gimbal_pitch = clamp((s->pitch-s->attitude[0])*.12, -6, 6);
    s->gimbal_roll = clamp((s->roll-s->attitude[1])*.12, -6, 6);
}
static void actuators(ApolloState *s) {
    int i; const uint16_t positive[3] = {0x0101,0x0202,0x0404}, negative[3] = {0x1010,0x2020,0x4040};
    const double demands[3] = {s->pitch,s->roll,0}; s->jets = 0;
    for (i=0;i<3;++i) {
        double line = s->attitude[i]-demands[i]+2*s->rate[i];
        uint16_t mask = line > .3 ? negative[i] : (line < -.3 ? positive[i] : 0);
        /* A failed pair can use the opposite quad's equivalent demonstration pair. */
        if (mask && (mask & s->jet_inhibit)) mask = (uint16_t)((mask << 1) | (mask >> 15));
        s->jets |= mask & (uint16_t)~s->jet_inhibit;
        s->rate[i] += (line > .3 ? -.4 : line < -.3 ? .4 : 0)*APOLLO_DT;
        s->attitude[i] += s->rate[i]*APOLLO_DT;
    }
    s->actual_jets = s->jets | s->jet_stuck;
    if (s->jet_stuck) s->rate[2] += .4*APOLLO_DT;
}
void apollo_tick(ApolloState *s) {
    int i, p[3]; double thrust, dv, max_thrust;
    uint16_t fault;
    if(s->demo.scenario){demo_tick(s);return;}
    s->ticks++; s->t = s->ticks * APOLLO_DT;
    s->voted = lvdc_vote(s->tmr[0],s->tmr[1],s->tmr[2],&fault); s->tmr_fault = fault;
    if (s->ticks % 5 == 0) {
        s->ags_ticks++;
        if (!s->external_ags) { s->ags_throttle = ags_guidance(s->ags_mode==1,s->pos[2],s->vel[2],s->mass); s->ags_valid = 1; s->ags_age = 0; }
        else s->ags_age++;
        if (s->ags_mode == 1 && s->pos[2] >= 50000) { s->ags_mode = 2; s->engine = 0; event(s,"AGS escape altitude reached. Engine cutoff; orbit not established."); }
    }
    if (s->ticks % 10 == 0) guidance(s);
    if (s->authority == 2) { s->throttle = s->ags_valid && s->ags_age < 10 ? s->ags_throttle : 0; s->accel[0]=s->accel[1]=0; s->accel[2]=1; }
    if (!s->engine || s->contact || s->fuel <= 0) s->throttle = 0;
    max_thrust = s->authority == 2 ? 15500 : 44000;
    thrust = s->throttle * .01 * max_thrust;
    if (s->fuel > 0) { double used = fmin(s->fuel, thrust/(311*9.80665)*APOLLO_DT); s->fuel -= used; s->mass -= used; }
    if (s->engine && !s->contact) {
        for (i=0;i<3;++i) {
            double a = thrust/s->mass*s->accel[i];
            dv = (a-(i==2 ? APOLLO_G : 0))*APOLLO_DT;
            s->pos[i] += (s->vel[i]+.5*dv)*APOLLO_DT; s->vel[i] += dv;
            s->pulse_residual[i] += a*APOLLO_DT;
        }
        actuators(s);
        if (s->pos[2] <= s->target[2]) {
            s->touchdown_v=s->vel[2]; s->touchdown_horizontal=hypot(s->vel[0],s->vel[1]);
            s->contact=1; s->crashed = fabs(s->vel[2])>2 || s->touchdown_horizontal>2;
            s->pos[2]=s->target[2]; memset(s->vel,0,sizeof(s->vel)); s->throttle=0; s->engine=0;
            event(s,s->crashed ? "Hard landing. Contact detected and engine shut down." : "Touchdown. Contact detected and engine shut down.");
        }
    }
    if (s->ticks % 2 == 0) {
        s->imu_ticks++; s->imu_sequence++;
        for (i=0;i<3;++i) { p[i]=(int)llround(s->pulse_residual[i]/APOLLO_PIPA_SCALE); s->pulse_residual[i]-=p[i]*APOLLO_PIPA_SCALE; }
        if (!s->imu_fault && s->engine && !s->contact) apollo_pulses(s,s->imu_sequence,p,.02);
        if (s->contact) { memcpy(s->nav_pos,s->pos,sizeof(s->pos)); memset(s->nav_vel,0,sizeof(s->nav_vel)); }
    }
    s->alarm = s->imu_fault ? 1201 : s->radar_fault ? 1202 : 0;
    if (s->radar_fault) s->dropped += 25; /* Bounded injected load, never a real busy loop. */
    if (s->ticks % 20 == 0) {
        s->display_ticks++;
        if (!dsky_format(s->nav_pos[2],s->registers[0]) || !dsky_format(s->nav_vel[2]*10,s->registers[1]) || !dsky_format(s->throttle*10,s->registers[2])) s->op_error=1;
    }
}
int apollo_command(ApolloState *s, const char *name, double a, double b) {
    if (!isfinite(a) || !isfinite(b)) return 0;
    if(!strcmp(name,"descent")){apollo_init(s);return 1;}
    if(!strcmp(name,"mission")) {
        if(a<1 || a>7 || a!=floor(a))return 0;
        demo_init(s,(int)a);return 1;
    }
    if(s->demo.scenario && !strcmp(name,"reset")){demo_init(s,s->demo.scenario);return 1;}
    if(s->demo.scenario && !strcmp(name,"demo_fault")) {
        if(a!=floor(a)||a<0||a>3)return 0;
        if(a==0){if(b<0||b>1)return 0;s->demo.thrust_scale=b;}
        else {if(b!=0 && b!=1)return 0;
            if(a==1)s->demo.autopilot=(int)b;
            if(a==2)s->demo.cutoff=(int)b;
            if(a==3){if(s->demo.chute)return 0;s->demo.chute_failed=(int)b;}
        }
        event(s,"Demonstration control changed. Observe the computed trajectory.");return 1;
    }
    if(s->demo.scenario)return 0;
    if (!strcmp(name,"reset")) { apollo_init(s); return 1; }
    if (!strcmp(name,"program")) {
        int n;
        if (a < 0 || a > 65) return 0;
        n=(int)a;
        if (a!=n || (n!=0 && n!=63 && n!=64 && n!=65) || s->authority!=1 || s->contact || s->handoff) return 0;
        if ((n==64 && s->pos[2]>600) || (n==65 && s->pos[2]>50)) return 0;
        s->program=n; s->engine=n!=0; if (!s->engine) s->throttle=0;
        event(s,n ? "Guidance program selected. Descent engine enabled." : "P00 idle. Scenario held.");
        if(n) guidance(s);
        return 1;
    }
    if (!strcmp(name,"abort")) {
        if (s->authority==2 || s->contact || s->handoff) return 0;
        s->authority=2; s->ags_mode=1; s->engine=1; s->program=0;
        s->mass=4700; s->dry_mass=2400; s->fuel=2300;
        s->ags_throttle=100; s->ags_valid=!s->external_ags;
        event(s,"ABORT STAGE. AGS owns thrust; descent stage separated."); return 1;
    }
    if (!strcmp(name,"target")) {
        if (s->program!=64 || s->authority!=1 || fabs(a)>150 || fabs(b)>150) return 0;
        s->target[0]+=a; s->target[1]+=b; event(s,"P64 landing target redesignated."); return 1;
    }
    if (!strcmp(name,"radar") || !strcmp(name,"imu")) {
        if(a!=0 && a!=1) return 0;
        if (!strcmp(name,"radar")) s->radar_fault=(int)a;
        else { s->imu_fault=(int)a; if (!a) { memcpy(s->nav_pos,s->pos,sizeof(s->pos)); memcpy(s->nav_vel,s->vel,sizeof(s->vel)); } }
        event(s,a ? "Demonstration fault injected." : "Fault cleared; IMU clear re-aligns to simulator truth."); return 1;
    }
    if (!strcmp(name,"jet")) {
        if(a<0 || a>15 || a!=(int)a || b<0 || b>2 || b!=(int)b) return 0;
        s->jet_inhibit &= (uint16_t)~(1u<<(int)a); s->jet_stuck &= (uint16_t)~(1u<<(int)a);
        if(b) s->jet_inhibit |= (uint16_t)(1u<<(int)a);
        if(b==2) s->jet_stuck |= (uint16_t)(1u<<(int)a);
        event(s,"Jet fault state changed. Stuck-open jets remain physically active."); return 1;
    }
    if (!strcmp(name,"tmr")) {
        uint16_t fault;
        if(a<0 || a>2 || a!=(int)a || b<0 || b>4294967295.0 || b!=floor(b)) return 0;
        s->tmr[(int)a]=(uint32_t)b;
        s->voted=lvdc_vote(s->tmr[0],s->tmr[1],s->tmr[2],&fault);s->tmr_fault=fault;
        event(s,"LVDC channel word updated."); return 1;
    }
    if (!strcmp(name,"handoff")) {
        if (s->engine || s->contact || s->authority==2 || s->handoff) return 0;
        s->orbit_pos[0]=6571000; s->orbit_vel[1]=7788; s->handoff=1; s->program=11;
        event(s,"LVDC ECI state accepted by AGC. Orbit monitor; reset for lunar descent."); return 1;
    }
    return 0;
}
int apollo_key(ApolloState *s, const char *key) {
    int n;
    if (!strcmp(key,"CLR") || !strcmp(key,"RSET")) { s->entry_mode=0;s->entry_digits=0;s->entry_value=0;s->op_error=0;return 1; }
    if (!strcmp(key,"VERB") || !strcmp(key,"NOUN")) { s->entry_mode=!strcmp(key,"VERB")?1:2;s->entry_digits=0;s->entry_value=0;return 1; }
    if(strlen(key)==1 && key[0]>='0' && key[0]<='9' && s->entry_mode && s->entry_digits<2) {
        s->entry_value=s->entry_value*10+key[0]-'0'; s->entry_digits++;
        if(s->entry_digits==2) { if(s->entry_mode==1)s->verb=s->entry_value; else if(s->entry_mode==2)s->noun=s->entry_value; }
        return 1;
    }
    if (!strcmp(key,"ENTER")) {
        if(s->entry_digits!=2) goto error;
        if(s->entry_mode==3) { n=s->entry_value;s->entry_mode=0; if(apollo_command(s,"program",n,0)) return 1; goto error; }
        if(s->verb==37 && s->entry_mode==1) { s->entry_mode=3;s->entry_digits=0;s->entry_value=0;event(s,"V37: enter two program digits, then ENTER.");return 1; }
        if(s->verb==37 && s->entry_mode==2) { s->entry_mode=0; if(apollo_command(s,"program",s->noun,0)) return 1; goto error; }
        if(s->verb==16 && s->noun==68) { s->entry_mode=0; event(s,"V16 N68 monitor: altitude, vertical speed x10, throttle x10."); return 1; }
    }
error: s->op_error=1; event(s,"OPR ERR: invalid or incomplete DSKY command. CLR to clear."); return 0;
}
int apollo_deda(ApolloState *s,const char *a,const char *v) {
    uint16_t address; double f;
    if(!ags_parse(a,v,&address,&f)) return 0;
    s->deda_address=address; s->deda_value=ags_decode(ags_encode(f));event(s,"DEDA fraction stored in demonstration register.");return 1;
}
const char *apollo_json(const ApolloState *s) {
    static char out[6144];
    snprintf(out,sizeof(out),
      "{\"time\":%.3f,\"program\":%d,\"authority\":%d,\"position\":[%.6f,%.6f,%.6f],\"velocity\":[%.6f,%.6f,%.6f],"
      "\"nav_position\":[%.6f,%.6f,%.6f],\"nav_velocity\":[%.6f,%.6f,%.6f],\"target\":[%.3f,%.3f,%.3f],"
      "\"mass\":%.3f,\"fuel\":%.3f,\"throttle\":%.3f,\"pitch\":%.3f,\"roll\":%.3f,\"gimbal\":[%.3f,%.3f],"
      "\"jets\":%u,\"actual_jets\":%u,\"inhibit\":%u,\"stuck\":%u,\"alarm\":%u,\"contact\":%d,\"crashed\":%d,"
      "\"engine\":%d,\"ags_mode\":%d,\"touchdown_v\":%.6f,\"touchdown_horizontal\":%.6f,\"dropped\":%u,"
      "\"tmr\":[%u,%u,%u],\"voted\":%u,\"tmr_fault\":%d,\"verb\":%d,\"noun\":%d,\"entry_mode\":%d,\"entry_value\":%d,\"entry_digits\":%d,\"op_error\":%d,"
      "\"registers\":[\"%s\",\"%s\",\"%s\"],\"deda_address\":%u,\"deda_value\":%.8f,\"radar_fault\":%d,\"imu_fault\":%d,"
      "\"counts\":[%u,%u,%u,%u],\"handoff\":%d,\"orbit_position\":[%.3f,%.3f,%.3f],\"orbit_velocity\":[%.3f,%.3f,%.3f],\"restarts\":%d,\"event\":\"%s\"}",
      s->t,s->program,s->authority,s->pos[0],s->pos[1],s->pos[2],s->vel[0],s->vel[1],s->vel[2],
      s->nav_pos[0],s->nav_pos[1],s->nav_pos[2],s->nav_vel[0],s->nav_vel[1],s->nav_vel[2],s->target[0],s->target[1],s->target[2],
      s->mass,s->fuel,s->throttle,s->pitch,s->roll,s->gimbal_pitch,s->gimbal_roll,s->jets,s->actual_jets,s->jet_inhibit,s->jet_stuck,s->alarm,
      s->contact,s->crashed,s->engine,s->ags_mode,s->touchdown_v,s->touchdown_horizontal,s->dropped,s->tmr[0],s->tmr[1],s->tmr[2],s->voted,s->tmr_fault,
      s->verb,s->noun,s->entry_mode,s->entry_value,s->entry_digits,s->op_error,s->registers[0],s->registers[1],s->registers[2],s->deda_address,s->deda_value,
      s->radar_fault,s->imu_fault,s->imu_ticks,s->gnc_ticks,s->ags_ticks,s->display_ticks,s->handoff,s->orbit_pos[0],s->orbit_pos[1],s->orbit_pos[2],
      s->orbit_vel[0],s->orbit_vel[1],s->orbit_vel[2],s->restarts,s->event);
    { const MissionDemo *d=&s->demo;size_t n=strlen(out);
      snprintf(out+n-1,sizeof(out)-n+1,",\"demo\":{\"scenario\":%d,\"stage\":%d,\"done\":%d,\"failed\":%d,\"autopilot\":%d,\"cutoff\":%d,\"thrust_scale\":%.6f,\"chute_failed\":%d,\"chute\":%d,\"position\":[%.9f,%.9f],\"velocity\":[%.9f,%.9f],\"altitude\":%.9f,\"speed\":%.9f,\"range\":%.9f,\"closing\":%.9f,\"q\":%.9f,\"load\":%.9f,\"energy\":%.9f,\"pericenter\":%.9f,\"apocenter\":%.9f,\"burned\":%.9f,\"jettisoned\":%.9f,\"contact_speed\":%.9f,\"peak_load\":%.9f,\"events\":%d}}",d->scenario,d->stage,d->done,d->failed,d->autopilot,d->cutoff,d->thrust_scale,d->chute_failed,d->chute,d->r[0],d->r[1],d->v[0],d->v[1],d->altitude,d->speed,d->range,d->closing,d->q,d->load,d->energy,d->pericenter,d->apocenter,d->burned,d->jettisoned,d->contact_speed,d->peak_load,d->events);
    }
    return out;
}
