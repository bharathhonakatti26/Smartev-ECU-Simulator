#include "ev.h"
#include <stdio.h>
#include <string.h>

const char *state_to_str(VehicleState s) {
    switch (s) {
        case STATE_CRUISE:  return "CRUISE";
        case STATE_SLOW:    return "SLOW";
        case STATE_BRAKE:   return "BRAKE";
        case STATE_STOPPED: return "STOPPED";
        default:            return "UNKNOWN";
    }
}

void warnings_to_str(uint32_t w, char *buf, size_t n) {
    buf[0] = '\0';
    if (w == WARN_NONE) {
        snprintf(buf, n, "NONE");
        return;
    }
    struct { uint32_t bit; const char *name; } map[] = {
        { WARN_OVERSPEED,    "OVERSPD" },
        { WARN_LOW_BATTERY,  "LOW_BAT" },
        { WARN_OBSTACLE,     "OBST"    },
        { WARN_V2V_BRAKE,    "V2V_BRK" },
        { WARN_COOLANT_HIGH, "COOL_HI" },
        { WARN_BATTERY_HOT,  "BAT_HOT" },
        { WARN_CAN_UNKNOWN,  "CAN_UNK" },
        { WARN_CAN_BAD_LEN,  "CAN_LEN" },
        { WARN_CAN_FLOOD,    "FLOOD"   },
        { WARN_CAN_BAD_CSUM, "BAD_CS"  },
        { WARN_CAN_REPLAY,      "REPLAY"   },
        { WARN_HAZARD_MODE,     "HAZARD"   },
        { WARN_SENSOR_MISMATCH, "SENS_MIS" },
        { WARN_CAN_RANGE,       "RANGE"    },
        { WARN_DIAG_SPOOF,      "DIAG_SPF" },
        { WARN_V2V_FLOOD,       "V2V_FLD"  },
        { WARN_RAIN_MODE,       "RAIN"     },
        { WARN_TPMS_LOW,        "TPMS_LO"  },
        { WARN_PEDESTRIAN,      "PEDESTRN" },
        { WARN_DROWSY,          "DROWSY"   },
        { WARN_STEEP_GRADE,     "GRADE"    },
    };
    size_t len = 0;
    for (size_t i = 0; i < sizeof(map)/sizeof(map[0]); i++) {
        if (w & map[i].bit) {
            len += (size_t)snprintf(buf + len, (len < n) ? n - len : 0,
                                    "%s%s", (len > 0) ? "," : "", map[i].name);
        }
    }
}

void bb_record(Vehicle *v) {
    BlackboxEntry *e = &v->bb[v->bb_head];
    e->tick      = v->tick;
    e->speed_kmh = v->speed_kmh;
    e->pwm_duty  = v->pwm_duty;
    e->soc_pct   = v->soc_pct;
    e->ttc_s     = v->ttc_s;
    e->coolant_c = v->coolant_c;
    e->battery_c = v->battery_c;
    e->warnings  = v->warnings;
    e->state     = v->state;
    v->bb_head = (v->bb_head + 1) % BLACKBOX_CAP;
    if (v->bb_count < BLACKBOX_CAP) v->bb_count++;
}

void bb_dump_csv(const Vehicle *v, const char *reason) {
    FILE *fp = fopen("blackbox.csv", "a");
    if (!fp) return;
    fprintf(fp, "# EVENT t=%d reason=%s\n", v->tick, reason);
    fprintf(fp, "tick,speed_kmh,pwm_pct,soc_pct,ttc_s,coolant_c,battery_c,state,warnings\n");
    int start = (v->bb_count == BLACKBOX_CAP) ? v->bb_head : 0;
    for (int i = 0; i < v->bb_count; i++) {
        int idx = (start + i) % BLACKBOX_CAP;
        const BlackboxEntry *e = &v->bb[idx];
        char wbuf[256];
        warnings_to_str(e->warnings, wbuf, sizeof(wbuf));
        fprintf(fp, "%d,%.1f,%.1f,%.2f,%.2f,%.1f,%.1f,%s,\"%s\"\n",
                e->tick, e->speed_kmh, e->pwm_duty, e->soc_pct,
                e->ttc_s, e->coolant_c, e->battery_c,
                state_to_str(e->state), wbuf);
    }
    fclose(fp);
}

static void print_bar(double pct, int width) {
    int filled = (int)((pct / 100.0) * width + 0.5);
    if (filled < 0) filled = 0;
    if (filled > width) filled = width;
    putchar('[');
    for (int i = 0; i < width; i++) {
        putchar((i < filled) ? '#' : '-');
    }
    putchar(']');
}

void render_dashboard(const Vehicle *v, bool live_ansi) {
    char wbuf[256];
    warnings_to_str(v->warnings, wbuf, sizeof(wbuf));

    const char *media_str = (!v->music_playing) ? "OFF" : (v->music_muted ? "MUTED" : "PLAYING");
    const char *state_str = state_to_str(v->state);

    if (live_ansi) {
        const char *color = (v->state == STATE_CRUISE) ? "\033[32m" :
                            (v->state == STATE_SLOW)   ? "\033[33m" : "\033[31m";
        const char *obst_str = v->obstacle_active ? "DETECTED" : "CLEAR";
        double speed_pct = (v->speed_kmh / 120.0) * 100.0;

        printf("\033[1;36m+======================== SmartEV Cockpit & IDS [t=%02ds / %ds] ========================+\033[0m\n", v->tick, TOTAL_TICKS);
        printf("| State  : %s%-7s\033[0m  Hazards: %-3s  Media: %-7s  Nav: (%d,%d) Replans: %-2d         |\n",
               color, state_str, v->hazard_lights ? "ON" : "OFF", media_str,
               v->pos.r, v->pos.c, v->replan_count);
        printf("| Speed  : ");
        print_bar(speed_pct, 10);
        printf(" %5.1f / %4.0f km/h   PWM: ", v->speed_kmh, v->target_kmh);
        print_bar(v->pwm_duty, 10);
        printf(" %5.1f%%              |\n", v->pwm_duty);
        printf("| Battery: ");
        print_bar(v->soc_pct, 10);
        printf(" %5.2f%% (+%.2f%% regen)  Cool: %5.1fC (Fan:%-3s) BattT: %4.1fC   |\n",
               v->soc_pct, v->total_regen_pct, v->coolant_c, v->fan_on ? "ON" : "OFF", v->battery_c);
        printf("| Sensors: Obstacle=%-8s  Fused=%5.1f m  TTC=%5.1f s  Ped=%-3s  Steer=%+5.1f deg  |\n",
               obst_str, v->fused_dist_m, v->ttc_s, v->pedestrian_active ? "YES" : "NO", v->steer_deg);
        printf("| Env/DMS: Wx=%-5s(%3u%%) Grade=%+5.1f%%  TPMS=[%u,%u,%u,%u]PSI  Drowsy=%-3s       |\n",
               (v->weather_mode == 1U) ? "RAIN" : (v->weather_mode == 2U) ? "FOG" : "CLEAR",
               (unsigned)v->weather_intensity, v->grade_pct,
               (unsigned)v->tpms_psi[0], (unsigned)v->tpms_psi[1],
               (unsigned)v->tpms_psi[2], (unsigned)v->tpms_psi[3],
               v->driver_drowsy ? "YES" : "NO");
        printf("| IDS Sec: Valid=%-3u | Blk: UNK=%u LEN=%u FLD=%u CS=%u RPL=%u RNG=%u DIAG=%u | V2V_FLD=%u |\n",
               v->rx_valid_frames, v->blocked_unknown, v->blocked_bad_len, v->blocked_flood,
               v->blocked_bad_csum, v->blocked_replay, v->blocked_range, v->blocked_diag_spoof,
               v->v2v_flood_dropped);
        char dtc_buf[24] = "NONE";
        if (v->dtc_head) {
            size_t dl = 0;
            dtc_buf[0] = '\0';
            for (const DtcNode *dc = v->dtc_head; dc; dc = dc->next) {
                dl += (size_t)snprintf(dtc_buf + dl, (dl < sizeof(dtc_buf)) ? sizeof(dtc_buf) - dl : 0,
                                       "%s%s", (dl > 0) ? "," : "", dc->code);
            }
        }
        printf("| Alerts : %-74s |\n", wbuf);
        printf("| OBD-II : PID 0x0D=%5.1f km/h  0x05=%5.1f C  0x5B=%5.2f%%  DTC=%-22s |\n",
               v->speed_kmh, v->coolant_c, v->soc_pct, dtc_buf);
        printf("+-------------------------------------------------------------------------------------+\n");
    } else {
        printf("[DASH t=%02d] Speed=%.1f km/h | PWM=%.1f%% | SoC=%.2f%% | State=%s | Media=%s | Warn=%s\n",
               v->tick, v->speed_kmh, v->pwm_duty, v->soc_pct, state_str, media_str, wbuf);
    }
}

typedef struct {
    int32_t      tick;
    VehicleState state;
    double       speed_kmh;
    double       target_kmh;
    double       pwm_duty;
    double       soc_pct;
    double       total_regen_pct;
    double       coolant_c;
    double       battery_c;
    bool         fan_on;
    bool         hazard_lights;
    bool         music_playing;
    bool         music_muted;
    bool         obstacle_active;
    double       lidar_dist_m;
    double       camera_dist_m;
    double       fused_dist_m;
    double       ttc_s;
    int          pos_r;
    int          pos_c;
    int          replan_count;
    bool         road_4_7_closed;
    bool         has_p0a7e;
    uint32_t     warnings;
    uint32_t     rx_valid_frames;
    uint32_t     blocked_unknown;
    uint32_t     blocked_bad_len;
    uint32_t     blocked_flood;
    uint32_t     blocked_bad_csum;
    uint32_t     blocked_replay;
    uint32_t     blocked_range;
    uint32_t     blocked_diag_spoof;
    uint32_t     v2v_packets_accepted;
    uint32_t     v2v_packets_dropped;
    uint32_t     v2v_flood_dropped;
    uint8_t      weather_mode;
    uint8_t      weather_intensity;
    uint8_t      tpms_min_psi;
    bool         tpms_low;
    double       grade_pct;
    bool         pedestrian_active;
    bool         driver_drowsy;
    double       steer_deg;
    bool         has_c0750;
} TelemetrySnapshot;

static TelemetrySnapshot g_telem[TOTAL_TICKS + 1];
static int g_telem_count = 0;

void telemetry_init(void) {
    g_telem_count = 0;
}

void telemetry_record(const Vehicle *v) {
    if (g_telem_count > TOTAL_TICKS) return;
    TelemetrySnapshot *s = &g_telem[g_telem_count++];
    s->tick = v->tick;
    s->state = v->state;
    s->speed_kmh = v->speed_kmh;
    s->target_kmh = v->target_kmh;
    s->pwm_duty = v->pwm_duty;
    s->soc_pct = v->soc_pct;
    s->total_regen_pct = v->total_regen_pct;
    s->coolant_c = v->coolant_c;
    s->battery_c = v->battery_c;
    s->fan_on = v->fan_on;
    s->hazard_lights = v->hazard_lights;
    s->music_playing = v->music_playing;
    s->music_muted = v->music_muted;
    s->obstacle_active = v->obstacle_active;
    s->lidar_dist_m = v->lidar_dist_m;
    s->camera_dist_m = v->camera_dist_m;
    s->fused_dist_m = v->fused_dist_m;
    s->ttc_s = v->ttc_s;
    s->pos_r = v->pos.r;
    s->pos_c = v->pos.c;
    s->replan_count = v->replan_count;
    s->road_4_7_closed = (v->grid[4][7] != 0);
    s->has_p0a7e = diag_has_dtc(v, "P0A7E");
    s->warnings = v->warnings;
    s->rx_valid_frames = v->rx_valid_frames;
    s->blocked_unknown = v->blocked_unknown;
    s->blocked_bad_len = v->blocked_bad_len;
    s->blocked_flood = v->blocked_flood;
    s->blocked_bad_csum = v->blocked_bad_csum;
    s->blocked_replay = v->blocked_replay;
    s->blocked_range = v->blocked_range;
    s->blocked_diag_spoof = v->blocked_diag_spoof;
    s->v2v_packets_accepted = v->v2v_packets_accepted;
    s->v2v_packets_dropped = v->v2v_packets_dropped;
    s->v2v_flood_dropped = v->v2v_flood_dropped;
    s->weather_mode = v->weather_mode;
    s->weather_intensity = v->weather_intensity;
    uint8_t min_psi = v->tpms_psi[0];
    for (int i = 1; i < 4; i++) {
        if (v->tpms_psi[i] < min_psi) min_psi = v->tpms_psi[i];
    }
    s->tpms_min_psi = min_psi;
    s->tpms_low = v->tpms_low;
    s->grade_pct = v->grade_pct;
    s->pedestrian_active = v->pedestrian_active;
    s->driver_drowsy = v->driver_drowsy;
    s->steer_deg = v->steer_deg;
    s->has_c0750 = diag_has_dtc(v, "C0750");
}

void telemetry_write_js(const char *path) {
    FILE *fp = fopen(path, "w");
    if (!fp) return;
    fprintf(fp, "window.SMARTEV_DATA = [\n");
    for (int i = 0; i < g_telem_count; i++) {
        const TelemetrySnapshot *s = &g_telem[i];
        char wbuf[256];
        warnings_to_str(s->warnings, wbuf, sizeof(wbuf));
        fprintf(fp,
            "  {t:%d,state:\"%s\",spd:%.1f,tgt:%.1f,pwm:%.1f,soc:%.2f,regen:%.3f,"
            "cool:%.1f,batt:%.1f,fan:%s,haz:%s,mus:%s,mute:%s,obst:%s,"
            "lidar:%.1f,cam:%.1f,fused:%.2f,ttc:%.2f,r:%d,c:%d,repl:%d,closed47:%s,dtc:%s,"
            "warn:\"%s\",valid:%u,unk:%u,len:%u,fld:%u,cs:%u,rpl:%u,rng:%u,diag:%u,"
            "v2va:%u,v2vd:%u,v2vf:%u,wmode:%u,wint:%u,tpms:%u,tpmsLow:%s,grade:%.1f,"
            "ped:%s,drowsy:%s,steer:%.1f,dtcC:%s}%s\n",
            s->tick, state_to_str(s->state), s->speed_kmh, s->target_kmh, s->pwm_duty,
            s->soc_pct, s->total_regen_pct, s->coolant_c, s->battery_c,
            s->fan_on ? "true" : "false", s->hazard_lights ? "true" : "false",
            s->music_playing ? "true" : "false", s->music_muted ? "true" : "false",
            s->obstacle_active ? "true" : "false",
            s->lidar_dist_m, s->camera_dist_m, s->fused_dist_m, s->ttc_s,
            s->pos_r, s->pos_c, s->replan_count,
            s->road_4_7_closed ? "true" : "false", s->has_p0a7e ? "true" : "false",
            wbuf, s->rx_valid_frames, s->blocked_unknown, s->blocked_bad_len,
            s->blocked_flood, s->blocked_bad_csum, s->blocked_replay,
            s->blocked_range, s->blocked_diag_spoof,
            s->v2v_packets_accepted, s->v2v_packets_dropped, s->v2v_flood_dropped,
            (unsigned)s->weather_mode, (unsigned)s->weather_intensity,
            (unsigned)s->tpms_min_psi, s->tpms_low ? "true" : "false",
            s->grade_pct, s->pedestrian_active ? "true" : "false",
            s->driver_drowsy ? "true" : "false", s->steer_deg,
            s->has_c0750 ? "true" : "false",
            (i + 1 < g_telem_count) ? "," : "");
    }
    fprintf(fp, "];\n");
    fclose(fp);
}

int scenario_load(const char *path, ScenarioEvent *events, int max_events) {
    FILE *fp = fopen(path, "r");
    if (!fp) return 0;
    char line[160];
    int count = 0;
    while (fgets(line, sizeof(line), fp) && count < max_events) {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
        ScenarioEvent e;
        memset(&e, 0, sizeof(e));
        int parsed = sscanf(line, "%d,%23[^,],%lf,%lf,%31[^\r\n]",
                            &e.tick, e.type, &e.val1, &e.val2, e.text);
        if (parsed >= 2) {
            events[count++] = e;
        }
    }
    fclose(fp);
    return count;
}
