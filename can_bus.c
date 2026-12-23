#include "ev.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>

uint8_t can_compute_checksum(const CanFrame *f) {
    uint8_t cs = 0;
    cs ^= (uint8_t)((f->id >> 8) & 0xFFU);
    cs ^= (uint8_t)(f->id & 0xFFU);
    cs ^= f->len;
    for (uint8_t i = 0; i < f->len && i < MAX_CAN_DATA; i++) {
        cs ^= f->data[i];
    }
    return cs;
}

void can_send_frame(int fd, uint16_t id, uint8_t len, const uint8_t *data, bool corrupt_csum) {
    CanFrame f;
    memset(&f, 0, sizeof(f));
    f.id = id;
    f.len = len;
    if (data && len > 0) {
        uint8_t copy_len = (len > MAX_CAN_DATA) ? MAX_CAN_DATA : len;
        memcpy(f.data, data, copy_len);
    }
    f.checksum = can_compute_checksum(&f);
    if (corrupt_csum) {
        f.checksum ^= 0xFFU;
    }
    ssize_t n = write(fd, &f, sizeof(f));
    (void)n;
}

void can_reset_flood_counters(Vehicle *v) {
    for (int i = 0; i < MAX_FLOOD_TRACK; i++) {
        v->flood_table[i].count = 0;
        if (v->flood_table[i].quarantine_ticks > 0) {
            v->flood_table[i].quarantine_ticks--;
        }
    }
}

static bool check_flood(Vehicle *v, uint16_t id) {
    int slot = -1;
    for (int i = 0; i < MAX_FLOOD_TRACK; i++) {
        if (v->flood_table[i].id == id && v->flood_table[i].id != 0) {
            slot = i;
            break;
        }
        if (slot == -1 && v->flood_table[i].id == 0) {
            slot = i;
        }
    }
    if (slot == -1) return false;

    v->flood_table[slot].id = id;
    if (v->flood_table[slot].quarantine_ticks > 0) {
        v->warnings |= WARN_CAN_FLOOD;
        v->blocked_flood++;
        return true;
    }

    v->flood_table[slot].count++;
    if (v->flood_table[slot].count > 5) {
        v->warnings |= WARN_CAN_FLOOD;
        v->blocked_flood++;
        if (v->flood_table[slot].count == 6) {
            printf("[SEC  t=%02d] FLOOD detected on CAN ID 0x%03X (>5 frames/tick) -> quarantining\n",
                   v->tick, id);
            v->flood_table[slot].quarantine_ticks = 2;
            bb_dump_csv(v, "CAN_FLOOD");
        }
        return true;
    }
    return false;
}

/* CAN Frame Handlers */
static void handle_speed_req(Vehicle *v, const CanFrame *f) {
    uint16_t req = (uint16_t)((f->data[0] << 8) | f->data[1]);
    if (req > 220U) {
        v->warnings |= WARN_CAN_RANGE;
        v->blocked_range++;
        printf("[SEC  t=%02d] RANGE attack blocked on 0x100 (speed=%u km/h > 220)\n", v->tick, req);
        return;
    }
    v->driver_req_kmh = (double)req;
    if (v->tick == 0) {
        printf("[INFO t=%02d] Driver requested %.0f km/h\n", v->tick, v->driver_req_kmh);
    } else {
        printf("[INFO t=%02d] Driver speed request updated to %.0f km/h\n", v->tick, v->driver_req_kmh);
    }
}

static void handle_speed_sens(Vehicle *v, const CanFrame *f) {
    /* Optional rolling counter check (data[2]) to detect replay attacks */
    uint8_t seq = f->data[2];
    if (seq != 0 && v->has_speed_seq && seq == v->last_speed_seq) {
        v->warnings |= WARN_CAN_REPLAY;
        v->blocked_replay++;
        printf("[SEC  t=%02d] REPLAY attack blocked on 0x110 (repeated seq=%u)\n", v->tick, seq);
        return;
    }
    if (seq != 0) {
        v->last_speed_seq = seq;
        v->has_speed_seq = true;
    }
    (void)f;
}

static void handle_lidar(Vehicle *v, const CanFrame *f) {
    uint16_t dist_dm = (uint16_t)((f->data[0] << 8) | f->data[1]);
    uint16_t close_dm = (uint16_t)((f->data[2] << 8) | f->data[3]);
    if (dist_dm == 0xFFFFU) {
        v->obstacle_active = false;
        v->pedestrian_active = false;
        v->lidar_dist_m = 999.0;
        v->closing_mps = 0.0;
        v->warnings &= ~(WARN_OBSTACLE | WARN_PEDESTRIAN | WARN_SENSOR_MISMATCH);
    } else {
        v->obstacle_active = true;
        v->lidar_dist_m = dist_dm / 10.0;
        v->closing_mps = close_dm / 10.0;
    }
}

static void handle_camera(Vehicle *v, const CanFrame *f) {
    uint16_t dist_dm = (uint16_t)((f->data[0] << 8) | f->data[1]);
    if (dist_dm == 0xFFFFU) {
        v->camera_dist_m = 999.0;
    } else {
        v->camera_dist_m = dist_dm / 10.0;
    }
}

static void handle_coolant(Vehicle *v, const CanFrame *f) {
    int16_t temp_c = (int16_t)((f->data[0] << 8) | f->data[1]);
    if (temp_c < -40 || temp_c > 160) {
        v->warnings |= WARN_CAN_RANGE;
        v->blocked_range++;
        printf("[SEC  t=%02d] RANGE attack blocked on 0x140 (coolant=%d C)\n", v->tick, temp_c);
        return;
    }
    v->coolant_c = (double)temp_c;
}

static void handle_battery_temp(Vehicle *v, const CanFrame *f) {
    int16_t temp_c = (int16_t)((f->data[0] << 8) | f->data[1]);
    if (temp_c < -40 || temp_c > 120) {
        v->warnings |= WARN_CAN_RANGE;
        v->blocked_range++;
        printf("[SEC  t=%02d] RANGE attack blocked on 0x150 (battery=%d C)\n", v->tick, temp_c);
        return;
    }
    v->battery_c = (double)temp_c;
}

static void handle_road_close(Vehicle *v, const CanFrame *f) {
    int r = (int)f->data[0];
    int c = (int)f->data[1];
    printf("[NAV  t=%02d] Frame 0x160: Road closed at (%d, %d) -> replanning A*\n", v->tick, r, c);
    nav_close_cell(v, r, c);
}

static void handle_media(Vehicle *v, const CanFrame *f) {
    v->music_playing = (f->data[0] != 0);
    if (v->music_playing) {
        printf("[INFO t=%02d] Media playback STARTED\n", v->tick);
    }
}

static void handle_obd_req(Vehicle *v, const CanFrame *f) {
    uint8_t pid = f->data[0];
    diag_obd_read(v, pid);
}

static void handle_obd_clear(Vehicle *v, const CanFrame *f) {
    if (f->data[0] != 1U || v->speed_kmh > 0.1) {
        v->warnings |= WARN_DIAG_SPOOF;
        v->blocked_diag_spoof++;
        printf("[SEC  t=%02d] DIAG SPOOF blocked on 0x7E0 (subfn=0x%02X, speed=%.1f km/h)\n",
               v->tick, f->data[0], v->speed_kmh);
        return;
    }
    if (diag_clear_dtcs(v)) {
        printf("[DIAG t=%02d] OBD-II DTC clear ACCEPTED (battery %.1f C <= 60 C)\n", v->tick, v->battery_c);
    } else {
        printf("[DIAG t=%02d] OBD-II DTC clear REJECTED (battery %.1f C > 60 C)\n", v->tick, v->battery_c);
    }
}

static void handle_weather(Vehicle *v, const CanFrame *f) {
    uint8_t mode = f->data[0];
    uint8_t intensity = f->data[1];
    if (mode > 2U || intensity > 100U) {
        v->warnings |= WARN_CAN_RANGE;
        v->blocked_range++;
        printf("[SEC  t=%02d] RANGE attack blocked on 0x180 (mode=%u, intensity=%u)\n",
               v->tick, mode, intensity);
        return;
    }
    v->weather_mode = mode;
    v->weather_intensity = intensity;
    if (mode != 0U) {
        v->warnings |= WARN_RAIN_MODE;
        printf("[ENV  t=%02d] Weather changed to %s (%u%%) -> safe cap 50 km/h\n",
               v->tick, (mode == 1U) ? "RAIN" : "FOG", intensity);
    } else {
        v->warnings &= ~WARN_RAIN_MODE;
        printf("[ENV  t=%02d] Weather CLEARED\n", v->tick);
    }
}

static void handle_tpms(Vehicle *v, const CanFrame *f) {
    uint8_t tire = f->data[0];
    uint8_t psi = f->data[1];
    if (tire >= 4U || psi > 60U) {
        v->warnings |= WARN_CAN_RANGE;
        v->blocked_range++;
        printf("[SEC  t=%02d] RANGE attack blocked on 0x190 (tire=%u, psi=%u)\n",
               v->tick, tire, psi);
        return;
    }
    v->tpms_psi[tire] = psi;
    bool any_low = false;
    for (int i = 0; i < 4; i++) {
        if (v->tpms_psi[i] < 28U) any_low = true;
    }
    v->tpms_low = any_low;
    if (any_low) {
        v->warnings |= WARN_TPMS_LOW;
        if (!diag_has_dtc(v, "C0750")) {
            diag_add_dtc(v, "C0750");
        }
        printf("[TPMS t=%02d] LOW tire pressure on wheel #%u (%u PSI < 28) -> cap 50 km/h\n",
               v->tick, tire, psi);
    } else {
        v->warnings &= ~WARN_TPMS_LOW;
        printf("[TPMS t=%02d] All tire pressures nominal (wheel #%u = %u PSI)\n",
               v->tick, tire, psi);
    }
}

static void handle_grade(Vehicle *v, const CanFrame *f) {
    int16_t gx10 = (int16_t)((f->data[0] << 8) | f->data[1]);
    if (gx10 < -250 || gx10 > 250) {
        v->warnings |= WARN_CAN_RANGE;
        v->blocked_range++;
        printf("[SEC  t=%02d] RANGE attack blocked on 0x1A0 (grade=%d)\n", v->tick, gx10);
        return;
    }
    v->grade_pct = gx10 / 10.0;
    if (v->grade_pct > 2.0 || v->grade_pct < -2.0) {
        v->warnings |= WARN_STEEP_GRADE;
        printf("[ENV  t=%02d] Road grade %.1f%% (%s)\n",
               v->tick, v->grade_pct, (v->grade_pct > 0.0) ? "UPHILL" : "DOWNHILL REGEN");
    } else {
        v->warnings &= ~WARN_STEEP_GRADE;
        printf("[ENV  t=%02d] Road grade returned to FLAT (%.1f%%)\n", v->tick, v->grade_pct);
    }
}

static void handle_driver_mon(Vehicle *v, const CanFrame *f) {
    v->driver_drowsy = (f->data[0] != 0U);
    if (v->driver_drowsy) {
        v->warnings |= WARN_DROWSY;
        printf("[DMS  t=%02d] Driver DROWSY detected -> hazard + safe cap 30 km/h\n", v->tick);
    } else {
        v->warnings &= ~WARN_DROWSY;
        printf("[DMS  t=%02d] Driver alert restored\n", v->tick);
    }
}

static void handle_pedestrian(Vehicle *v, const CanFrame *f) {
    uint16_t dist_dm = (uint16_t)((f->data[0] << 8) | f->data[1]);
    uint16_t close_dm = (uint16_t)((f->data[2] << 8) | f->data[3]);
    if (dist_dm == 0xFFFFU) {
        v->pedestrian_active = false;
        v->obstacle_active = false;
        v->lidar_dist_m = 999.0;
        v->camera_dist_m = 999.0;
        v->closing_mps = 0.0;
        v->warnings &= ~(WARN_PEDESTRIAN | WARN_OBSTACLE);
        printf("[ADAS t=%02d] Pedestrian crossing CLEARED\n", v->tick);
    } else {
        v->pedestrian_active = true;
        v->obstacle_active = true;
        v->lidar_dist_m = dist_dm / 10.0;
        v->camera_dist_m = (dist_dm / 10.0) + 0.2;
        v->closing_mps = close_dm / 10.0;
        v->warnings |= WARN_PEDESTRIAN;
        printf("[ADAS t=%02d] PEDESTRIAN detected at %.1f m (closing %.1f m/s)!\n",
               v->tick, v->lidar_dist_m, v->closing_mps);
    }
}

static void handle_steer_cmd(Vehicle *v, const CanFrame *f) {
    int16_t deg_x10 = (int16_t)((f->data[0] << 8) | f->data[1]);
    if (deg_x10 < -450 || deg_x10 > 450) {
        v->warnings |= WARN_CAN_RANGE;
        v->blocked_range++;
        printf("[SEC  t=%02d] STEER SPOOF blocked on 0x1D0 (angle=%.1f deg > +-45)\n",
               v->tick, deg_x10 / 10.0);
        return;
    }
    v->steer_deg = deg_x10 / 10.0;
}

static void handle_tick_end(Vehicle *v, const CanFrame *f) {
    (void)f;
    v->tick_synced = true;
}

/* Function-Pointer Dispatch Table */
static const CanDispatchEntry CAN_DISPATCH[] = {
    { CAN_ID_SPEED_REQ,  2, handle_speed_req    },
    { CAN_ID_SPEED_SENS, 3, handle_speed_sens   },
    { CAN_ID_LIDAR,      4, handle_lidar        },
    { CAN_ID_CAMERA,     2, handle_camera       },
    { CAN_ID_COOLANT,    2, handle_coolant      },
    { CAN_ID_BATTERY_T,  2, handle_battery_temp },
    { CAN_ID_ROAD_CLOSE, 2, handle_road_close   },
    { CAN_ID_MEDIA,      1, handle_media        },
    { CAN_ID_WEATHER,    2, handle_weather      },
    { CAN_ID_TPMS,       2, handle_tpms         },
    { CAN_ID_GRADE,      2, handle_grade        },
    { CAN_ID_DRIVER_MON, 1, handle_driver_mon   },
    { CAN_ID_PEDESTRIAN, 4, handle_pedestrian   },
    { CAN_ID_STEER_CMD,  2, handle_steer_cmd    },
    { CAN_ID_OBD_REQ,    1, handle_obd_req      },
    { CAN_ID_OBD_CLEAR,  1, handle_obd_clear    },
    { CAN_ID_TICK_END,   2, handle_tick_end     },
};

bool can_validate_and_dispatch(Vehicle *v, const CanFrame *f) {
    /* 1. Check flood first */
    if (check_flood(v, f->id)) {
        return false;
    }

    /* 2. Check checksum */
    uint8_t expected_cs = can_compute_checksum(f);
    if (f->checksum != expected_cs) {
        v->warnings |= WARN_CAN_BAD_CSUM;
        v->blocked_bad_csum++;
        printf("[SEC  t=%02d] BAD CHECKSUM rejected on ID 0x%03X (got 0x%02X, exp 0x%02X)\n",
               v->tick, f->id, f->checksum, expected_cs);
        return false;
    }

    /* 3. Lookup ID in function-pointer table */
    size_t n = sizeof(CAN_DISPATCH) / sizeof(CAN_DISPATCH[0]);
    for (size_t i = 0; i < n; i++) {
        if (CAN_DISPATCH[i].id == f->id) {
            /* 4. Check expected length */
            if (f->len != CAN_DISPATCH[i].expected_len || f->len > MAX_CAN_DATA) {
                v->warnings |= WARN_CAN_BAD_LEN;
                v->blocked_bad_len++;
                printf("[SEC  t=%02d] BAD LENGTH rejected on ID 0x%03X (got %u, exp %u)\n",
                       v->tick, f->id, f->len, CAN_DISPATCH[i].expected_len);
                return false;
            }
            uint32_t blk_before = v->blocked_replay + v->blocked_range + v->blocked_diag_spoof;
            CAN_DISPATCH[i].handler(v, f);
            uint32_t blk_after = v->blocked_replay + v->blocked_range + v->blocked_diag_spoof;
            if (f->id != CAN_ID_TICK_END && blk_after == blk_before) {
                v->rx_valid_frames++;
            }
            return true;
        }
    }

    /* 5. Unknown ID */
    v->warnings |= WARN_CAN_UNKNOWN;
    v->blocked_unknown++;
    printf("[SEC  t=%02d] UNKNOWN CAN ID rejected: 0x%03X\n", v->tick, f->id);
    return false;
}
