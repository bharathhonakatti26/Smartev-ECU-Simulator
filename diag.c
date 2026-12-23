#include "ev.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void diag_add_dtc(Vehicle *v, const char *code) {
    if (diag_has_dtc(v, code)) return;
    DtcNode *node = (DtcNode *)malloc(sizeof(DtcNode));
    if (!node) return;
    strncpy(node->code, code, sizeof(node->code) - 1);
    node->code[sizeof(node->code) - 1] = '\0';
    node->tick_set = v->tick;
    node->next = v->dtc_head;
    v->dtc_head = node;
    printf("[DIAG t=%02d] DTC STORED: %s\n", v->tick, node->code);
}

bool diag_has_dtc(const Vehicle *v, const char *code) {
    const DtcNode *cur = v->dtc_head;
    while (cur) {
        if (strcmp(cur->code, code) == 0) return true;
        cur = cur->next;
    }
    return false;
}

bool diag_clear_dtcs(Vehicle *v) {
    if (v->battery_c > 60.0) {
        return false;
    }
    diag_free_dtcs(v);
    v->warnings &= ~WARN_BATTERY_HOT;
    if (!v->tpms_low) {
        v->warnings &= ~WARN_TPMS_LOW;
    }
    return true;
}

void diag_free_dtcs(Vehicle *v) {
    DtcNode *cur = v->dtc_head;
    while (cur) {
        DtcNode *next = cur->next;
        free(cur);
        cur = next;
    }
    v->dtc_head = NULL;
}

void diag_update_thermal(Vehicle *v) {
    /* Coolant fan hysteresis: ON at >= 90 C, OFF at <= 80 C */
    if (!v->fan_on && v->coolant_c >= 90.0) {
        v->fan_on = true;
        v->warnings |= WARN_COOLANT_HIGH;
        printf("[THERM t=%02d] Coolant %.1f C >= 90 C -> Cooling fan ON\n", v->tick, v->coolant_c);
    } else if (v->fan_on && v->coolant_c <= 80.0) {
        v->fan_on = false;
        v->warnings &= ~WARN_COOLANT_HIGH;
        printf("[THERM t=%02d] Coolant %.1f C <= 80 C -> Cooling fan OFF\n", v->tick, v->coolant_c);
    }

    /* Battery overheat: > 60 C -> stop car + P0A7E */
    if (v->battery_c > 60.0) {
        v->warnings |= WARN_BATTERY_HOT;
        if (!diag_has_dtc(v, "P0A7E")) {
            diag_add_dtc(v, "P0A7E");
        }
    }
}

void diag_obd_read(const Vehicle *v, uint8_t pid) {
    switch (pid) {
        case 0x0D:
            printf("[OBD  t=%02d] PID 0x0D (Speed):   %.1f km/h\n", v->tick, v->speed_kmh);
            break;
        case 0x05:
            printf("[OBD  t=%02d] PID 0x05 (Coolant): %.1f C\n", v->tick, v->coolant_c);
            break;
        case 0x5B:
            printf("[OBD  t=%02d] PID 0x5B (SoC):     %.2f %%\n", v->tick, v->soc_pct);
            break;
        case 0x01: {
            printf("[OBD  t=%02d] DTC List:", v->tick);
            if (!v->dtc_head) {
                printf(" NONE\n");
            } else {
                const DtcNode *cur = v->dtc_head;
                while (cur) {
                    printf(" %s", cur->code);
                    cur = cur->next;
                }
                printf("\n");
            }
            break;
        }
        default:
            printf("[OBD  t=%02d] Unsupported PID 0x%02X\n", v->tick, pid);
            break;
    }
}
