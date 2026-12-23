#include "ev.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

void control_init(Vehicle *v, double initial_soc) {
    memset(v, 0, sizeof(*v));
    v->state = STATE_STOPPED;
    v->driver_req_kmh = 0.0;
    v->target_kmh = 0.0;
    v->speed_kmh = 0.0;
    v->pwm_duty = 0.0;

    v->pid.kp = 1.8;
    v->pid.ki = 0.15;
    v->pid.kd = 0.4;

    v->soc_pct = (initial_soc < 0.0) ? 0.0 : (initial_soc > 100.0 ? 100.0 : initial_soc);
    v->capacity_ah = 50.0;
    v->draw_amps = 100.0;

    v->lidar_dist_m = 999.0;
    v->camera_dist_m = 999.0;
    v->fused_dist_m = 999.0;
    v->ttc_s = 999.0;

    v->coolant_c = 70.0;
    v->battery_c = 35.0;

    v->weather_mode = 0U;
    v->weather_intensity = 0U;
    for (int i = 0; i < 4; i++) v->tpms_psi[i] = 34U;
    v->tpms_low = false;
    v->grade_pct = 0.0;
    v->pedestrian_active = false;
    v->driver_drowsy = false;
    v->steer_deg = 0.0;

    nav_init(v);
}

void control_update_sensors_and_fusion(Vehicle *v) {
    if (!v->obstacle_active) {
        v->fused_dist_m = 999.0;
        v->ttc_s = 999.0;
        v->warnings &= ~(WARN_OBSTACLE | WARN_SENSOR_MISMATCH);
        return;
    }
    /* Inverse-variance sensor fusion: LiDAR var=0.04, Camera var=0.16 */
    const double var_lidar = 0.04;
    const double var_cam   = 0.16;
    const double w_lidar   = 1.0 / var_lidar;
    const double w_cam     = 1.0 / var_cam;

    /* ISO 26262 3-sigma sensor disagreement gate */
    const double diff = fabs(v->lidar_dist_m - v->camera_dist_m);
    const double gate = 3.0 * sqrt(var_lidar + var_cam);
    if (diff > gate) {
        if ((v->warnings & WARN_SENSOR_MISMATCH) == 0U) {
            printf("[WARN t=%02d] Sensor disagreement: LiDAR=%.2f m vs Camera=%.2f m (diff=%.2f m > 3-sigma=%.2f m)\n",
                   v->tick, v->lidar_dist_m, v->camera_dist_m, diff, gate);
        }
        v->warnings |= WARN_SENSOR_MISMATCH;
        v->fused_dist_m = fmin(v->lidar_dist_m, v->camera_dist_m);
    } else {
        v->warnings &= ~WARN_SENSOR_MISMATCH;
        v->fused_dist_m = (w_lidar * v->lidar_dist_m + w_cam * v->camera_dist_m) / (w_lidar + w_cam);
    }

    if (v->closing_mps > 0.01) {
        v->ttc_s = v->fused_dist_m / v->closing_mps;
    } else {
        v->ttc_s = 999.0;
    }

    if (v->ttc_s < 2.0) {
        v->warnings |= WARN_OBSTACLE;
    } else {
        v->warnings &= ~WARN_OBSTACLE;
    }
}

void control_update_state_machine(Vehicle *v) {
    VehicleState prev = v->state;
    v->music_muted = false;
    v->hazard_lights = false;

    /* Priority order:
       1. Battery fault (>60 C or active P0A7E)
       2. Obstacle / Pedestrian (TTC < 2.0 s)
       3. V2V warning (BRAKE packet active)
       4. Low battery (<20% SoC -> cap 30 km/h)
       5. Extended safety derates (Drowsy 30, TPMS 50, Rain/Fog 50)
       6. Driver request
    */
    if (v->battery_c > 60.0 || diag_has_dtc(v, "P0A7E")) {
        v->state = STATE_STOPPED;
        v->target_kmh = 0.0;
        v->hazard_lights = true;
        v->warnings |= WARN_HAZARD_MODE;
    } else if (v->obstacle_active && v->ttc_s < 2.0) {
        v->state = STATE_BRAKE;
        v->target_kmh = 0.0;
        v->music_muted = true;
        v->hazard_lights = true;
    } else if (v->v2v_brake_ticks_left > 0) {
        v->state = STATE_SLOW;
        v->target_kmh = 20.0;
        v->warnings |= WARN_V2V_BRAKE;
        v->v2v_brake_ticks_left--;
    } else {
        v->warnings &= ~WARN_V2V_BRAKE;
        v->warnings &= ~WARN_HAZARD_MODE;
        if (v->soc_pct < 20.0) {
            v->warnings |= WARN_LOW_BATTERY;
            v->state = STATE_SLOW;
            v->target_kmh = (v->driver_req_kmh > 30.0) ? 30.0 : v->driver_req_kmh;
        } else {
            v->warnings &= ~WARN_LOW_BATTERY;
            if (v->driver_drowsy) {
                v->state = STATE_SLOW;
                v->target_kmh = (v->driver_req_kmh > 30.0) ? 30.0 : v->driver_req_kmh;
                v->hazard_lights = true;
                v->warnings |= WARN_HAZARD_MODE;
            } else if (v->tpms_low || v->weather_mode != 0U) {
                v->state = STATE_SLOW;
                v->target_kmh = (v->driver_req_kmh > 50.0) ? 50.0 : v->driver_req_kmh;
            } else if (v->driver_req_kmh > 0.0) {
                v->state = STATE_CRUISE;
                v->target_kmh = v->driver_req_kmh;
            } else {
                v->state = STATE_STOPPED;
                v->target_kmh = 0.0;
            }
        }
    }

    if (prev != v->state && (v->state == STATE_BRAKE || v->state == STATE_STOPPED)) {
        bb_dump_csv(v, state_to_str(v->state));
    }
}

void control_update_pid_and_speed(Vehicle *v) {
    double prev_speed = v->speed_kmh;
    double err = v->target_kmh - v->speed_kmh;
    double raw_pwm = 0.0;

    /* Anti-windup & bumpless transfer: reset PID state when braking or stopped */
    if (v->state == STATE_STOPPED || v->state == STATE_BRAKE) {
        v->pid.integral = 0.0;
        v->pid.prev_error = 0.0;
        raw_pwm = 0.0;
    } else {
        v->pid.integral += err;
        if (v->pid.integral > 50.0) v->pid.integral = 50.0;
        if (v->pid.integral < -50.0) v->pid.integral = -50.0;

        double deriv = err - v->pid.prev_error;
        v->pid.prev_error = err;

        raw_pwm = v->pid.kp * err + v->pid.ki * v->pid.integral + v->pid.kd * deriv;
        if (raw_pwm < 0.0) raw_pwm = 0.0;
        if (raw_pwm > 100.0) raw_pwm = 100.0;
    }
    v->pwm_duty = raw_pwm;

    /* Simple first-order vehicle longitudinal dynamics */
    if (v->state == STATE_BRAKE) {
        v->speed_kmh -= 25.0;
        if (v->speed_kmh < 0.0) v->speed_kmh = 0.0;
    } else if (v->state == STATE_STOPPED) {
        v->speed_kmh -= 30.0;
        if (v->speed_kmh < 0.0) v->speed_kmh = 0.0;
    } else {
        double max_accel = (v->pwm_duty / 100.0) * 18.0;
        if (v->speed_kmh < v->target_kmh) {
            v->speed_kmh += max_accel;
            if (v->speed_kmh > v->target_kmh) v->speed_kmh = v->target_kmh;
        } else if (v->speed_kmh > v->target_kmh) {
            v->speed_kmh -= 12.0;
            if (v->speed_kmh < v->target_kmh) v->speed_kmh = v->target_kmh;
        }
    }

    /* Regenerative braking: +0.02% SoC per km/h lost */
    if (v->speed_kmh < prev_speed) {
        double lost = prev_speed - v->speed_kmh;
        double regen = lost * 0.02;
        v->soc_pct += regen;
        v->total_regen_pct += regen;
        if (v->soc_pct > 100.0) v->soc_pct = 100.0;
    }

    /* Overspeed warning > 80 km/h */
    if (v->speed_kmh > 80.0) {
        v->warnings |= WARN_OVERSPEED;
    } else {
        v->warnings &= ~WARN_OVERSPEED;
    }
}

void control_update_battery(Vehicle *v) {
    /* Coulomb counting: 50 Ah capacity, 100 A while driving, each tick = 10 s */
    if (v->speed_kmh > 0.1 && (v->state == STATE_CRUISE || v->state == STATE_SLOW)) {
        double eff_amps = v->draw_amps;
        if (v->grade_pct > 2.0) {
            eff_amps *= (1.0 + v->grade_pct * 0.08);
        } else if (v->grade_pct < -2.0) {
            /* Downhill grade regen recovery */
            double grade_regen = fabs(v->grade_pct) * 0.03;
            v->soc_pct += grade_regen;
            v->total_regen_pct += grade_regen;
            eff_amps *= 0.25;
        }
        double ah_used = eff_amps * (10.0 / 3600.0);
        double pct_used = (ah_used / v->capacity_ah) * 100.0;
        v->soc_pct -= pct_used;
        if (v->soc_pct < 0.0) v->soc_pct = 0.0;
        if (v->soc_pct > 100.0) v->soc_pct = 100.0;
    }
    if (v->soc_pct < 20.0) {
        v->warnings |= WARN_LOW_BATTERY;
    }
}
