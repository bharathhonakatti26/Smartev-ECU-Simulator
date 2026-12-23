#ifndef EV_H
#define EV_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Simulation parameters */
#define TOTAL_TICKS        140
#define GRID_SIZE          8
#define MAX_CAN_DATA       8
#define MAX_EVENTS         256
#define MAX_FLOOD_TRACK    16
#define BLACKBOX_CAP       15
#define V2V_PORT           5555

/* Base GPS coordinates (Bengaluru / PESU area per spec) */
#define BASE_LAT           12.9340
#define BASE_LON           77.5340
#define GPS_STEP           0.0005

/* CAN Frame IDs */
#define CAN_ID_SPEED_REQ   0x100
#define CAN_ID_SPEED_SENS  0x110
#define CAN_ID_LIDAR       0x120
#define CAN_ID_CAMERA      0x130
#define CAN_ID_COOLANT     0x140
#define CAN_ID_BATTERY_T   0x150
#define CAN_ID_ROAD_CLOSE  0x160
#define CAN_ID_MEDIA       0x170
#define CAN_ID_OBD_REQ     0x7DF
#define CAN_ID_OBD_CLEAR   0x7E0
#define CAN_ID_ROGUE       0x666
#define CAN_ID_TICK_END    0x7FF
#define CAN_ID_WEATHER     0x180
#define CAN_ID_TPMS        0x190
#define CAN_ID_GRADE       0x1A0
#define CAN_ID_DRIVER_MON  0x1B0
#define CAN_ID_PEDESTRIAN  0x1C0
#define CAN_ID_STEER_CMD   0x1D0

/* Warning Bit Flags (uint32_t) */
#define WARN_NONE          (0U)
#define WARN_OVERSPEED     (1U << 0)
#define WARN_LOW_BATTERY   (1U << 1)
#define WARN_OBSTACLE      (1U << 2)
#define WARN_V2V_BRAKE     (1U << 3)
#define WARN_COOLANT_HIGH  (1U << 4)
#define WARN_BATTERY_HOT   (1U << 5)
#define WARN_CAN_UNKNOWN   (1U << 6)
#define WARN_CAN_BAD_LEN   (1U << 7)
#define WARN_CAN_FLOOD     (1U << 8)
#define WARN_CAN_BAD_CSUM  (1U << 9)
#define WARN_CAN_REPLAY    (1U << 10)
#define WARN_HAZARD_MODE   (1U << 11)
#define WARN_SENSOR_MISMATCH (1U << 12)
#define WARN_CAN_RANGE       (1U << 13)
#define WARN_DIAG_SPOOF      (1U << 14)
#define WARN_V2V_FLOOD       (1U << 15)
#define WARN_RAIN_MODE       (1U << 16)
#define WARN_TPMS_LOW        (1U << 17)
#define WARN_PEDESTRIAN      (1U << 18)
#define WARN_DROWSY          (1U << 19)
#define WARN_STEEP_GRADE     (1U << 20)

/* Vehicle States */
typedef enum {
    STATE_CRUISE = 0,
    STATE_SLOW,
    STATE_BRAKE,
    STATE_STOPPED
} VehicleState;

/* CAN-style Frame with fixed-width types */
typedef struct {
    uint16_t id;
    uint8_t  len;
    uint8_t  data[MAX_CAN_DATA];
    uint8_t  checksum;
} CanFrame;

/* Diagnostic Trouble Code (Linked List Node) */
typedef struct DtcNode {
    char            code[8];
    int32_t         tick_set;
    struct DtcNode *next;
} DtcNode;

/* A* Grid Coordinate */
typedef struct {
    int r;
    int c;
} Point;

/* Flood Tracking Entry */
typedef struct {
    uint16_t id;
    uint8_t  count;
    uint8_t  quarantine_ticks;
} FloodEntry;

/* Black-box Ring Buffer Snapshot */
typedef struct {
    int32_t      tick;
    double       speed_kmh;
    double       pwm_duty;
    double       soc_pct;
    double       ttc_s;
    double       coolant_c;
    double       battery_c;
    uint32_t     warnings;
    VehicleState state;
} BlackboxEntry;

/* PID Controller State */
typedef struct {
    double kp;
    double ki;
    double kd;
    double integral;
    double prev_error;
} PidController;

/* Main Vehicle State */
typedef struct {
    int32_t      tick;
    VehicleState state;

    /* Speed & Actuation */
    double       driver_req_kmh;
    double       target_kmh;
    double       speed_kmh;
    double       pwm_duty;
    PidController pid;

    /* Battery & Regen */
    double       soc_pct;          /* 0..100 */
    double       capacity_ah;      /* 50.0 Ah */
    double       draw_amps;        /* 100.0 A while driving */
    double       total_regen_pct;

    /* Media */
    bool         music_playing;
    bool         music_muted;

    /* Sensors & Obstacle */
    double       lidar_dist_m;
    double       camera_dist_m;
    double       fused_dist_m;
    double       closing_mps;
    double       ttc_s;
    bool         obstacle_active;

    /* V2V */
    int32_t      v2v_brake_ticks_left;
    uint32_t     v2v_packets_dropped;
    uint32_t     v2v_packets_accepted;

    /* Thermal & Diagnostics */
    double       coolant_c;
    double       battery_c;
    bool         fan_on;
    DtcNode     *dtc_head;

    /* Warnings & Security Counters */
    uint32_t     warnings;
    uint32_t     rx_valid_frames;
    uint32_t     blocked_unknown;
    uint32_t     blocked_bad_len;
    uint32_t     blocked_flood;
    uint32_t     blocked_bad_csum;
    uint32_t     blocked_replay;
    uint32_t     blocked_range;
    uint32_t     blocked_diag_spoof;
    uint32_t     v2v_flood_dropped;
    uint8_t      last_speed_seq;
    bool         has_speed_seq;
    FloodEntry   flood_table[MAX_FLOOD_TRACK];

    /* Navigation */
    int          grid[GRID_SIZE][GRID_SIZE]; /* 0=free, 1=blocked */
    Point        path[GRID_SIZE * GRID_SIZE];
    int          path_len;
    int          path_idx;
    Point        pos;
    int          replan_count;

    /* Black-box Ring Buffer */
    BlackboxEntry bb[BLACKBOX_CAP];
    int          bb_head;
    int          bb_count;
    bool         bb_dumped_this_event;

    /* Hazard / Safety */
    bool         hazard_lights;

    /* Extended Scenarios (Missions 8-13) */
    uint8_t      weather_mode;       /* 0=CLEAR, 1=RAIN, 2=FOG */
    uint8_t      weather_intensity;  /* 0..100 */
    uint8_t      tpms_psi[4];        /* FL, FR, RL, RR */
    bool         tpms_low;
    double       grade_pct;          /* -25..+25 % slope */
    bool         pedestrian_active;
    bool         driver_drowsy;
    double       steer_deg;          /* -45..+45 deg */

    /* Tick Barrier Synchronization */
    bool         tick_synced;
} Vehicle;

/* Cooperative Scheduler Task */
typedef struct {
    const char *name;
    int32_t     period_ticks;
    void      (*fn)(Vehicle *v);
} SchedTask;

/* Scenario Event (loaded from scenario.csv) */
typedef struct {
    int32_t tick;
    char    type[24];
    double  val1;
    double  val2;
    char    text[32];
} ScenarioEvent;

/* CAN Dispatch Table Entry */
typedef void (*CanHandlerFn)(Vehicle *v, const CanFrame *f);
typedef struct {
    uint16_t     id;
    uint8_t      expected_len;
    CanHandlerFn handler;
} CanDispatchEntry;

/* Module APIs */
uint8_t can_compute_checksum(const CanFrame *f);
void    can_reset_flood_counters(Vehicle *v);
bool    can_validate_and_dispatch(Vehicle *v, const CanFrame *f);
void    can_send_frame(int fd, uint16_t id, uint8_t len, const uint8_t *data, bool corrupt_csum);

void    control_init(Vehicle *v, double initial_soc);
void    control_update_sensors_and_fusion(Vehicle *v);
void    control_update_state_machine(Vehicle *v);
void    control_update_pid_and_speed(Vehicle *v);
void    control_update_battery(Vehicle *v);

void    nav_init(Vehicle *v);
bool    nav_plan_astar(Vehicle *v, Point start, Point goal);
void    nav_close_cell(Vehicle *v, int r, int c);
void    nav_step(Vehicle *v);
void    nav_log_gps(const Vehicle *v);

void    diag_add_dtc(Vehicle *v, const char *code);
bool    diag_has_dtc(const Vehicle *v, const char *code);
bool    diag_clear_dtcs(Vehicle *v);
void    diag_free_dtcs(Vehicle *v);
void    diag_update_thermal(Vehicle *v);
void    diag_obd_read(const Vehicle *v, uint8_t pid);

void    bb_record(Vehicle *v);
void    bb_dump_csv(const Vehicle *v, const char *reason);
void    telemetry_init(void);
void    telemetry_record(const Vehicle *v);
void    telemetry_write_js(const char *path);

const char *state_to_str(VehicleState s);
void    warnings_to_str(uint32_t w, char *buf, size_t n);
void    render_dashboard(const Vehicle *v, bool live_ansi);

int     scenario_load(const char *path, ScenarioEvent *events, int max_events);

#endif /* EV_H */
