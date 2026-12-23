#define _DEFAULT_SOURCE
#include "ev.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <poll.h>
#include <signal.h>

static volatile sig_atomic_t g_stop_requested = 0;

static void handle_sig(int sig) {
    (void)sig;
    g_stop_requested = 1;
}

static void send_v2v_udp(const char *msg) {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return;
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(V2V_PORT);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    sendto(sock, msg, strlen(msg), 0, (struct sockaddr *)&addr, sizeof(addr));
    close(sock);
}

static int setup_v2v_receiver(void) {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return -1;
    int reuse = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(V2V_PORT);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(sock);
        return -1;
    }
    int flags = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, flags | O_NONBLOCK);
    return sock;
}

static void poll_v2v(Vehicle *v, int sock) {
    if (sock < 0) return;
    char buf[64];
    int rx_this_tick = 0;
    while (1) {
        ssize_t n = recvfrom(sock, buf, sizeof(buf) - 1, 0, NULL, NULL);
        if (n <= 0) break;
        buf[n] = '\0';
        rx_this_tick++;
        if (rx_this_tick > 3) {
            v->warnings |= WARN_V2V_FLOOD;
            v->v2v_flood_dropped++;
            if (rx_this_tick == 4) {
                printf("[SEC  t=%02d] V2V UDP FLOOD rate-limited (>3 packets/tick)\n", v->tick);
            }
            continue;
        }
        if (strcmp(buf, "BRAKE") == 0) {
            v->v2v_brake_ticks_left = 5;
            v->v2v_packets_accepted++;
            printf("[V2V  t=%02d] Received BRAKE warning -> SLOW to 20 km/h for 5 s\n", v->tick);
        } else {
            v->v2v_packets_dropped++;
            printf("[V2V  t=%02d] Dropped unexpected UDP payload: \"%s\"\n", v->tick, buf);
        }
    }
}

/* Child process: plays sensor & attack events from scenario.csv */
static void run_sensor_child(int write_fd, const ScenarioEvent *events, int n_events) {
    for (int t = 0; t <= TOTAL_TICKS && !g_stop_requested; t++) {
        bool sent_v2v = false;
        /* Tick sync frame or scenario-driven events */
        for (int i = 0; i < n_events; i++) {
            if (events[i].tick != t) continue;
            const ScenarioEvent *e = &events[i];

            if (strcmp(e->type, "SPEED_REQ") == 0) {
                uint16_t sp = (uint16_t)e->val1;
                uint8_t d[2] = {(uint8_t)(sp >> 8), (uint8_t)(sp & 0xFFU)};
                can_send_frame(write_fd, CAN_ID_SPEED_REQ, 2, d, false);
            } else if (strcmp(e->type, "MEDIA") == 0) {
                uint8_t d[1] = {(uint8_t)e->val1};
                can_send_frame(write_fd, CAN_ID_MEDIA, 1, d, false);
            } else if (strcmp(e->type, "OBSTACLE") == 0) {
                uint16_t ldm = (uint16_t)(e->val1 * 10.0);
                uint16_t cdm = (uint16_t)(e->val2 * 10.0);
                uint8_t dl[4] = {(uint8_t)(ldm >> 8), (uint8_t)(ldm & 0xFFU),
                                 (uint8_t)(cdm >> 8), (uint8_t)(cdm & 0xFFU)};
                can_send_frame(write_fd, CAN_ID_LIDAR, 4, dl, false);
                uint16_t cam_dm = (uint16_t)((e->val1 + 1.0) * 10.0);
                uint8_t dc[2] = {(uint8_t)(cam_dm >> 8), (uint8_t)(cam_dm & 0xFFU)};
                can_send_frame(write_fd, CAN_ID_CAMERA, 2, dc, false);
            } else if (strcmp(e->type, "OBSTACLE_CLEAR") == 0) {
                uint8_t dl[4] = {0xFF, 0xFF, 0x00, 0x00};
                uint8_t dc[2] = {0xFF, 0xFF};
                can_send_frame(write_fd, CAN_ID_LIDAR, 4, dl, false);
                can_send_frame(write_fd, CAN_ID_CAMERA, 2, dc, false);
            } else if (strcmp(e->type, "ROAD_CLOSE") == 0) {
                uint8_t d[2] = {(uint8_t)e->val1, (uint8_t)e->val2};
                can_send_frame(write_fd, CAN_ID_ROAD_CLOSE, 2, d, false);
            } else if (strcmp(e->type, "V2V") == 0) {
                send_v2v_udp(e->text);
                sent_v2v = true;
            } else if (strcmp(e->type, "COOLANT") == 0) {
                int16_t tc = (int16_t)e->val1;
                uint8_t d[2] = {(uint8_t)((tc >> 8) & 0xFF), (uint8_t)(tc & 0xFF)};
                can_send_frame(write_fd, CAN_ID_COOLANT, 2, d, false);
            } else if (strcmp(e->type, "BATT_TEMP") == 0) {
                int16_t tc = (int16_t)e->val1;
                uint8_t d[2] = {(uint8_t)((tc >> 8) & 0xFF), (uint8_t)(tc & 0xFF)};
                can_send_frame(write_fd, CAN_ID_BATTERY_T, 2, d, false);
            } else if (strcmp(e->type, "OBD_READ") == 0) {
                uint8_t pid = (uint8_t)e->val1;
                can_send_frame(write_fd, CAN_ID_OBD_REQ, 1, &pid, false);
            } else if (strcmp(e->type, "OBD_CLEAR") == 0) {
                uint8_t d[1] = {1};
                can_send_frame(write_fd, CAN_ID_OBD_CLEAR, 1, d, false);
            } else if (strcmp(e->type, "ATK_UNKNOWN") == 0) {
                uint8_t d[2] = {0xDE, 0xAD};
                can_send_frame(write_fd, CAN_ID_ROGUE, 2, d, false);
            } else if (strcmp(e->type, "ATK_BAD_LEN") == 0) {
                uint8_t d[4] = {0x00, 0x50, 0x00, 0x00};
                can_send_frame(write_fd, CAN_ID_SPEED_REQ, 4, d, false);
            } else if (strcmp(e->type, "ATK_FLOOD") == 0) {
                int cnt = (int)e->val1;
                for (int k = 0; k < cnt; k++) {
                    uint8_t d[3] = {0x00, 0x5A, (uint8_t)(k + 1)};
                    can_send_frame(write_fd, CAN_ID_SPEED_SENS, 3, d, false);
                }
            } else if (strcmp(e->type, "ATK_BAD_CSUM") == 0) {
                uint8_t d[2] = {0x00, 0x5A};
                can_send_frame(write_fd, CAN_ID_SPEED_REQ, 2, d, true);
            } else if (strcmp(e->type, "ATK_REPLAY") == 0) {
                uint8_t d[3] = {0x00, 0x5A, 7};
                can_send_frame(write_fd, CAN_ID_SPEED_SENS, 3, d, false);
                can_send_frame(write_fd, CAN_ID_SPEED_SENS, 3, d, false);
            } else if (strcmp(e->type, "ATK_RANGE") == 0) {
                uint16_t sp = (uint16_t)e->val1;
                uint8_t d[2] = {(uint8_t)(sp >> 8), (uint8_t)(sp & 0xFFU)};
                can_send_frame(write_fd, CAN_ID_SPEED_REQ, 2, d, false);
            } else if (strcmp(e->type, "ATK_DIAG_SPOOF") == 0) {
                uint8_t d[1] = {(uint8_t)e->val1};
                can_send_frame(write_fd, CAN_ID_OBD_CLEAR, 1, d, false);
            } else if (strcmp(e->type, "ATK_V2V_FLOOD") == 0) {
                int cnt = (int)e->val1;
                for (int k = 0; k < cnt; k++) {
                    send_v2v_udp("BRAKE");
                }
                sent_v2v = true;
            } else if (strcmp(e->type, "WEATHER") == 0) {
                uint8_t d[2] = {(uint8_t)e->val1, (uint8_t)e->val2};
                can_send_frame(write_fd, CAN_ID_WEATHER, 2, d, false);
            } else if (strcmp(e->type, "TPMS") == 0) {
                uint8_t d[2] = {(uint8_t)e->val1, (uint8_t)e->val2};
                can_send_frame(write_fd, CAN_ID_TPMS, 2, d, false);
            } else if (strcmp(e->type, "GRADE") == 0) {
                int16_t gx10 = (int16_t)(e->val1 * 10.0);
                uint8_t d[2] = {(uint8_t)((gx10 >> 8) & 0xFF), (uint8_t)(gx10 & 0xFF)};
                can_send_frame(write_fd, CAN_ID_GRADE, 2, d, false);
            } else if (strcmp(e->type, "DROWSY") == 0) {
                uint8_t d[1] = {(uint8_t)e->val1};
                can_send_frame(write_fd, CAN_ID_DRIVER_MON, 1, d, false);
            } else if (strcmp(e->type, "PEDESTRIAN") == 0) {
                uint16_t ldm = (uint16_t)(e->val1 * 10.0);
                uint16_t cdm = (uint16_t)(e->val2 * 10.0);
                uint8_t d[4] = {(uint8_t)(ldm >> 8), (uint8_t)(ldm & 0xFFU),
                                (uint8_t)(cdm >> 8), (uint8_t)(cdm & 0xFFU)};
                can_send_frame(write_fd, CAN_ID_PEDESTRIAN, 4, d, false);
            } else if (strcmp(e->type, "PED_CLEAR") == 0) {
                uint8_t d[4] = {0xFF, 0xFF, 0x00, 0x00};
                can_send_frame(write_fd, CAN_ID_PEDESTRIAN, 4, d, false);
            } else if (strcmp(e->type, "SENSOR_MISMATCH") == 0) {
                uint16_t ldm = (uint16_t)(e->val1 * 10.0);
                uint16_t cdm = 100U; /* 10.0 m/s closing */
                uint8_t dl[4] = {(uint8_t)(ldm >> 8), (uint8_t)(ldm & 0xFFU),
                                 (uint8_t)(cdm >> 8), (uint8_t)(cdm & 0xFFU)};
                can_send_frame(write_fd, CAN_ID_LIDAR, 4, dl, false);
                uint16_t cam_dm = (uint16_t)(e->val2 * 10.0);
                uint8_t dc[2] = {(uint8_t)(cam_dm >> 8), (uint8_t)(cam_dm & 0xFFU)};
                can_send_frame(write_fd, CAN_ID_CAMERA, 2, dc, false);
            } else if (strcmp(e->type, "STEER") == 0 || strcmp(e->type, "ATK_STEER_SPOOF") == 0) {
                int16_t sx10 = (int16_t)(e->val1 * 10.0);
                uint8_t d[2] = {(uint8_t)((sx10 >> 8) & 0xFF), (uint8_t)(sx10 & 0xFF)};
                can_send_frame(write_fd, CAN_ID_STEER_CMD, 2, d, false);
            }
        }
        if (sent_v2v) {
            usleep(1000);
        }
        /* Explicit end-of-tick barrier frame */
        uint8_t sync_d[2] = {(uint8_t)((t >> 8) & 0xFF), (uint8_t)(t & 0xFF)};
        can_send_frame(write_fd, CAN_ID_TICK_END, 2, sync_d, false);
        usleep(10000);
    }
    close(write_fd);
    _exit(0);
}

/* Cooperative Scheduler Tasks */
static void task_control(Vehicle *v) {
    control_update_sensors_and_fusion(v);
    diag_update_thermal(v);
    control_update_state_machine(v);
    control_update_pid_and_speed(v);
    control_update_battery(v);
    bb_record(v);
}

static void task_nav(Vehicle *v) {
    nav_step(v);
    nav_log_gps(v);
}

static void task_telemetry(Vehicle *v) {
    telemetry_record(v);
}

static bool g_live_ansi = false;
static void task_dashboard(Vehicle *v) {
    render_dashboard(v, g_live_ansi);
}

static const SchedTask SCHEDULER[] = {
    { "control",   1, task_control   },
    { "nav",       5, task_nav       },
    { "telemetry", 1, task_telemetry },
    { "dashboard", 5, task_dashboard },
};

int main(int argc, char **argv) {
    double init_soc = 80.0;
    const char *scenario_path = "scenario.csv";

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--live") == 0) {
            g_live_ansi = true;
        } else if (strncmp(argv[i], "--scenario=", 11) == 0) {
            scenario_path = argv[i] + 11;
        } else {
            init_soc = atof(argv[i]);
        }
    }

    ScenarioEvent events[MAX_EVENTS];
    int n_events = scenario_load(scenario_path, events, MAX_EVENTS);
    if (n_events == 0) {
        fprintf(stderr, "Error: failed to load scenario file '%s'\n", scenario_path);
        return 1;
    }

    int fd[2];
    if (pipe(fd) < 0) {
        perror("pipe");
        return 1;
    }

    int v2v_sock = setup_v2v_receiver();

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_sig;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    /* Reset blackbox log */
    FILE *bb_fp = fopen("blackbox.csv", "w");
    if (bb_fp) fclose(bb_fp);

    pid_t pid = fork();
    if (pid < 0) {
        perror("fork");
        if (v2v_sock >= 0) close(v2v_sock);
        close(fd[0]);
        close(fd[1]);
        return 1;
    }
    if (pid == 0) {
        close(fd[0]);
        if (v2v_sock >= 0) close(v2v_sock);
        run_sensor_child(fd[1], events, n_events);
    }

    /* Parent: Vehicle Controller */
    close(fd[1]);

    Vehicle v;
    control_init(&v, init_soc);
    telemetry_init();

    printf("=== SmartEV Challenge: 70-Second Drive (Initial SoC: %.1f%%, Scenario: %s) ===\n",
           init_soc, scenario_path);

    for (int t = 0; t <= TOTAL_TICKS && !g_stop_requested; t++) {
        v.tick = t;
        v.tick_synced = false;
        can_reset_flood_counters(&v);

        /* Wait deterministically for all CAN frames up to CAN_ID_TICK_END */
        while (!v.tick_synced && !g_stop_requested) {
            struct pollfd pfd = { .fd = fd[0], .events = POLLIN, .revents = 0 };
            int pr = poll(&pfd, 1, 500);
            if (pr <= 0) {
                break;
            }
            CanFrame f;
            ssize_t n = read(fd[0], &f, sizeof(f));
            if (n == (ssize_t)sizeof(f)) {
                can_validate_and_dispatch(&v, &f);
            } else {
                break;
            }
        }

        if (g_stop_requested) {
            break;
        }

        /* Poll non-blocking V2V UDP socket */
        poll_v2v(&v, v2v_sock);

        /* Run cooperative scheduler table */
        size_t n_tasks = sizeof(SCHEDULER) / sizeof(SCHEDULER[0]);
        for (size_t i = 0; i < n_tasks; i++) {
            if (t % SCHEDULER[i].period_ticks == 0) {
                SCHEDULER[i].fn(&v);
            }
        }
    }

    if (g_stop_requested) {
        printf("\n[SYS] Signal received — shutting down cleanly...\n");
        kill(pid, SIGTERM);
    }

    close(fd[0]);
    if (v2v_sock >= 0) close(v2v_sock);
    waitpid(pid, NULL, 0);

    printf("\n=== Simulation Summary ===\n");
    printf("Final position : (%d, %d) | A* Replans: %d\n", v.pos.r, v.pos.c, v.replan_count);
    printf("Final SoC      : %.2f%% | Energy regenerated: %.3f%%\n", v.soc_pct, v.total_regen_pct);
    printf("V2V Packets    : accepted=%u, dropped=%u, flood_dropped=%u\n",
           v.v2v_packets_accepted, v.v2v_packets_dropped, v.v2v_flood_dropped);
    printf("CAN Valid      : %u\n", v.rx_valid_frames);
    printf("CAN Blocked    : unknown=%u, bad_len=%u, flood=%u, bad_csum=%u, replay=%u, range=%u, diag_spoof=%u\n",
           v.blocked_unknown, v.blocked_bad_len, v.blocked_flood,
           v.blocked_bad_csum, v.blocked_replay, v.blocked_range, v.blocked_diag_spoof);
    printf("Artifacts      : gps.csv, blackbox.csv, telemetry_data.js\n");

    telemetry_write_js("telemetry_data.js");
    diag_free_dtcs(&v);
    return 0;
}
