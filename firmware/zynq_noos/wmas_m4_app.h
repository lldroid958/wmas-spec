/*
 * wmas_m4_app.h - Unified M4 Zynq-7020 no-OS Runtime & M5 Mesh Host Coordinator.
 *
 * Modeled on diy-aes67-mixer/firmware/ch32h417/mixer_ctrl_app.h:
 *   - Pure portable C99 (-std=c99 -Wall -Wextra -Werror -Wpedantic), zero heap.
 *   - Dependency-injected platform callbacks (no vendor SDK headers).
 *   - Integrates wmas_ad936x_ctrl, wmas_ul_ctrl_if, and wmas_mesh_host with
 *     unified event forwarding and roll-up observability counters.
 */
#ifndef WMAS_M4_APP_H
#define WMAS_M4_APP_H

#include "wmas_ad936x_ctrl.h"
#include "wmas_mesh_host.h"
#include "wmas_ul_ctrl_if.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WMAS_M4_OK          = 0,
    WMAS_M4_ERR_NULL    = 1,
    WMAS_M4_ERR_ARG     = 2,
    WMAS_M4_ERR_CRC     = 3,
    WMAS_M4_ERR_RF      = 4,
    WMAS_M4_ERR_UL      = 5,
    WMAS_M4_ERR_MESH    = 6,
    WMAS_M4_ERR_NO_PROF = 7
} wmas_m4_status_t;

typedef enum {
    WMAS_M4_EVT_RF   = 0,
    WMAS_M4_EVT_MESH = 1,
    WMAS_M4_EVT_MAP0_RF_FALLBACK = 2,
    WMAS_M4_EVT_UL_MESH_FORWARD  = 3
} wmas_m4_evt_type_t;

typedef struct {
    wmas_m4_evt_type_t type;
    uint8_t            sub_type;
    uint8_t            epoch;
    uint8_t            map_id;
    uint8_t            profile_id;
    uint8_t            status;
    uint32_t           frame_count;
    uint32_t           value;
} wmas_m4_event_t;

typedef void (*wmas_m4_event_fn)(void *user, const wmas_m4_event_t *evt);

/* Dependency-injected Zynq-7020 PS platform callbacks. */
typedef struct {
    void *user;
    uint32_t (*now_us)(void *user);
    uint32_t (*read_frame_count)(void *user);
    uint16_t (*read_sample_idx)(void *user);
    wmas_ad936x_hal_t rf_hal;
    wmas_ul_io_t      ul_io;
    wmas_mesh_io_t    mesh_io;
} wmas_m4_platform_t;

typedef struct {
    wmas_ad936x_config_t rf_cfg;
    wmas_ul_config_t     ul_cfg;
    wmas_mesh_config_t   mesh_cfg;
    uint8_t              d7_mesh_ul_forward; /* 1 = forward TPC/TA over mesh */
    uint8_t              map_profile_id[WMAS_CTRL_MAP_ID_MOD];
    uint64_t             map0_freq_hz;
} wmas_m4_config_t;

typedef struct {
    wmas_m4_config_t   cfg;
    wmas_m4_platform_t plat;
    wmas_m4_event_fn   on_event;
    void              *event_user;

    wmas_ad936x_ctrl_t rf;
    wmas_ul_ctrl_if_t  ul;
    wmas_mesh_host_t   mesh;

    uint8_t            booted;
    uint8_t            frame_seen;
    uint32_t           last_frame_count;
    uint32_t           cur_now_us;

    /* Roll-up observability counters */
    uint32_t           stat_ticks;
    uint32_t           stat_frames;
    uint32_t           stat_map0_rf_fallbacks;
    uint32_t           stat_ul_mesh_forwards;
    uint32_t           stat_errors;
} wmas_m4_app_t;

void wmas_m4_config_default(wmas_m4_config_t *cfg);

wmas_m4_status_t wmas_m4_init(wmas_m4_app_t *app,
                              const wmas_m4_config_t *cfg,
                              const wmas_m4_platform_t *plat,
                              wmas_m4_event_fn on_event,
                              void *event_user);

/* Boot sequence: CRC-16 self-check, AD936x boot cal, store Map 0 slot 0. */
wmas_m4_status_t wmas_m4_boot(wmas_m4_app_t *app);

/* Bind a logical map_id (0..15) to a stored AD936x Fast Lock profile (0..7). */
wmas_m4_status_t wmas_m4_bind_map_profile(wmas_m4_app_t *app,
                                          uint8_t map_id,
                                          uint8_t profile_id,
                                          uint64_t freq_hz);

/* Periodic tick driving TDD turnaround, Regime 2/3 FSMs, and M5 mesh host. */
void wmas_m4_tick(wmas_m4_app_t *app);

/* Receive one CRC-framed PDU from nRF52840 host link. */
wmas_m4_status_t wmas_m4_rx_mesh_frame(wmas_m4_app_t *app,
                                       uint8_t src_node_id,
                                       const uint8_t *frame,
                                       size_t len);

/* Schedule a coordinated D7 mesh hop + Regime 2 AD936x Fast Lock recall. */
wmas_m4_status_t wmas_m4_schedule_map_hop(wmas_m4_app_t *app,
                                          uint8_t next_epoch,
                                          uint8_t next_map_id,
                                          uint32_t target_frame);

/* Trigger a Regime 3 emergency unstored tune (2-5 ms mute + VCO cal). */
wmas_m4_status_t wmas_m4_trigger_emergency_hop(wmas_m4_app_t *app,
                                               uint64_t freq_hz,
                                               int8_t cache_profile_id);

/* Service one mic's closed-loop UL PC/TA registers (+ optional D7 mesh TX). */
wmas_m4_status_t wmas_m4_service_ul_mic(wmas_m4_app_t *app,
                                        uint8_t mic_idx,
                                        const wmas_ul_cmd_in_t *in,
                                        wmas_ul_mic_state_t *out);

#ifdef __cplusplus
}
#endif
#endif /* WMAS_M4_APP_H */
