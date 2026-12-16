/********************************************************************************************************
 * @file    app_radar.c
 *
 * @brief   Radar UART frame parsing + prediction + step-motor tracking (UI_RADAR_ENABLE)
 *
 *******************************************************************************************************/
#include "app_radar.h"
#include <stddef.h>

#ifdef UI_RADAR_ENABLE

#include "drivers.h"
#include "tc32.h"
#include "SineTable.h"
#include "StepMotor.h"

#include "app_config.h"
#include "app.h"
#include "app_ctrl.h"
#include "app_ui.h"
#include "app_ui.h"

/** 置 0 可关闭 ISR 计数与周期日志，发布前建议关闭。 */
#ifndef RADAR_RX_IRQ_DEBUG
#define RADAR_RX_IRQ_DEBUG 0
#endif

#define RADAR_INSTALL_HEIGHT_DEFAULT_MM   (0.855f * 1000.0f)
#define RADAR_FRAME_LEN                   30
#define SAMPLE_COUNT                      1
#define STATIONARY_DXY_THRESHOLD_MM       2.0f
#define RADAR_IDLE_TIMEOUT_US             (1000000u * 30u)  // 30s
/** 与帧解析中「目标在移动」判定一致 (cm/s) */
#define RADAR_TARGET_MOVING_SPEED_THR_CMS 5
#define RADAR_MOVE_CONFIRM_WINDOW_US     1500000u
#define RADAR_MOVE_CONFIRM_COUNT         20u

#define RADAR_TIME_SEC_PER_DAY            86400u

#define RADAR_PLAY_STATE_IDLE             0
#define RADAR_PLAY_STATE_ACTIVE           1
#define RADAR_PLAY_END_ONGOING            0xFFFFFFFFu

/* ========== 狩猎游戏状态机 ========== */
typedef enum
{
    HUNT_STATE_OFF = 0,          // 关机
    HUNT_STATE_IDLE,             // 逗宠等待 — radar on, 等待移动目标
    HUNT_STATE_ACTIVE,           // 狩猎中 — 计时+跟踪+镭射开启
    HUNT_STATE_STANDBY,          // 待机 — 15s无目标, 关闭激光+电机
    HUNT_STATE_PREY_ZONE_SLEEP,  // 30s休眠 — 目标在猎物点15s, 关闭雷达+激光+电机
    HUNT_STATE_COMPLETE_MOVING,  // 完成移动 — 移动光斑到猎物点
    HUNT_STATE_CELEBRATE,        // 停留10秒 — 在猎物点停留, 检查目标是否进入猎物点
    HUNT_STATE_SLEEP,            // 休眠 — 达成条件后休眠
} hunt_state_e;

#define HUNT_NO_TARGET_TIMEOUT_US   (15u * 1000000u)  // 15s 无目标 → 待机
#define HUNT_PREY_ZONE_RADIUS_MM    400               // 猎物点半径 20cm
#define HUNT_PREY_ZONE_TIMEOUT_US   (15u * 1000000u)  // 15s 目标在猎物点 → 30s休眠
#define HUNT_PREY_ZONE_SLEEP_DUR_US (30u * 1000000u)  // 30秒休眠
#define HUNT_CELEBRATION_DUR_US     (10u * 1000000u)  // 停留10秒

/* 狩猎配置与运行时变量 */
_attribute_data_retention_ static hunt_state_e g_hunt_state              = HUNT_STATE_OFF;
_attribute_data_retention_ static u16          g_hunt_duration_s         = 30;    // 单次狩猎时长(秒)
_attribute_data_retention_ static u8           g_hunt_count              = 3;     // 狩猎次数
_attribute_data_retention_ static u8           g_hunt_sleep_duration_min = 3;     // 休眠时长(分钟)
_attribute_data_retention_ static u8           g_hunt_completed          = 0;     // 已完成狩猎次数
_attribute_data_retention_ static u32          g_hunt_total_active_ms    = 0;     // 累计活跃狩猎时长(毫秒)
_attribute_data_retention_ static u32          g_cat_total_active_ms     = 0;     // 猫运动时长
_attribute_data_retention_ static u32          g_hunt_session_acc_ms     = 0;     // 当前狩猎累计时长(毫秒)
_attribute_data_retention_ static u32          g_hunt_acc_tick_last      = 0;     // 上次累计更新tick
_attribute_data_retention_ static u32          g_hunt_no_target_tick     = 0;     // 无目标计时开始tick
_attribute_data_retention_ static u32          g_hunt_prey_zone_tick     = 0;     // 目标在猎物点计时开始tick
_attribute_data_retention_ static u32          g_hunt_celebration_tick   = 0;     // 庆祝阶段开始tick
_attribute_data_retention_ static u32          g_hunt_sleep_end_tick     = 0;     // 休眠结束tick
_attribute_data_retention_ static u8           g_hunt_success            = 0;     // 当前狩猎是否成功
_attribute_data_retention_ static s16          g_prey_pan_deg10          = 0;     // 猎物点水平角 0°
_attribute_data_retention_ static s16          g_prey_tilt_deg10         = -700;  // 猎物点俯仰角 20°
/** 猎物点地面坐标缓存，仅在 g_prey_pan_deg10 / g_prey_tilt_deg10 变更时重算 */
_attribute_data_retention_ static s16 g_prey_px_mm    = 0;
_attribute_data_retention_ static s16 g_prey_py_mm    = 0;
_attribute_data_retention_ static u8  g_prey_xy_valid = 0;

/** pan/tilt 更新后标记缓存无效，下次 hunt_is_target_near_prey_point 时自动重算 px/py */
static inline void hunt_prey_point_invalidate_xy(void)
{
    g_prey_xy_valid = 0;
}

_attribute_data_retention_ volatile u8 g_uart_ndma_rx_byte[RADAR_FRAME_LEN];
_attribute_data_retention_ volatile u8 g_uart_ndma_rx_byte_cnt = 0;
_attribute_data_retention_ volatile u8 g_uart_ndma_rx_flag     = 0;

#if RADAR_RX_IRQ_DEBUG
volatile u32 g_radar_dbg_rx_drain_bytes      = 0;
volatile u32 g_radar_dbg_rx_drain_irq_cnt    = 0;
volatile u32 g_radar_dbg_rx_flag_set_cnt     = 0;
volatile u32 g_radar_dbg_rx_flag_cleared_cnt = 0;
volatile u32 g_radar_dbg_rx_uart_irq_cnt     = 0;
volatile u32 g_radar_dbg_rx_asm_bytes        = 0;
#endif

_attribute_data_retention_ static int32_t radar_x_sum      = 0;
_attribute_data_retention_ static int32_t radar_y_sum      = 0;
_attribute_data_retention_ static int32_t radar_v_sum      = 0;
_attribute_data_retention_ static u8      radar_sample_cnt = 0;
_attribute_data_retention_ static u32     radar_rand_seed  = 0x12345678UL;

typedef struct
{
    s16   prev_x_mm;
    s16   prev_y_mm;
    u8    stationary_frames;
    u8    has_last_motion_dir;
    float last_motion_dir_rad;

    // Cache recent points for stable motion direction (1s window)
    u8 motion_cache_head;
    u8 motion_cache_count;
} radar_prediction_state_t;

typedef struct
{
    s16 x_mm;
    s16 y_mm;
    u32 tick;
} radar_motion_point_t;

/** 逗宠统计：轨迹点相对 newest 位移时累加 Δt 与 v×Δt（实现见后） */
static void radar_play_on_cache_displacement_ms(u32 dt_ms, u32 speed_cms_mag);

typedef enum
{
    RADAR_GIMBAL_FSM_IDLE = 0,
    RADAR_GIMBAL_FSM_RUN,
    RADAR_GIMBAL_FSM_WAIT_DONE,
} radar_gimbal_fsm_t;

#define RADAR_GIMBAL_SEQ_MAX_POINTS            16

/* 单段移动耗时（相邻两点之间），单位与 clock_time_exceed 第二参数一致（微秒） */
#define RADAR_GIMBAL_STEP_US_SLOW              400000u /* 0.4 s */
#define RADAR_GIMBAL_STEP_US_MED               200000u /* 0.2 s */
#define RADAR_GIMBAL_STEP_US_FAST              100000u /* 0.1 s */

/*
 * 雷达直接跟踪：与 app_ctrl 边界移动（APP_CTRL_BOUNDARY_MOVE_SPEED_US）同量级步间隔，
 * 每帧只更新一个目标点，由 StepMotor_GimbalTask 连续逼近 —— 避免多点折线 + 分段等待造成的顿挫。
 */
#define RADAR_TRACK_GIMBAL_INTERVAL_DEFAULT_US 4000u / 2

/*
 * 阶段二：沿估计运动方向在水平面内向前偏移 (mm)，使云台略超前目标。
 * 可在 app_config.h 中 #define RADAR_TRACK_LEAD_ENABLE 0 关闭。
 */
#ifndef RADAR_TRACK_LEAD_ENABLE
#define RADAR_TRACK_LEAD_ENABLE 1
#endif
/** 领跑距离 = BASE + |v_cm_s| * NUM / DEN (mm)，再夹到 MIN~MAX（与雷达 |v| 无关，低速也有 MIN 超前） */
#define RADAR_TRACK_LEAD_MM_BASE       600
#define RADAR_TRACK_LEAD_MM_PER_NUM    10
#define RADAR_TRACK_LEAD_MM_PER_DEN    1
#define RADAR_TRACK_LEAD_MM_MIN        200
#define RADAR_TRACK_LEAD_MM_MAX        2000
/** 安装高度 800~1800mm 时，静态超前距离由 400mm 线性增加到 1000mm。 */
#define RADAR_TRACK_HEIGHT_MM_MIN      800
#define RADAR_TRACK_HEIGHT_MM_MAX      1800
#define RADAR_TRACK_LEAD_MM_MIN_HEIGHT 400
#define RADAR_TRACK_LEAD_MM_MAX_HEIGHT 1000
/** 跟踪点与猫位置的最小间距约束，避免边界修正后贴近目标 */
#define RADAR_TRACK_ESCAPE_MIN_DIST_MM 600

_attribute_data_retention_ static radar_prediction_state_t g_radar_pred = {0};

// Motion direction cache (keep last 1 second of points)
#define RADAR_MOTION_CACHE_WINDOW_US  1000000u
#define RADAR_MOTION_CACHE_MAX_POINTS 64
/** 相邻轨迹点 tick 间隔换算为 ms 后允许的最大值，避免异常间隔拉爆速度/累加 */
#define RADAR_MOTION_STEP_DT_MS_MAX   120000u
_attribute_data_retention_ static radar_motion_point_t g_radar_motion_cache[RADAR_MOTION_CACHE_MAX_POINTS] = {0};

static inline void RadarMotionCacheReset(void)
{
    g_radar_pred.has_last_motion_dir = 0;
    g_radar_pred.last_motion_dir_rad = 0.0f;
    g_radar_pred.motion_cache_head   = 0;
    g_radar_pred.motion_cache_count  = 0;
}

static inline u8 RadarMotionCacheIndexOldest(void)
{
    // oldest = head - count (mod N)
    u8 head  = g_radar_pred.motion_cache_head;
    u8 count = g_radar_pred.motion_cache_count;
    if (count == 0)
    {
        return 0;
    }
    s16 idx = (s16)head - (s16)count;
    while (idx < 0)
    {
        idx += RADAR_MOTION_CACHE_MAX_POINTS;
    }
    return (u8)idx;
}

static inline u8 RadarMotionCacheIndexNewest(void)
{
    // newest = head - 1 (mod N)
    u8 head = g_radar_pred.motion_cache_head;
    if (g_radar_pred.motion_cache_count == 0)
    {
        return 0;
    }
    return (u8)((head == 0) ? (RADAR_MOTION_CACHE_MAX_POINTS - 1) : (head - 1));
}

static void RadarMotionCachePrune(u32 now_tick)
{
    while (g_radar_pred.motion_cache_count)
    {
        u8  idx    = RadarMotionCacheIndexOldest();
        u32 age_us = (now_tick - g_radar_motion_cache[idx].tick) >> 4;
        if (age_us <= RADAR_MOTION_CACHE_WINDOW_US)
        {
            break;
        }
        g_radar_pred.motion_cache_count--;
    }
}

static void RadarMotionCachePush(u32 now_tick, s16 x_mm, s16 y_mm)
{
    RadarMotionCachePrune(now_tick);

    if (g_radar_pred.motion_cache_count)
    {
        u8 newest = RadarMotionCacheIndexNewest();
        if (g_radar_motion_cache[newest].x_mm != x_mm || g_radar_motion_cache[newest].y_mm != y_mm)
        {
            u32 prev_tick = g_radar_motion_cache[newest].tick;
            u32 dt_us     = (now_tick >= prev_tick) ? ((now_tick - prev_tick) >> 4) : 0u;
            u32 dt_ms     = dt_us / 1000u;
            if (dt_ms == 0u)
            {
                dt_ms = 1u;
            }
            if (dt_ms > RADAR_MOTION_STEP_DT_MS_MAX)
            {
                dt_ms = RADAR_MOTION_STEP_DT_MS_MAX;
            }
            {
                s32   dx_mm     = (s32)x_mm - (s32)g_radar_motion_cache[newest].x_mm;
                s32   dy_mm     = (s32)y_mm - (s32)g_radar_motion_cache[newest].y_mm;
                float dist2     = (float)dx_mm * (float)dx_mm + (float)dy_mm * (float)dy_mm;
                float dist_mm   = app_radar_mysqrt_3(dist2);
                u32   v_cms_mag = 0;
                if (dist_mm >= STATIONARY_DXY_THRESHOLD_MM)
                {
                    float v = dist_mm * 100.0f / (float)dt_ms;
                    if (v > 65535.0f)
                    {
                        v = 65535.0f;
                    }
                    v_cms_mag = (u32)v;

                    // BLE_LOG_D("add dt_ms %d, v_cms %d", dt_ms, v_cms_mag);
                    radar_play_on_cache_displacement_ms(dt_ms, v_cms_mag);
                }
            }
        }
    }

    g_radar_motion_cache[g_radar_pred.motion_cache_head].x_mm = x_mm;
    g_radar_motion_cache[g_radar_pred.motion_cache_head].y_mm = y_mm;
    g_radar_motion_cache[g_radar_pred.motion_cache_head].tick = now_tick;
    g_radar_pred.motion_cache_head                            = (u8)((g_radar_pred.motion_cache_head + 1) % RADAR_MOTION_CACHE_MAX_POINTS);

    if (g_radar_pred.motion_cache_count < RADAR_MOTION_CACHE_MAX_POINTS)
    {
        g_radar_pred.motion_cache_count++;
    }
}

_attribute_data_retention_ static u32 g_radar_last_motion_tick = 0;
_attribute_data_retention_ static u8  g_radar_power_on         = 0;
_attribute_data_retention_ static u8  g_radar_uart_warmup_done = 0;
_attribute_data_retention_ static u32 g_radar_uart_warmup_tick = 0;
_attribute_data_retention_ static u8  g_radar_hold_on_mode     = 1;
_attribute_data_retention_ static u8  g_radar_working_mode     = 0;
/** 工作模式 0→1 后的第一段位移累加丢弃，避免刚进入 work 时与上一 newest 距离过大导致速度尖峰 */
_attribute_data_retention_ static u8 g_radar_drop_first_disp_after_work = 0;

static void radar_working_mode_set(u8 on)
{
    if (on)
    {
        if (!g_radar_working_mode)
        {
            BLE_LOG_D("g_radar_drop_first_disp_after_work");
            g_radar_drop_first_disp_after_work = 1;
        }
        g_radar_working_mode = 1;
    }
    else
    {
        g_radar_working_mode               = 0;
        g_radar_drop_first_disp_after_work = 0;
    }
}

_attribute_data_retention_ static u8 g_radar_power_log_last_state = 0;

_attribute_data_retention_ static u32 g_radar_time_sec          = 0;
_attribute_data_retention_ static u32 g_radar_time_tick_acc_us  = 0;
_attribute_data_retention_ static u32 g_radar_time_last_tick    = 0;
_attribute_data_retention_ static u8  g_radar_time_valid        = 0;
_attribute_data_retention_ static s8  g_radar_time_tz_q15       = 0;
_attribute_data_retention_ static u8  g_radar_play_state        = RADAR_PLAY_STATE_IDLE;
_attribute_data_retention_ static u32 g_radar_play_active_start = 0;
_attribute_data_retention_ static u8  g_radar_play_active_id     = 0;
_attribute_data_retention_ static s8  g_radar_play_active_tz_q15 = 0;
_attribute_data_retention_ static u8  g_radar_play_active_result = HUNT_RESULT_INCOMPLETE;
_attribute_data_retention_ static u32 g_radar_play_active_motion_sec = 0;
_attribute_data_retention_ static u16 g_radar_play_active_avg_speed_cms = 0;
_attribute_data_retention_ static u8  g_radar_play_record_count                          = 0;
_attribute_data_retention_ static u8  g_radar_play_record_next                           = 0;
_attribute_data_retention_ static u8  g_radar_play_record_sector                         = 0;
/** 自增记录ID计数器，每push一条新记录+1，溢出回绕 */
_attribute_data_retention_ static u8  g_radar_play_id_counter                            = 0;
/** 最近一次雷达串口速度 (cm/s)，用于会话内「是否触发跟踪」等，非逗宠统计主路径 */
_attribute_data_retention_ static s16 g_radar_last_speed_cms = 0;
/** 当前进行中逗宠段：工作模式下轨迹点相对上一 newest 位移时累计的毫秒；speed_dt = Σ(v_cm/s×Δt_ms) 供时间加权平均 */
_attribute_data_retention_ static u32                g_radar_sess_motion_ms      = 0;
_attribute_data_retention_ static unsigned long long g_radar_sess_speed_dt_sum   = 0u;
_attribute_data_retention_ static u8                 g_radar_boundary_configured = 0;
_attribute_data_retention_ static u8                 g_radar_install_height_set  = 0;

/**
 * 环形扇区默认参数。
 * 雷达检测范围：水平 ±60°，径向 0.5m~6m。
 * 地面投影坐标系：y 轴正前，x 轴右向。
 */
#define RADAR_SECTOR_CENTER_X_MM_DEFAULT  0
#define RADAR_SECTOR_CENTER_Y_MM_DEFAULT  0
#define RADAR_SECTOR_INNER_R_MM_DEFAULT   500   // 0.5m
#define RADAR_SECTOR_OUTER_R_MM_DEFAULT   6000  // 6m
#define RADAR_SECTOR_ANGLE_START_DEG10_DEFAULT (-600)  // -60°
#define RADAR_SECTOR_ANGLE_END_DEG10_DEFAULT   (600)   // +60°

_attribute_data_retention_ static radar_sector_region_t g_radar_sector = {
    .center_x_mm       = RADAR_SECTOR_CENTER_X_MM_DEFAULT,
    .center_y_mm       = RADAR_SECTOR_CENTER_Y_MM_DEFAULT,
    .inner_radius_mm   = RADAR_SECTOR_INNER_R_MM_DEFAULT,
    .outer_radius_mm   = RADAR_SECTOR_OUTER_R_MM_DEFAULT,
    .angle_start_deg10 = RADAR_SECTOR_ANGLE_START_DEG10_DEFAULT,
    .angle_end_deg10   = RADAR_SECTOR_ANGLE_END_DEG10_DEFAULT,
};

/* ========== 扇区缓存：避免每帧重复计算平方/弧度/三角函数 ========== */
_attribute_data_retention_ static u32   g_radar_ri2;        // inner_radius_mm²
_attribute_data_retention_ static u32   g_radar_ro2;        // outer_radius_mm²
_attribute_data_retention_ static float g_radar_start_rad;  // angle_start_deg10 → rad
_attribute_data_retention_ static float g_radar_end_rad;    // angle_end_deg10   → rad
_attribute_data_retention_ static float g_radar_sin_start;  // sin(start_rad)
_attribute_data_retention_ static float g_radar_cos_start;  // cos(start_rad)
_attribute_data_retention_ static float g_radar_sin_end;    // sin(end_rad)
_attribute_data_retention_ static float g_radar_cos_end;    // cos(end_rad)

/** 扇区参数变更后调用，更新所有缓存。 */
static void radar_sector_update_derived(void)
{
    g_radar_ri2       = (u32)g_radar_sector.inner_radius_mm * (u32)g_radar_sector.inner_radius_mm;
    g_radar_ro2       = (u32)g_radar_sector.outer_radius_mm * (u32)g_radar_sector.outer_radius_mm;
    g_radar_start_rad = (float)g_radar_sector.angle_start_deg10 * DEG_TO_RAD_10;
    g_radar_end_rad   = (float)g_radar_sector.angle_end_deg10 * DEG_TO_RAD_10;
    g_radar_sin_start = lookup_sin(g_radar_start_rad);
    g_radar_cos_start = lookup_cos(g_radar_start_rad);
    g_radar_sin_end   = lookup_sin(g_radar_end_rad);
    g_radar_cos_end   = lookup_cos(g_radar_end_rad);
}

#define RADAR_SECTOR_FLASH_MAGIC             0x52445353u  // "RDSS" (Radar Sector Storage)
#define RADAR_SHOULIE_POINT_AND_CONFIG_MAGIC 0x52445343u  // "RDSC"
#define RADAR_INSTALL_HEIGHT_FLASH_MAGIC     0x52444948u  // "RDIH"
#define RADAR_PLAY_RECORD_FLASH_MAGIC        0x5244504Du  // "RDPM" 含运动统计，与旧 RDPL 布局不兼容

typedef struct
{
    u32 magic;
    s32 height_mm;
    u8  height_set;
    u8  reserved[3];
    u32 crc;
} radar_install_height_flash_t;

/** 环形扇区 flash 存储格式 */
typedef struct
{
    u32 magic;              // RADAR_SECTOR_FLASH_MAGIC
    s16 center_x_mm;
    s16 center_y_mm;
    u16 inner_radius_mm;
    u16 outer_radius_mm;
    s16 angle_start_deg10;
    s16 angle_end_deg10;
    u32 crc;
} radar_sector_flash_t;

typedef struct
{
    u32 magic;
    u32 start_sec;
    u32 end_sec;
    u32 motion_sec;
    u16 avg_speed_cms;
    s8  tz_q15;
    u8  hunt_result;
    u8  record_id;
    u8  reserved[7];
    u32 crc;
    u8  committed;
} __attribute__((packed)) radar_play_record_flash_t;

#define RADAR_PLAY_RECORD_COMMITTED 0xA5
#define RADAR_PLAY_RECORD_SLOT_SIZE ((u32)sizeof(radar_play_record_flash_t))
#define RADAR_PLAY_RECORD_SECTOR_SIZE 0x1000u
#define RADAR_PLAY_RECORD_SECTOR_COUNT 10

static u8 radar_flash_access_allowed(void)
{
#if (BLE_OTA_SERVER_ENABLE)
    if (ota_is_working)
    {
        // LOG_D("[FLASH][GUARD] blocked radar Flash access during OTA");
        return 0;
    }
#endif
    return 1;
}

static u32 radar_play_record_flash_addr(u8 sector, u8 slot)
{
    return RADAR_PLAY_RECORD_FLASH_ADDR +
           ((u32)sector * RADAR_PLAY_RECORD_SECTOR_SIZE) +
           ((u32)slot * RADAR_PLAY_RECORD_SLOT_SIZE);
}

static u8 radar_play_record_flash_slot_erased(u8 sector, u8 slot)
{
    u8 data[sizeof(radar_play_record_flash_t)];
    u32 addr = radar_play_record_flash_addr(sector, slot);

    LOG_D("radar_play_record_flash_slot_erased");
    if (!radar_flash_access_allowed())
    {
        return 0;
    }
    flash_read_page(addr, sizeof(data), data);
    for (u8 i = 0; i < sizeof(data); i++)
    {
        if (data[i] != 0xFF)
        {
            return 0;
        }
    }
    return 1;
}

static u32 radar_boundary_crc32(const u8 *data, u32 len)
{
    u32 crc = 0xFFFFFFFFu;
    for (u32 i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (u8 b = 0; b < 8; b++)
        {
            if (crc & 1u)
            {
                crc = (crc >> 1) ^ 0xEDB88320u;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}


static u8 radar_play_record_flash_read(u8 sector, u8 slot, radar_play_record_flash_t *record)
{
    if (!radar_flash_access_allowed() || !record || sector >= RADAR_PLAY_RECORD_SECTOR_COUNT || slot >= RADAR_TIME_MAX_RECORDS)
    {
        return 0;
    }
    // LOG_D("radar_play_record_flash_read");

    flash_read_page(radar_play_record_flash_addr(sector, slot), sizeof(*record), (u8 *)record);
    if (record->committed != RADAR_PLAY_RECORD_COMMITTED ||
        record->magic != RADAR_PLAY_RECORD_FLASH_MAGIC)
    {
        return 0;
    }

    return radar_boundary_crc32((const u8 *)record,
                                offsetof(radar_play_record_flash_t, crc)) == record->crc;
}

static void radar_play_record_flash_invalidate(u8 sector, u8 slot)
{
    LOG_D("radar_play_record_flash_invalidate");
    if (!radar_flash_access_allowed())
    {
        return;
    }
    u8 invalid = 0;
    flash_write_page(radar_play_record_flash_addr(sector, slot) +
                         offsetof(radar_play_record_flash_t, committed),
                     sizeof(invalid), &invalid);
}

static u8 radar_play_record_flash_write(u8 sector, u8 slot, const radar_play_record_flash_t *record)
{
    LOG_D("radar_play_record_flash_write");
    if (!radar_flash_access_allowed())
    {
        return 0;
    }
    radar_play_record_flash_t stored;
    radar_play_record_flash_t verify;

    if (!record || sector >= RADAR_PLAY_RECORD_SECTOR_COUNT || slot >= RADAR_TIME_MAX_RECORDS)
    {
        return 0;
    }

    if (!radar_play_record_flash_slot_erased(sector, slot))
    {
        BLE_LOG_D("RADAR_FLASH slot not erased: slot=%d addr=0x%x",
                  slot, radar_play_record_flash_addr(sector, slot));
        return 0;
    }

    stored = *record;
    stored.committed = RADAR_PLAY_RECORD_COMMITTED;
    BLE_LOG_D("RADAR_FLASH write begin: slot=%d addr=0x%x id=%d start=%d end=%d result=%d crc=0x%x",
              slot,
              radar_play_record_flash_addr(sector, slot),
              stored.record_id,
              stored.start_sec,
              stored.end_sec,
              stored.hunt_result,
              stored.crc);
    flash_write_page(radar_play_record_flash_addr(sector, slot), sizeof(stored), (u8 *)&stored);

    if (!radar_play_record_flash_read(sector, slot, &verify))
    {
        BLE_LOG_D("RADAR_FLASH write verify FAILED: slot=%d addr=0x%x",
                  slot, radar_play_record_flash_addr(sector, slot));
        return 0;
    }

    BLE_LOG_D("RADAR_FLASH write verify OK: slot=%d id=%d start=%d end=%d motion=%d avg=%d count=%d",
              slot,
              verify.record_id,
              verify.start_sec,
              verify.end_sec,
              verify.motion_sec,
              verify.avg_speed_cms,
              g_radar_play_record_count);
    return 1;
}

_attribute_data_retention_ static s32 g_radar_install_height_mm = (s32)RADAR_INSTALL_HEIGHT_DEFAULT_MM;

#define RADAR_LOW_FREQ_ON_US       (1000000u * 1u)   // 1s
#define RADAR_LOW_FREQ_OFF_US      (1000000u * 4u)   // 4s
#define RADAR_HOLD_ON_NO_MOTION_US (1000000u * 1u)   // 10s
#define RADAR_HOLD_ON_NO_MOTION_S  RADAR_HOLD_ON_NO_MOTION_US / (1000000u)
#define RADAR_WORK_MAX_US          (1000000u * 600u)      // 10min
#define RADAR_REST_EXIT_US         (1000000u * 60u)       // 1min
#define RADAR_UART_WARMUP_US       (1000000u * 7u / 10u)  // 700ms

static void app_radar_power_switch(u8 on)
{
    if (!on)
    {
        app_radar_uart_deinit();
        RadarSessionStop(1);
    }
    else
    {
        app_radar_uart_init();
    }
    g_radar_power_on = on ? 1 : 0;
}

static inline void app_radar_status_led_set(u8 on)
{
    if (!app_factory_test_is_active())
    {
        gpio_write(GPIO_LED_WHITE, on ? LED_ON_LEVEL : !LED_ON_LEVEL);
    }
}

static void app_radar_power_state_reset(void)
{
    if (g_radar_power_log_last_state == 0)
    {
        return;
    }
    BLE_LOG_D("app_radar_power_state_reset");
    g_radar_hold_on_mode = 1;
    radar_working_mode_set(1);
    g_radar_power_log_last_state = 0;
}

static inline s16 RadarSpeedAbs(s16 v_cm_s)
{
    return (s16)((v_cm_s < 0) ? (-v_cm_s) : v_cm_s);
}


/* 猎物点 + 狩猎配置 flash 结构（magic "RDSC"） */
typedef struct
{
    u32 magic;       // RADAR_SHOULIE_POINT_AND_CONFIG_MAGIC
    s16 pan_deg10;   // 猎物点水平角 deg×10
    s16 tilt_deg10;  // 猎物点俯仰角 deg×10
    u16 duration_s;  // 单次狩猎时长(秒)
    u8  count;       // 狩猎次数
    u8  sleep_min;   // 休眠时长(分钟)
    u8  reserved[4];
    u32 crc;
} radar_prey_point_cfg_flash_t;

void radar_prey_point_cfg_save_to_flash(void)
{
    LOG_D("radar_prey_point_cfg_save_to_flash");
    if (!radar_flash_access_allowed())
    {
        return;
    }
    radar_prey_point_cfg_flash_t stored;
    stored.magic      = RADAR_SHOULIE_POINT_AND_CONFIG_MAGIC;
    stored.pan_deg10  = g_prey_pan_deg10;
    stored.tilt_deg10 = g_prey_tilt_deg10;
    stored.duration_s = g_hunt_duration_s;
    stored.count      = g_hunt_count;
    stored.sleep_min  = g_hunt_sleep_duration_min;
    memset(stored.reserved, 0, sizeof(stored.reserved));
    stored.crc = radar_boundary_crc32((const u8 *)&stored, sizeof(stored) - sizeof(stored.crc));
    flash_erase_sector(RADAR_PREY_POINT_CFG_FLASH_ADDR);
    flash_write_page(RADAR_PREY_POINT_CFG_FLASH_ADDR, sizeof(stored), (u8 *)&stored);
    BLE_LOG_D("prey+cfg saved to flash: pan=%d tilt=%d dur=%d cnt=%d slp=%d",
              stored.pan_deg10,
              stored.tilt_deg10,
              stored.duration_s,
              stored.count,
              stored.sleep_min);
}

static void radar_prey_point_cfg_load_from_flash(void)
{
    LOG_D("radar_prey_point_cfg_load_from_flash");
    if (!radar_flash_access_allowed())
    {
        return;
    }
    radar_prey_point_cfg_flash_t stored;
    flash_read_page(RADAR_PREY_POINT_CFG_FLASH_ADDR, sizeof(stored), (u8 *)&stored);
    if (stored.magic != RADAR_SHOULIE_POINT_AND_CONFIG_MAGIC)
    {
        return;
    }
    u32 crc = radar_boundary_crc32((const u8 *)&stored, sizeof(stored) - sizeof(stored.crc));
    if (crc != stored.crc)
    {
        return;
    }
    g_prey_pan_deg10  = stored.pan_deg10;
    g_prey_tilt_deg10 = stored.tilt_deg10;
    hunt_prey_point_invalidate_xy();
    g_hunt_duration_s         = stored.duration_s;
    g_hunt_count              = stored.count;
    g_hunt_sleep_duration_min = stored.sleep_min;
    BLE_LOG_D("prey+cfg loaded from flash: pan=%d tilt=%d dur=%d cnt=%d slp=%d",
              g_prey_pan_deg10,
              g_prey_tilt_deg10,
              g_hunt_duration_s,
              g_hunt_count,
              g_hunt_sleep_duration_min);
}

/** 轨迹缓存刷新且 (x,y) 相对 newest 变化时：在工作模式 + 逗宠进行中累加 Δt(ms) 与 v×Δt（v 由位移/mm 与 Δt/ms 得到，cm/s） */
static void radar_play_on_cache_displacement_ms(u32 dt_ms, u32 speed_cms_mag)
{
    if (!g_radar_working_mode || g_radar_play_state != RADAR_PLAY_STATE_ACTIVE || dt_ms == 0u)
    {
        // BLE_LOG_D("skip cache disp: work %d state %d dt_ms %d", g_radar_working_mode, g_radar_play_state, dt_ms);
        return;
    }
    if (g_radar_drop_first_disp_after_work)
    {
        BLE_LOG_D("dsip after work");
        g_radar_drop_first_disp_after_work = 0;
        return;
    }
    if (g_radar_sess_motion_ms <= 0xFFFFFFFFu - dt_ms)
    {
        g_radar_sess_motion_ms += dt_ms;
    }
    {
        unsigned long long add = (unsigned long long)speed_cms_mag * (unsigned long long)dt_ms;
        if (g_radar_sess_speed_dt_sum <= (unsigned long long)(-1) - add)
        {
            g_radar_sess_speed_dt_sum += add;
        }
    }
}

static void radar_play_records_reset_ram(void)
{
    g_radar_play_record_count          = 0;
    g_radar_play_record_next           = 0;
    g_radar_play_record_sector         = 0;
    g_radar_play_id_counter            = 0;
    g_radar_play_state                 = RADAR_PLAY_STATE_IDLE;
    g_radar_play_active_start          = 0;
    g_radar_play_active_id             = 0;
    g_radar_play_active_tz_q15         = 0;
    g_radar_play_active_result         = HUNT_RESULT_INCOMPLETE;
    g_radar_play_active_motion_sec     = 0;
    g_radar_play_active_avg_speed_cms  = 0;
    g_radar_sess_motion_ms             = 0;
    g_radar_sess_speed_dt_sum          = 0u;
    g_radar_last_speed_cms             = 0;
    g_radar_drop_first_disp_after_work = 0;
}

static void radar_play_records_save_to_flash(void)
{
    /* Records are appended individually. Kept as a compatibility no-op. */
}

static void radar_play_records_load_from_flash(void)
{
    radar_play_record_flash_t stored;
    u8 last_slot = 0;
    u8 found_last = 0;
    u8 max_id = 0;

    radar_play_records_reset_ram();
    for (u8 sector = 0; sector < RADAR_PLAY_RECORD_SECTOR_COUNT; sector++)
    {
        for (u8 slot = 0; slot < RADAR_TIME_MAX_RECORDS; slot++)
        {
            if (!radar_play_record_flash_read(sector, slot, &stored))
            {
                continue;
            }

            g_radar_play_record_count++;
            if (!found_last || stored.record_id >= max_id)
            {
                last_slot = slot;
                g_radar_play_record_sector = sector;
                found_last = 1;
            }
            if (stored.record_id > max_id)
            {
                max_id = stored.record_id;
            }
        }
    }

    g_radar_play_record_next = found_last ? (u8)(last_slot + 1) : 0;
    if (g_radar_play_record_next >= RADAR_TIME_MAX_RECORDS)
    {
        g_radar_play_record_next = 0;
        g_radar_play_record_sector = (u8)((g_radar_play_record_sector + 1) % RADAR_PLAY_RECORD_SECTOR_COUNT);
    }
    g_radar_play_id_counter = max_id;
    g_radar_play_state        = RADAR_PLAY_STATE_IDLE;
    g_radar_play_active_start = 0;
    g_radar_play_active_id    = 0;
}

static u8 radar_is_leap_year(u16 year)
{
    return (((year % 4) == 0 && (year % 100) != 0) || ((year % 400) == 0)) ? 1 : 0;
}

static u16 radar_days_in_year(u16 year)
{
    return radar_is_leap_year(year) ? 366 : 365;
}

static u8 radar_days_in_month(u16 year, u8 month)
{
    static const u8 days_by_month[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (month < 1 || month > 12)
    {
        return 30;
    }
    if (month == 2 && radar_is_leap_year(year))
    {
        return 29;
    }
    return days_by_month[month - 1];
}

static void radar_epoch_to_datetime(u32  epoch_sec,
                                    u16 *year,
                                    u8  *month,
                                    u8  *day,
                                    u8  *hour,
                                    u8  *minute,
                                    u8  *second)
{
    u32 days = epoch_sec / RADAR_TIME_SEC_PER_DAY;
    u32 rem  = epoch_sec % RADAR_TIME_SEC_PER_DAY;

    u16 y = 1970;
    while (days >= radar_days_in_year(y))
    {
        days -= radar_days_in_year(y);
        y++;
    }

    u8 m = 1;
    while (days >= radar_days_in_month(y, m))
    {
        days -= radar_days_in_month(y, m);
        m++;
    }

    if (year)
    {
        *year = y;
    }
    if (month)
    {
        *month = m;
    }
    if (day)
    {
        *day = (u8)(days + 1);
    }
    if (hour)
    {
        *hour = (u8)(rem / 3600u);
    }
    rem %= 3600u;
    if (minute)
    {
        *minute = (u8)(rem / 60u);
    }
    if (second)
    {
        *second = (u8)(rem % 60u);
    }
}

static u8 radar_play_record_push(u32 start_sec, u32 end_sec)
{
    (void)end_sec;
    g_radar_play_active_start   = start_sec;
    g_radar_play_active_tz_q15  = g_radar_time_tz_q15;
    g_radar_play_active_result  = HUNT_RESULT_INCOMPLETE;
    g_radar_play_active_motion_sec = 0;
    g_radar_play_active_avg_speed_cms = 0;
    g_radar_play_id_counter++;
    if (g_radar_play_id_counter == 0)
    {
        g_radar_play_id_counter = 1;
    }
    g_radar_play_active_id = g_radar_play_id_counter;
    return 0;
}

static inline u8 radar_play_record_is_complete(u32 end_sec)
{
    return (end_sec != RADAR_PLAY_END_ONGOING) ? 1 : 0;
}

static void radar_play_record_start(void)
{
    if (!g_radar_time_valid)
    {
        BLE_LOG_D("RADAR_RECORD start ignored: time invalid");
        return;
    }

    if (g_radar_play_state != RADAR_PLAY_STATE_ACTIVE)
    {
        g_radar_sess_motion_ms    = 0;
        g_radar_sess_speed_dt_sum = 0u;
        g_radar_play_state        = RADAR_PLAY_STATE_ACTIVE;
        g_radar_play_active_start = g_radar_time_sec;
        radar_play_record_push(g_radar_play_active_start, RADAR_PLAY_END_ONGOING);
        BLE_LOG_D("RADAR_RECORD start: id=%d start=%d tz=%d next_slot=%d count=%d",
                  g_radar_play_active_id,
                  g_radar_play_active_start,
                  g_radar_play_active_tz_q15,
                  g_radar_play_record_next,
                  g_radar_play_record_count);
        // gpio_write(GPIO_LED_WHITE, LED_ON_LEVEL);
    }
    else
    {
        // The active record is held in scalar RAM state until it is complete.
    }
}

static void radar_play_record_end(void)
{
    u32 end_sec;

    LOG_D("radar_play_record_end");
    if (!radar_flash_access_allowed())
    {
        g_radar_play_state = RADAR_PLAY_STATE_IDLE;
        return;
    }

    if (!g_radar_time_valid || g_radar_play_state != RADAR_PLAY_STATE_ACTIVE)
    {
        BLE_LOG_D("RADAR_RECORD end ignored: time_valid=%d state=%d",
                  g_radar_time_valid, g_radar_play_state);
        return;
    }
    radar_working_mode_set(0);

    app_radar_status_led_set(0);
    {
        u32                mot_ms  = g_radar_sess_motion_ms;
        u32                mot_sec = (mot_ms + 500u) / 1000u;
        u16                av      = 0;
        unsigned long long sum     = g_radar_sess_speed_dt_sum;
        if (mot_ms != 0u)
        {
            av = (u16)((sum + (unsigned long long)(mot_ms / 2u)) / (unsigned long long)mot_ms);
        }
        g_radar_play_active_motion_sec    = mot_sec;
        g_radar_play_active_avg_speed_cms = av;
    }
    g_radar_sess_motion_ms    = 0;
    g_radar_sess_speed_dt_sum = 0u;
    if (g_radar_play_active_result == HUNT_RESULT_COMPLETE ||
        g_radar_play_active_result == HUNT_RESULT_SUCCESS)
    {
        end_sec = g_radar_play_active_start + g_hunt_duration_s;
    }
    else
    {
        end_sec = g_radar_time_sec;
    }
    BLE_LOG_D("RADAR_RECORD end: id=%d start=%d end=%d result=%d motion=%d avg=%d next_slot=%d count=%d",
              g_radar_play_active_id,
              g_radar_play_active_start,
              end_sec,
              g_radar_play_active_result,
              g_cat_total_active_ms / 1000,
              g_radar_play_active_avg_speed_cms,
              g_radar_play_record_next,
              g_radar_play_record_count);
    // 电机运动时长 或 检测到目标运动时长过短，舍弃
    if ((end_sec - g_radar_play_active_start < RADAR_HOLD_ON_NO_MOTION_S - 1) || (g_cat_total_active_ms / 1000) < 10)
    {
        BLE_LOG_D("RADAR_RECORD end discarded: duration=%d threshold=%d",
                  end_sec - g_radar_play_active_start,
                  RADAR_HOLD_ON_NO_MOTION_S - 1);
        g_radar_play_state = RADAR_PLAY_STATE_IDLE;
        return;
    }

    if (g_radar_play_record_next >= RADAR_TIME_MAX_RECORDS)
    {
        g_radar_play_record_next = 0;
        g_radar_play_record_sector = (u8)((g_radar_play_record_sector + 1) % RADAR_PLAY_RECORD_SECTOR_COUNT);
        BLE_LOG_D("RADAR_FLASH advance sector: sector=%d addr=0x%x",
                  g_radar_play_record_sector,
                  RADAR_PLAY_RECORD_FLASH_ADDR +
                      ((u32)g_radar_play_record_sector * RADAR_PLAY_RECORD_SECTOR_SIZE));
        flash_erase_sector(RADAR_PLAY_RECORD_FLASH_ADDR +
                           ((u32)g_radar_play_record_sector * RADAR_PLAY_RECORD_SECTOR_SIZE));
    }
    if (!radar_play_record_flash_slot_erased(g_radar_play_record_sector,
                                             g_radar_play_record_next))
    {
        BLE_LOG_D("RADAR_FLASH erase sector for slot: sector=%d slot=%d addr=0x%x",
                  g_radar_play_record_sector,
                  g_radar_play_record_next,
                  RADAR_PLAY_RECORD_FLASH_ADDR +
                      ((u32)g_radar_play_record_sector * RADAR_PLAY_RECORD_SECTOR_SIZE));
        flash_erase_sector(RADAR_PLAY_RECORD_FLASH_ADDR +
                           ((u32)g_radar_play_record_sector * RADAR_PLAY_RECORD_SECTOR_SIZE));
    }
    radar_play_record_flash_t stored = {0};
    stored.magic = RADAR_PLAY_RECORD_FLASH_MAGIC;
    stored.start_sec = g_radar_play_active_start;
    stored.end_sec = end_sec;
    stored.motion_sec = g_cat_total_active_ms / 1000;
    stored.avg_speed_cms = g_radar_play_active_avg_speed_cms;
    stored.tz_q15 = g_radar_play_active_tz_q15;
    stored.hunt_result = g_radar_play_active_result;
    stored.record_id = g_radar_play_active_id;
    stored.crc = radar_boundary_crc32((const u8 *)&stored,
                                      offsetof(radar_play_record_flash_t, crc));
    if (!radar_play_record_flash_write(g_radar_play_record_sector,
                                       g_radar_play_record_next, &stored))
    {
        BLE_LOG_D("RADAR_RECORD end FAILED: Flash write failed id=%d slot=%d",
                  stored.record_id, g_radar_play_record_next);
        g_radar_play_state = RADAR_PLAY_STATE_IDLE;
        return;
    }
    g_radar_play_record_next++;
    g_radar_play_record_count++;
    BLE_LOG_D("RADAR_RECORD saved: id=%d slot=%d next_slot=%d count=%d",
              stored.record_id,
              g_radar_play_record_next - 1,
              g_radar_play_record_next,
              g_radar_play_record_count);

    g_radar_play_state = RADAR_PLAY_STATE_IDLE;
    app_ctrl_notify_play_record_changed();
}

void app_radar_set_time_from_epoch(u32 epoch_sec, s8 tz_q15)
{
    g_radar_time_sec         = epoch_sec;
    g_radar_time_tz_q15      = tz_q15;
    g_radar_time_tick_acc_us = 0;
    g_radar_time_last_tick   = clock_time();
    g_radar_time_valid       = 1;

    u16 year  = 0;
    u8  month = 0;
    u8  day   = 0;
    u8  hour  = 0;
    u8  min   = 0;
    u8  sec   = 0;
    radar_epoch_to_datetime(epoch_sec, &year, &month, &day, &hour, &min, &sec);

    BLE_LOG_D("epoch_sec: %d, tz_q15: %d", epoch_sec, tz_q15);
    BLE_LOG_D("datetime: %04d-%02d-%02d %02d:%02d:%02d", year, month, day, hour, min, sec);
}

void app_radar_on_time_tick(void)
{
    if (!g_radar_time_valid)
    {
        return;
    }

    u32 now_tick = clock_time();
    if (g_radar_time_last_tick == 0)
    {
        g_radar_time_last_tick = now_tick;
        return;
    }

    u32 elapsed_us         = (now_tick - g_radar_time_last_tick) >> 4;
    g_radar_time_last_tick = now_tick;

    g_radar_time_tick_acc_us += elapsed_us;
    while (g_radar_time_tick_acc_us >= 1000000u)
    {
        g_radar_time_tick_acc_us -= 1000000u;
        g_radar_time_sec++;
    }
    // g_radar_time_sec += g_radar_time_tick_acc_us / 1000000u;
    // g_radar_time_tick_acc_us %= 1000000u;
}

int app_radar_get_play_records(u32 *out_buf, u8 *tz_buf, u8 max_records)
{
    if (!out_buf || !tz_buf || max_records == 0)
    {
        return 0;
    }

    radar_play_record_flash_t stored;
    u8 count = 0;
    for (s16 sector_offset = RADAR_PLAY_RECORD_SECTOR_COUNT - 1;
         sector_offset >= 0 && count < max_records;
         sector_offset--)
    {
        u8 sector = (u8)((g_radar_play_record_sector + sector_offset) % RADAR_PLAY_RECORD_SECTOR_COUNT);
        for (s16 slot = RADAR_TIME_MAX_RECORDS - 1;
             slot >= 0 && count < max_records;
             slot--)
        {
            if (!radar_play_record_flash_read(sector, (u8)slot, &stored))
            {
                continue;
            }
            out_buf[count * 2] = stored.start_sec;
            out_buf[count * 2 + 1] = stored.end_sec;
            tz_buf[count] = (u8)stored.tz_q15;
            count++;
        }
    }
    return count;
}

int app_radar_get_complete_play_records(u32 *out_buf, u8 *tz_buf, u32 *motion_sec_out, u16 *avg_speed_cms_out, u8 max_records)
{

    if (!out_buf || !tz_buf || max_records == 0)
    {
        return 0;
    }

    radar_play_record_flash_t stored;
    u8 count = 0;
    for (s16 sector_offset = RADAR_PLAY_RECORD_SECTOR_COUNT - 1;
         sector_offset >= 0 && count < max_records;
         sector_offset--)
    {
        u8 sector = (u8)((g_radar_play_record_sector + sector_offset) % RADAR_PLAY_RECORD_SECTOR_COUNT);
        for (s16 slot = RADAR_TIME_MAX_RECORDS - 1;
             slot >= 0 && count < max_records;
             slot--)
        {
            if (!radar_play_record_flash_read(sector, (u8)slot, &stored) ||
                !radar_play_record_is_complete(stored.end_sec))
            {
                continue;
            }
            if (stored.end_sec <= stored.start_sec ||
                (stored.end_sec - stored.start_sec) < (RADAR_HOLD_ON_NO_MOTION_S - 1))
            {
                radar_play_record_flash_invalidate(sector, (u8)slot);
                continue;
            }
            out_buf[count * 2] = stored.start_sec;
            out_buf[count * 2 + 1] = stored.end_sec;
            tz_buf[count] = (u8)stored.tz_q15;
            if (motion_sec_out) motion_sec_out[count] = stored.motion_sec;
            if (avg_speed_cms_out) avg_speed_cms_out[count] = stored.avg_speed_cms;
            count++;
        }
    }
    return count;
}

u8 app_radar_has_complete_play_records(void)
{
    radar_play_record_flash_t stored;
    for (u8 sector = 0; sector < RADAR_PLAY_RECORD_SECTOR_COUNT; sector++)
    {
        for (u8 slot = 0; slot < RADAR_TIME_MAX_RECORDS; slot++)
        {
            if (radar_play_record_flash_read(sector, slot, &stored) &&
                radar_play_record_is_complete(stored.end_sec))
            {
                return 1;
            }
        }
    }

    return 0;
}

void app_radar_clear_complete_play_records(void)
{
    radar_play_record_flash_t stored;
    for (u8 sector = 0; sector < RADAR_PLAY_RECORD_SECTOR_COUNT; sector++)
    {
        for (u8 slot = 0; slot < RADAR_TIME_MAX_RECORDS; slot++)
        {
            if (radar_play_record_flash_read(sector, slot, &stored) &&
                radar_play_record_is_complete(stored.end_sec))
            {
                radar_play_record_flash_invalidate(sector, slot);
            }
        }
    }
}
/**
 * @brief 删除指定 ID 的逗宠记录（从 Flash 中移除）。
 * @param record_id 要删除的记录 ID
 * @return 0=成功, -1=未找到
 */
int app_radar_delete_play_record_by_id(u8 record_id)
{
    radar_play_record_flash_t stored;
    for (u8 sector = 0; sector < RADAR_PLAY_RECORD_SECTOR_COUNT; sector++)
    {
        for (u8 slot = 0; slot < RADAR_TIME_MAX_RECORDS; slot++)
        {
            if (radar_play_record_flash_read(sector, slot, &stored) && stored.record_id == record_id)
            {
                radar_play_record_flash_invalidate(sector, slot);
                return 0;
            }
        }
    }
    return -1;
}
/**
 * @brief 查找 Flash 中最老的完整逗宠记录 ID。
 * @return 记录 ID，0=无完整记录（ID 从 1 开始，0 表示无效）
 */
u8 app_radar_find_oldest_complete_record_id(void)
{
    radar_play_record_flash_t stored;
    for (u8 sector_offset = 1; sector_offset <= RADAR_PLAY_RECORD_SECTOR_COUNT; sector_offset++)
    {
        u8 sector = (u8)((g_radar_play_record_sector + sector_offset) % RADAR_PLAY_RECORD_SECTOR_COUNT);
        for (u8 slot = 0; slot < RADAR_TIME_MAX_RECORDS; slot++)
        {
            if (radar_play_record_flash_read(sector, slot, &stored) &&
                radar_play_record_is_complete(stored.end_sec))
            {
                return stored.record_id;
            }
        }
    }
    return 0;
}
/**
 * @brief 按记录 ID 从 Flash 读取一条记录的数据。
 * @return 0=成功, -1=未找到
 */
int app_radar_get_record_data_by_id(u8 id, u32 *start_sec, u32 *end_sec, u32 *motion_sec, u16 *avg_speed, u8 *result)
{
    radar_play_record_flash_t stored;
    for (u8 sector = 0; sector < RADAR_PLAY_RECORD_SECTOR_COUNT; sector++)
    {
        for (u8 slot = 0; slot < RADAR_TIME_MAX_RECORDS; slot++)
        {
            if (radar_play_record_flash_read(sector, slot, &stored) && stored.record_id == id)
            {
                if (start_sec) *start_sec = stored.start_sec;
                if (end_sec) *end_sec = stored.end_sec;
                if (motion_sec) *motion_sec = stored.motion_sec;
                if (avg_speed) *avg_speed = stored.avg_speed_cms;
                if (result) *result = stored.hunt_result;
                return 0;
            }
        }
    }
    return -1;
}

u8 app_radar_is_install_height_set(void)
{
    return g_radar_install_height_set;
}

static int radar_install_height_load_from_flash(void)
{
    LOG_D("radar_install_height_load_from_flash");
    if (!radar_flash_access_allowed())
    {
        return 0;
    }
    radar_install_height_flash_t stored;
    flash_read_page(RADAR_INSTALL_HEIGHT_FLASH_ADDR, sizeof(stored), (u8 *)&stored);

    if (stored.magic != RADAR_INSTALL_HEIGHT_FLASH_MAGIC)
    {
        return 0;
    }

    u32 crc = radar_boundary_crc32((const u8 *)&stored, sizeof(stored) - sizeof(stored.crc));
    if (crc != stored.crc)
    {
        return 0;
    }

    if (stored.height_set)
    {
        g_radar_install_height_mm  = stored.height_mm;
        g_radar_install_height_set = 1;
    }

    return 1;
}

/**
 * 根据安装高度计算雷达最远识别距离：y = 3.5x - 0.3
 * x=高度(m), y=最远距离(m)。
 * 仅修正 outer_radius_mm，其他扇区参数保持不变。
 */
static void radar_sector_update_outer_from_height(void)
{
    float height_m = (float)g_radar_install_height_mm / 1000.0f;
    float outer_m  = 3.5f * height_m - 0.3f;

    s32 outer_mm = (s32)(outer_m * 1000.0f + 0.5f);
    if (outer_mm < (s32)g_radar_sector.inner_radius_mm + 100)
    {
        outer_mm = (s32)g_radar_sector.inner_radius_mm + 100;
    }
    if (outer_mm > 6000)
    {
        outer_mm = 6000;
    }

    g_radar_sector.outer_radius_mm = (u16)outer_mm;
    BLE_LOG_D("SECTOR: outer auto-calc from height %dmm -> %dmm (formula: 3.5*h-0.3)",
              g_radar_install_height_mm, outer_mm);
    radar_sector_update_derived();
}

static int radar_sector_load_from_flash(void)
{
    LOG_D("radar_sector_load_from_flash");
    if (!radar_flash_access_allowed())
    {
        return 0;
    }
    radar_sector_flash_t stored;
    flash_read_page(RADAR_BOUNDARY_FLASH_ADDR, sizeof(stored), (u8 *)&stored);

    if (stored.magic != RADAR_SECTOR_FLASH_MAGIC)
    {
        return 0;
    }

    u32 crc = radar_boundary_crc32((const u8 *)&stored, sizeof(stored) - sizeof(stored.crc));
    if (crc != stored.crc)
    {
        return 0;
    }

    g_radar_sector.center_x_mm       = stored.center_x_mm;
    g_radar_sector.center_y_mm       = stored.center_y_mm;
    g_radar_sector.inner_radius_mm   = stored.inner_radius_mm;
    g_radar_sector.outer_radius_mm   = stored.outer_radius_mm;
    g_radar_sector.angle_start_deg10 = RADAR_SECTOR_ANGLE_START_DEG10_DEFAULT;
    g_radar_sector.angle_end_deg10   = RADAR_SECTOR_ANGLE_END_DEG10_DEFAULT;

    radar_sector_update_derived();
    BLE_LOG_D("SECTOR: loaded from flash: outer=%dmm", g_radar_sector.outer_radius_mm);
    return 1;
}

static void radar_sector_save_to_flash(void)
{
    LOG_D("radar_sector_save_to_flash");
    if (!radar_flash_access_allowed())
    {
        return;
    }
    radar_sector_flash_t stored;
    stored.magic             = RADAR_SECTOR_FLASH_MAGIC;
    stored.center_x_mm       = g_radar_sector.center_x_mm;
    stored.center_y_mm       = g_radar_sector.center_y_mm;
    stored.inner_radius_mm   = g_radar_sector.inner_radius_mm;
    stored.outer_radius_mm   = g_radar_sector.outer_radius_mm;
    stored.angle_start_deg10 = RADAR_SECTOR_ANGLE_START_DEG10_DEFAULT;
    stored.angle_end_deg10   = RADAR_SECTOR_ANGLE_END_DEG10_DEFAULT;
    stored.crc = radar_boundary_crc32((const u8 *)&stored, sizeof(stored) - sizeof(stored.crc));

    flash_erase_sector(RADAR_BOUNDARY_FLASH_ADDR);
    flash_write_page(RADAR_BOUNDARY_FLASH_ADDR, sizeof(stored), (u8 *)&stored);
    BLE_LOG_D("SECTOR: saved to flash: outer=%dmm", g_radar_sector.outer_radius_mm);
}

void app_radar_clear_install_height_and_record_flash(void)
{
    LOG_D("app_radar_clear_install_height_and_record_flash");
    if (!radar_flash_access_allowed())
    {
        return;
    }
    g_radar_install_height_mm  = (s32)RADAR_INSTALL_HEIGHT_DEFAULT_MM;
    g_radar_install_height_set = 0;

    app_radar_reset_sector_default();

    radar_play_records_reset_ram();

    flash_erase_sector(RADAR_BOUNDARY_FLASH_ADDR);
    flash_erase_sector(RADAR_INSTALL_HEIGHT_FLASH_ADDR);
    for (u8 sector = 0; sector < RADAR_PLAY_RECORD_SECTOR_COUNT; sector++)
    {
        flash_erase_sector(RADAR_PLAY_RECORD_FLASH_ADDR +
                           ((u32)sector * RADAR_PLAY_RECORD_SECTOR_SIZE));
    }
    flash_erase_sector(RADAR_PREY_POINT_CFG_FLASH_ADDR);
}

void app_radar_init(void)
{
    // 默认先用扇区默认值
    app_radar_reset_sector_default();

    // 加载安装高度
    if (radar_install_height_load_from_flash())
    {
        LOG_D("radar_install_height_load_from_flash success: %d", g_radar_install_height_mm);
    }
    else
    {
        LOG_D("radar_install_height_load_from_flash failed");
        g_radar_install_height_set = 0;
    }

    // 从 flash 加载扇区参数；若不存在，则根据高度自动计算 outer
    if (radar_sector_load_from_flash())
    {
        LOG_D("radar_sector_load_from_flash success: outer=%d", g_radar_sector.outer_radius_mm);
    }
    else
    {
        LOG_D("radar_sector_load_from_flash failed, auto-calc from height");
        radar_sector_update_outer_from_height();
        radar_sector_save_to_flash();
    }

    radar_play_records_load_from_flash();
    radar_prey_point_cfg_load_from_flash();
}

void app_radar_point_to_pan_tilt(s32 x_mm, s32 y_mm, s32 height_mm, s16 *pan_deg10, s16 *tilt_deg10)
{
    // 根据x_mm和y_mm计算出pan_deg
    *pan_deg10 = (s16)(lookup_atan2((float)x_mm, (float)y_mm) * RAD_TO_DEG * 10.0f);
    // 根据x_mm和y_mm计算出r_mm
    s32 r_mm = app_radar_mysqrt_3(x_mm * x_mm + y_mm * y_mm);
    // 根据r_mm和h_mm计算出tilt_deg
    *tilt_deg10 = (s16)(lookup_atan2((float)r_mm, (float)height_mm) * RAD_TO_DEG * 10.0f) - 900;
}

float app_radar_mysqrt_3(float x)
{
    float xhalf = 0.5f * x;
    int   i     = *(int *)&x;

    if (!x)
        return 0;

    i = 0x5f375a86 - (i >> 1);
    x = *(float *)&i;
    x = x * (1.5f - xhalf * x * x);
    x = x * (1.5f - xhalf * x * x);
    x = x * (1.5f - xhalf * x * x);

    return 1 / x;
}

void RadarSessionStop(u8 reset)
{
    // StepMotor_StopAll();
    RadarMotionCacheReset();
    // radar_play_record_end();
    (void)reset;
}

u8 app_radar_is_working_mode(void)
{
    return g_radar_working_mode;
}

static void RadarSessionOnMotion(u32 now_tick)
{
    g_radar_last_motion_tick = now_tick;
    // 狩猎状态机负责在 HUNT_ACTIVE 入口调用 radar_play_record_start()
}

void app_radar_set_install_height_mm(s32 height_mm)
{
    LOG_D("app_radar_set_install_height_mm");
    if (!radar_flash_access_allowed())
    {
        return;
    }
    if (height_mm < 800)
    {
        height_mm = 800;
    }
    else if (height_mm > 2500)
    {
        height_mm = 2500;
    }

    g_radar_install_height_mm  = height_mm;
    g_radar_install_height_set = 1;
    hunt_prey_point_invalidate_xy();

    // 根据高度自动计算扇区 outer，并保存到 flash
    radar_sector_update_outer_from_height();
    radar_sector_save_to_flash();

    radar_install_height_flash_t stored;
    stored.magic      = RADAR_INSTALL_HEIGHT_FLASH_MAGIC;
    stored.height_mm  = g_radar_install_height_mm;
    stored.height_set = g_radar_install_height_set;
    stored.crc        = radar_boundary_crc32((const u8 *)&stored, sizeof(stored) - sizeof(stored.crc));

    flash_erase_sector(RADAR_INSTALL_HEIGHT_FLASH_ADDR);
    flash_write_page(RADAR_INSTALL_HEIGHT_FLASH_ADDR, sizeof(stored), (u8 *)&stored);

    // 高度更新成功后主动推送最新扇区到上位机
    app_ctrl_radar_dbg_send_boundary_quad_all();
}

void app_radar_get_install_height_mm(s32 *height_mm)
{
    if (!height_mm)
    {
        return;
    }

    *height_mm = g_radar_install_height_mm;
}

const radar_sector_region_t *app_radar_get_sector_region(void)
{
    return &g_radar_sector;
}

void app_radar_reset_sector_default(void)
{
    g_radar_sector.center_x_mm       = RADAR_SECTOR_CENTER_X_MM_DEFAULT;
    g_radar_sector.center_y_mm       = RADAR_SECTOR_CENTER_Y_MM_DEFAULT;
    g_radar_sector.inner_radius_mm   = RADAR_SECTOR_INNER_R_MM_DEFAULT;
    g_radar_sector.outer_radius_mm   = RADAR_SECTOR_OUTER_R_MM_DEFAULT;
    g_radar_sector.angle_start_deg10 = RADAR_SECTOR_ANGLE_START_DEG10_DEFAULT;
    g_radar_sector.angle_end_deg10   = RADAR_SECTOR_ANGLE_END_DEG10_DEFAULT;
    radar_sector_update_derived();
}


/** 云台偏移角度 (deg10)，远程可配置 */
// 1.8m  -90 -100
// 0.8m  -25 -75
_attribute_data_retention_ static s16 g_radar_pan_offset_deg10  = -50;
_attribute_data_retention_ static s16 g_radar_tilt_offset_deg10 = -50;

/** 设置云台水平和垂直偏移角度 (deg10)，范围 ±3000（±300°）。 */
void app_radar_set_pan_tilt_offset_deg10(s16 pan_offset, s16 tilt_offset)
{
    if (pan_offset < -3000)  pan_offset = -3000;
    if (pan_offset > 3000)   pan_offset = 3000;
    if (tilt_offset < -3000) tilt_offset = -3000;
    if (tilt_offset > 3000)  tilt_offset = 3000;
    g_radar_pan_offset_deg10  = pan_offset;
    g_radar_tilt_offset_deg10 = tilt_offset;
    BLE_LOG_D("PAN_TILT_OFFSET: pan=%d tilt=%d deg10", pan_offset, tilt_offset);
}

static s16 DecodeRadarSigned15(u8 low, u8 high)
{
    u16 raw = ((u16)high << 8) | low;
    s16 mag = (s16)(raw & 0x7FFF);

    if (raw & 0x8000)
    {
        return mag;
    }

    return (s16)(-mag);
}

static u32 RadarFastRand(void)
{
    radar_rand_seed = (radar_rand_seed * 1664525UL) + 1013904223UL;
    return radar_rand_seed;
}

static s32 RadarRandRangeI32(s32 min_v, s32 max_v)
{
    u32 span = (u32)(max_v - min_v + 1);
    return min_v + (s32)(RadarFastRand() % span);
}

static float RadarWrapAngle(float a)
{
    while (a > 3.1415926f)
        a -= 6.2831852f;
    while (a < -3.1415926f)
        a += 6.2831852f;
    return a;
}

/** 判断 angle 是否在 [start, end] 范围内（弧度，处理环绕） */
static u8 RadarAngleInRange(float angle, float start, float end)
{
    angle = RadarWrapAngle(angle);
    start = RadarWrapAngle(start);
    end   = RadarWrapAngle(end);
    if (start <= end)
    {
        return (angle >= start - 0.0001f && angle <= end + 0.0001f);
    }
    else
    {
        // 范围跨 ±π 环绕
        return (angle >= start - 0.0001f || angle <= end + 0.0001f);
    }
}

/**
 * 判断点是否在环形扇区内部。
 * 检查半径 ∈ [inner, outer] 且角度 ∈ [start, end]。
 */
static u8 RadarPointInsideSector(s32 x_mm, s32 y_mm)
{
    s32 dx = x_mm - (s32)g_radar_sector.center_x_mm;
    s32 dy = y_mm - (s32)g_radar_sector.center_y_mm;

    // 半径平方检查（使用缓存），给 2mm 容差避免三角函数查表误差把边界点误判
    u32 dist2 = (u32)(dx * dx) + (u32)(dy * dy);
    if (dist2 < g_radar_ri2 - 4 || dist2 > g_radar_ro2 + 4)
    {
        return 0;
    }

    // 角度检查（使用缓存）
    float angle_rad = RadarWrapAngle(lookup_atan2((float)dx, (float)dy));
    return RadarAngleInRange(angle_rad, g_radar_start_rad, g_radar_end_rad);
}

static float RadarAtan2Safe(float y, float x)
{
    return lookup_atan2(y, x);
}


/** 将角度夹到 [start, end] 范围内 */
static float RadarClampAngle(float angle, float start, float end)
{
    angle = RadarWrapAngle(angle);
    start = RadarWrapAngle(start);
    end   = RadarWrapAngle(end);
    if (RadarAngleInRange(angle, start, end))
        return angle;
    // 选择最近的边界
    float d_start = RadarWrapAngle(angle - start);
    float d_end   = RadarWrapAngle(angle - end);
    if (d_start < 0) d_start = -d_start;
    if (d_end < 0) d_end = -d_end;
    return (d_start <= d_end) ? start : end;
}

typedef struct
{
    float x;
    float y;
} radar_vec2f_t;

typedef enum
{
    RADAR_BOUNDARY_NONE = 0,       // 预测点未越界，不需要沿边界扫描
    RADAR_BOUNDARY_OUTER_LEFT,     // 外侧大圆弧的左半段：起始角 → 中间角
    RADAR_BOUNDARY_OUTER_RIGHT,    // 外侧大圆弧的右半段：中间角 → 终止角
    RADAR_BOUNDARY_INNER,          // 内侧小圆弧：起始角 → 终止角，不拆分
    RADAR_BOUNDARY_RADIAL_START,   // 起始角一侧的径向直线：内圆 → 外圆
    RADAR_BOUNDARY_RADIAL_END,     // 终止角一侧的径向直线：内圆 → 外圆
} radar_boundary_t;

static radar_vec2f_t RadarVec2(float x, float y)
{
    radar_vec2f_t v;
    v.x = x;
    v.y = y;
    return v;
}

static radar_vec2f_t RadarVecSub(radar_vec2f_t a, radar_vec2f_t b)
{
    return RadarVec2(a.x - b.x, a.y - b.y);
}

static radar_vec2f_t RadarVecAdd(radar_vec2f_t a, radar_vec2f_t b)
{
    return RadarVec2(a.x + b.x, a.y + b.y);
}

static radar_vec2f_t RadarVecMul(radar_vec2f_t a, float s)
{
    return RadarVec2(a.x * s, a.y * s);
}

static float RadarDot(radar_vec2f_t a, radar_vec2f_t b)
{
    return a.x * b.x + a.y * b.y;
}

static float RadarCross(radar_vec2f_t a, radar_vec2f_t b)
{
    return a.x * b.y - a.y * b.x;
}

static radar_vec2f_t RadarClosestPointOnSegment(radar_vec2f_t p, radar_vec2f_t a, radar_vec2f_t b)
{
    radar_vec2f_t ab    = RadarVecSub(b, a);
    float         denom = RadarDot(ab, ab);
    if (denom <= 0.000001f)
    {
        return a;
    }

    float t = RadarDot(RadarVecSub(p, a), ab) / denom;
    if (t < 0.0f)
    {
        t = 0.0f;
    }
    else if (t > 1.0f)
    {
        t = 1.0f;
    }
    return RadarVecAdd(a, RadarVecMul(ab, t));
}

static float RadarLen(radar_vec2f_t a)
{
    return app_radar_mysqrt_3(a.x * a.x + a.y * a.y);
}

static float RadarAngleSpanPositive(float start, float end)
{
    /*
     * 将角度跨度转换为 0～2π 的正数。
     * 例如 start=-60°、end=+60°，返回的跨度就是 120°。
     */
    float span = RadarWrapAngle(end - start);
    if (span < 0.0f)
    {
        span += 6.2831852f;
    }
    return span;
}

/* 原始雷达点外部处理策略 */
#define RADAR_RAW_OUTSIDE_DROP_DIST_MM 800.0f
#define RADAR_RAW_OUTSIDE_DROP_LIMIT   3
static _attribute_data_retention_ u8 g_radar_raw_outside_drop_cnt = 0;

/**
 * 预测点 end 在扇区外时，取与边界距离最近的点：
 * 1. 内外圆弧取 end 到圆心方向上的投影（仅在对应圆弧角度范围内有效）
 * 2. 两条径向边取 end 到边界线段的垂足（垂足超出线段时取端点）
 * 3. 在所有候选点中选择距离 end 最近的点
 */
static void RadarClampToNearestSectorBoundary(s32           start_x_mm,
                                               s32           start_y_mm,
                                               radar_vec2f_t v_step,
                                               s16          *out_x_mm,
                                               s16          *out_y_mm,
                                               radar_boundary_t *out_boundary)
{
    radar_vec2f_t center = RadarVec2((float)g_radar_sector.center_x_mm,
                                     (float)g_radar_sector.center_y_mm);
    radar_vec2f_t end = RadarVecAdd(RadarVec2((float)start_x_mm, (float)start_y_mm), v_step);

    if (RadarPointInsideSector((s32)end.x, (s32)end.y))
    {
        /* 没有越界，直接使用原预测点，并用 NONE 告诉调用者无需扫描边界。 */
        *out_x_mm = (s16)end.x;
        *out_y_mm = (s16)end.y;
        if (out_boundary)
        {
            *out_boundary = RADAR_BOUNDARY_NONE;
        }
        return;
    }

    float ri = (float)g_radar_sector.inner_radius_mm;
    float ro = (float)g_radar_sector.outer_radius_mm;
    radar_vec2f_t best = end;
    float best_dist2 = 3.402823466e+38F;
    radar_boundary_t best_boundary = RADAR_BOUNDARY_NONE;

    /* 圆弧上的最近点是 end 到圆心方向的径向投影。 */
    radar_vec2f_t from_center = RadarVecSub(end, center);
    float radius = RadarLen(from_center);
    if (radius > 0.000001f)
    {
        radar_vec2f_t unit = RadarVecMul(from_center, 1.0f / radius);
        float angle = RadarWrapAngle(lookup_atan2(unit.x, unit.y));
        if (RadarAngleInRange(angle, g_radar_start_rad, g_radar_end_rad))
        {
            radar_vec2f_t candidate = RadarVecAdd(center, RadarVecMul(unit, ro));
            float dx = candidate.x - end.x;
            float dy = candidate.y - end.y;
            best = candidate;
            best_dist2 = dx * dx + dy * dy;
            {
                /*
                 * 外弧较长，按扇区中间角拆成左右两段。
                 * pos 位于前半段时扫描左外弧，位于后半段时扫描右外弧。
                 */
                float span = RadarAngleSpanPositive(g_radar_start_rad, g_radar_end_rad);
                float pos = RadarAngleSpanPositive(g_radar_start_rad, angle);
                best_boundary = (pos <= span * 0.5f) ? RADAR_BOUNDARY_OUTER_LEFT
                                                     : RADAR_BOUNDARY_OUTER_RIGHT;
            }

            candidate = RadarVecAdd(center, RadarVecMul(unit, ri));
            dx = candidate.x - end.x;
            dy = candidate.y - end.y;
            if (dx * dx + dy * dy < best_dist2)
            {
                best = candidate;
                best_dist2 = dx * dx + dy * dy;
                best_boundary = RADAR_BOUNDARY_INNER;
            }
        }
    }

    /* 径向边是有限线段，垂足超出范围时自动落到对应端点。 */
    radar_vec2f_t inner_start = RadarVecAdd(center,
        RadarVec2(ri * g_radar_sin_start, ri * g_radar_cos_start));
    radar_vec2f_t outer_start = RadarVecAdd(center,
        RadarVec2(ro * g_radar_sin_start, ro * g_radar_cos_start));
    radar_vec2f_t inner_end = RadarVecAdd(center,
        RadarVec2(ri * g_radar_sin_end, ri * g_radar_cos_end));
    radar_vec2f_t outer_end = RadarVecAdd(center,
        RadarVec2(ro * g_radar_sin_end, ro * g_radar_cos_end));
    radar_vec2f_t candidates[2];
    candidates[0] = RadarClosestPointOnSegment(end, inner_start, outer_start);
    candidates[1] = RadarClosestPointOnSegment(end, inner_end, outer_end);

    for (u8 i = 0; i < 2; ++i)
    {
        float dx = candidates[i].x - end.x;
        float dy = candidates[i].y - end.y;
        float dist2 = dx * dx + dy * dy;
        if (dist2 < best_dist2)
        {
            best = candidates[i];
            best_dist2 = dist2;
            best_boundary = (i == 0) ? RADAR_BOUNDARY_RADIAL_START
                                     : RADAR_BOUNDARY_RADIAL_END;
        }
    }

    if (best.x > 32767.0f) best.x = 32767.0f;
    else if (best.x < -32768.0f) best.x = -32768.0f;
    if (best.y > 32767.0f) best.y = 32767.0f;
    else if (best.y < -32768.0f) best.y = -32768.0f;

    *out_x_mm = (s16)best.x;
    *out_y_mm = (s16)best.y;
    if (out_boundary)
    {
        *out_boundary = best_boundary;
    }
}

void app_radar_gimbal_track_task(void)
{
    StepMotor_GimbalTask();
}

#if (UI_STEP_MOTOR_ENABLE)
_attribute_data_retention_ static u32 g_radar_track_gimbal_interval_us = RADAR_TRACK_GIMBAL_INTERVAL_DEFAULT_US;

void app_radar_set_track_gimbal_interval_us(u32 interval_us)
{
    if (interval_us < STEP_MOTOR_MIN_INTERVAL_US_FASTEST)
    {
        interval_us = STEP_MOTOR_MIN_INTERVAL_US_FASTEST;
    }
    if (interval_us > 20000u)
    {
        interval_us = 20000u;
    }
    g_radar_track_gimbal_interval_us = interval_us;
}

/** 与蓝牙「移向限位」相同思路：固定步间隔 + 单一目标，电机顺滑跟随 */
#define M_PI     3.1415926
#define M_PI_3   (M_PI / 4.0f)
#define M_2_PI_3 (3.0f * M_PI / 4.0f)
u8 atest = 0;
static void RadarGimbalApplyTargetMm(s16 x_mm, s16 y_mm, float motion_rad)
{
    s16 pan_deg10  = 0;
    s16 tilt_deg10 = 0;

    app_radar_point_to_pan_tilt(x_mm, y_mm, g_radar_install_height_mm, &pan_deg10, &tilt_deg10);
    StepMotor_GimbalSetSpeedUs(g_radar_track_gimbal_interval_us);
    // 远程可配置偏移角度 (deg10)
    pan_deg10  += g_radar_pan_offset_deg10;
    // 如果方向为pi/3-2pi/3
    if (motion_rad > 0 && motion_rad < M_PI)
    {
        // 远
        // tilt_deg10 -= g_radar_tilt_offset_deg10 / 4;
    }else{
        // 近
        tilt_deg10 += g_radar_tilt_offset_deg10;
    }
    // if (atest)
    // {
    //     tilt_deg10 = -DEGx10(65);
    //     atest = 0;
    // }else{
    //     tilt_deg10 = -DEGx10(10);
    //     atest = 1;
    // }

    StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_PAN, pan_deg10);
    StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_TILT, tilt_deg10);
}
#else
void app_radar_set_track_gimbal_interval_us(u32 interval_us)
{
    (void)interval_us;
}
#endif

#if RADAR_TRACK_LEAD_ENABLE
static s32 RadarTrackLeadMmByHeight(s32 height_mm)
{
    if (height_mm <= RADAR_TRACK_HEIGHT_MM_MIN)
    {
        return RADAR_TRACK_LEAD_MM_MIN_HEIGHT;
    }
    if (height_mm >= RADAR_TRACK_HEIGHT_MM_MAX)
    {
        return RADAR_TRACK_LEAD_MM_MAX_HEIGHT;
    }

    return RADAR_TRACK_LEAD_MM_MIN_HEIGHT +
           (height_mm - RADAR_TRACK_HEIGHT_MM_MIN) *
           (RADAR_TRACK_LEAD_MM_MAX_HEIGHT - RADAR_TRACK_LEAD_MM_MIN_HEIGHT) /
           (RADAR_TRACK_HEIGHT_MM_MAX - RADAR_TRACK_HEIGHT_MM_MIN);
}

typedef struct
{
    u8               target_valid;   // 是否已经生成过一个静止目标点
    radar_boundary_t boundary;       // NONE=圆内随机；其他值=正在扫描对应边界
    u8               progress_10pct; // 当前边界进度：0～10 分别表示 0%～100%
    s8               direction;      // +1 向 100% 前进，-1 向 0% 返回
    s16              target_x_mm;    // 当前下发给云台的静止目标 X
    s16              target_y_mm;    // 当前下发给云台的静止目标 Y
} radar_stationary_track_t;

_attribute_data_retention_ static radar_stationary_track_t g_radar_stationary_track = {0};

static void RadarStationaryTrackReset(void)
{
    /* 目标重新运动后，清除上一次静止随机/边界扫描状态。 */
    memset(&g_radar_stationary_track, 0, sizeof(g_radar_stationary_track));
}

/**
 * 根据边界类型和扫描进度计算坐标。
 * progress_10pct=0 表示边界一端，10 表示另一端，中间每加 1 就移动 10%。
 *
 * 外弧被拆成左右两半；内弧以及左右径向线都按完整边界计算。
 */
static void RadarBoundaryPointAtProgress(radar_boundary_t boundary, u8 progress_10pct,
                                         s16 *out_x_mm, s16 *out_y_mm)
{
    /* 将整数进度 0～10 转换为浮点比例 0.0～1.0。 */
    float t = (float)progress_10pct / 10.0f;
    float ri = (float)g_radar_sector.inner_radius_mm;
    float ro = (float)g_radar_sector.outer_radius_mm;
    float x;
    float y;

    if (boundary == RADAR_BOUNDARY_RADIAL_START ||
        boundary == RADAR_BOUNDARY_RADIAL_END)
    {
        /*
         * 径向边的角度固定，只改变半径：
         * t=0 位于内圆端，t=1 位于外圆端。
         */
        float radius = ri + (ro - ri) * t;
        float sin_a = (boundary == RADAR_BOUNDARY_RADIAL_START) ? g_radar_sin_start
                                                                : g_radar_sin_end;
        float cos_a = (boundary == RADAR_BOUNDARY_RADIAL_START) ? g_radar_cos_start
                                                                : g_radar_cos_end;
        x = (float)g_radar_sector.center_x_mm + radius * sin_a;
        y = (float)g_radar_sector.center_y_mm + radius * cos_a;
    }
    else
    {
        /* 圆弧的半径固定，通过改变角度沿圆弧移动。默认处理完整内圆弧。 */
        float span = RadarAngleSpanPositive(g_radar_start_rad, g_radar_end_rad);
        float start = g_radar_start_rad;
        float end = g_radar_end_rad;
        float radius = ri;

        if (boundary == RADAR_BOUNDARY_OUTER_LEFT)
        {
            /* 外弧左半段：扇区起始角 → 扇区中间角。 */
            end = g_radar_start_rad + span * 0.5f;
            radius = ro;
        }
        else if (boundary == RADAR_BOUNDARY_OUTER_RIGHT)
        {
            /* 外弧右半段：扇区中间角 → 扇区终止角。 */
            start = g_radar_start_rad + span * 0.5f;
            end = g_radar_start_rad + span;
            radius = ro;
        }

        float angle = start + (end - start) * t;
        x = (float)g_radar_sector.center_x_mm + radius * lookup_sin(angle);
        y = (float)g_radar_sector.center_y_mm + radius * lookup_cos(angle);
    }

    *out_x_mm = (s16)x;
    *out_y_mm = (s16)y;
}

static void RadarStationaryBoundaryAdvance(void)
{
    /* 每次只推进一格，也就是整段边界长度的 10%。 */
    s16 next = (s16)g_radar_stationary_track.progress_10pct +
               (s16)g_radar_stationary_track.direction;

    if (next >= 10)
    {
        /* 到达 100% 端点后掉头，下一次开始往回扫描。 */
        next = 10;
        g_radar_stationary_track.direction = -1;
    }
    else if (next <= 0)
    {
        /* 回到 0% 端点后再次掉头，实现持续往返扫描。 */
        next = 0;
        g_radar_stationary_track.direction = 1;
    }
    g_radar_stationary_track.progress_10pct = (u8)next;
}

static u8 RadarStationaryTargetCanAdvance(void)
{
#if (UI_STEP_MOTOR_ENABLE)
    /*
     * 两轴中只要有一个还没有到达当前目标，就保持原目标不变。
     * 这样可避免约 19Hz 的雷达更新不断打断步进电机运动。
     */
    if (g_radar_stationary_track.target_valid &&
        (StepMotor_IsRunning(STEP_MOTOR_AXIS_PAN) ||
         StepMotor_IsRunning(STEP_MOTOR_AXIS_TILT)))
    {
        return 0;
    }
#endif
    return 1;
}

/**
 * 在 (proc_x, proc_y) 基础上沿 motion_rad 向前偏移 lead_mm（与既有预测点 sin(x)/cos(y) 约定一致），
 * 越界时投影到距离原始预测点最近的扇形边界点。
 */
static void RadarTrackComputeLeadMm(s16 proc_x, s16 proc_y, u8 motion_valid, u8 is_stationary,
                                    float motion_rad, s16 v_cm_s, s16 *out_x, s16 *out_y,
                                    radar_boundary_t *out_boundary)
{
    s16 v_abs;
    s32 lead_mm;
    s32 rand1_mm = 0;
    s32 rand2_mm = 0;
    float off_x = 0.0;
    float off_y = 0.0;

    *out_x = proc_x;
    *out_y = proc_y;
    if (out_boundary)
    {
        *out_boundary = RADAR_BOUNDARY_NONE;
    }


    lead_mm  = RadarTrackLeadMmByHeight(g_radar_install_height_mm);
    app_radar_set_track_gimbal_interval_us(RADAR_TRACK_GIMBAL_INTERVAL_DEFAULT_US);
    rand1_mm = RadarRandRangeI32(100, 500);
    rand2_mm = RadarRandRangeI32(100, 500);

    {
        off_x = (float)(lead_mm + rand1_mm) * lookup_sin(motion_rad);
        off_y = (float)(lead_mm + rand2_mm) * lookup_cos(motion_rad);

        s16           candidate_x     = 0;
        s16           candidate_y     = 0;

        /* 越界时取预测点在扇形边界上的最近投影点。 */
        radar_vec2f_t v_step = RadarVec2(off_x, off_y);
        RadarClampToNearestSectorBoundary((s32)proc_x, (s32)proc_y, v_step,
                                          &candidate_x, &candidate_y, out_boundary);
        // BLE_LOG_D("PREDDBG: clamp out=(%d,%d)", candidate_x, candidate_y);

        *out_x = candidate_x;
        *out_y = candidate_y;
    }
}

static void RadarTrackComputeStationaryMm(s16 proc_x, s16 proc_y, float motion_rad,
                                          s16 v_cm_s, s16 *out_x, s16 *out_y)
{
    /* 电机还在运动时重复返回缓存目标，不生成新随机点，也不推进边界进度。 */
    if (!RadarStationaryTargetCanAdvance())
    {
        *out_x = g_radar_stationary_track.target_x_mm;
        *out_y = g_radar_stationary_track.target_y_mm;
        return;
    }

    if (g_radar_stationary_track.boundary != RADAR_BOUNDARY_NONE)
    {
        /* 已经进入边界扫描：当前目标到达后，将扫描进度推进 10%。 */
        if (g_radar_stationary_track.target_valid)
        {
            RadarStationaryBoundaryAdvance();
        }
        RadarBoundaryPointAtProgress(g_radar_stationary_track.boundary,
                                     g_radar_stationary_track.progress_10pct,
                                     out_x, out_y);
    }
    else
    {
        /*
         * 尚未进入边界扫描，先运行原来的预测算法：
         * - 原预测点越界并被投影到边界：锁定该边界并开始扫描；
         * - 原预测点没有落到边界：改为在当前雷达点附近 500mm 圆内随机。
         */
        s16 predicted_x = proc_x;
        s16 predicted_y = proc_y;
        radar_boundary_t predicted_boundary = RADAR_BOUNDARY_NONE;

        RadarTrackComputeLeadMm(proc_x, proc_y, 0, 1, motion_rad, v_cm_s,
                                &predicted_x, &predicted_y, &predicted_boundary);
        if (predicted_boundary != RADAR_BOUNDARY_NONE)
        {
            /* 从选中边界的 0% 端点开始，之后按 10% 逐步扫描。 */
            g_radar_stationary_track.boundary = predicted_boundary;
            g_radar_stationary_track.progress_10pct = 0;
            g_radar_stationary_track.direction = 1;
            RadarBoundaryPointAtProgress(predicted_boundary, 0, out_x, out_y);
        }
        else
        {
            /*
             * 以当前雷达点 (proc_x, proc_y) 为圆心随机：
             * 半径 0～500mm，方向 0～359.9°。
             */
            s32 radius_mm = RadarRandRangeI32(0, 500);
            float angle = (float)RadarRandRangeI32(0, 3599) * DEG_TO_RAD_10;
            radar_vec2f_t random_step = RadarVec2((float)radius_mm * lookup_sin(angle),
                                                  (float)radius_mm * lookup_cos(angle));
            radar_boundary_t random_boundary = RADAR_BOUNDARY_NONE;

            RadarClampToNearestSectorBoundary((s32)proc_x, (s32)proc_y, random_step,
                                              out_x, out_y, &random_boundary);
            if (random_boundary != RADAR_BOUNDARY_NONE)
            {
                /*
                 * 随机点越界时，最近点投影函数会返回对应边界。
                 * 此时不重新随机，直接锁定该边界并从 0% 开始扫描。
                 */
                g_radar_stationary_track.boundary = random_boundary;
                g_radar_stationary_track.progress_10pct = 0;
                g_radar_stationary_track.direction = 1;
                RadarBoundaryPointAtProgress(random_boundary, 0, out_x, out_y);
            }
        }
    }

    /* 缓存本次目标；电机到达前，后续 19Hz 调用始终返回这个点。 */
    g_radar_stationary_track.target_x_mm = *out_x;
    g_radar_stationary_track.target_y_mm = *out_y;
    g_radar_stationary_track.target_valid = 1;
}
#endif /* RADAR_TRACK_LEAD_ENABLE */

static u32  tick_xy_mm = 0;
static float motion_rad = 0.0f;
#define debug_point 1
static u8 move_cnt = 0;
static u8 move_flag = 0;
static u32 move_cnt_window_tick = 0;



#define MEDIAN_FILTER_SIZE 19*3
u16 check_distance[MEDIAN_FILTER_SIZE];
/**
 * @brief 对 MEDIAN_FILTER_SIZE 个 u16 值进行中值滤波，返回中值
 *
 * @param input 指向包含 MEDIAN_FILTER_SIZE 个 u16 值的数组
 * @return 排序后的中值（第 10 个元素）
 */
u16 median_filter_19(const u16 *input)
{
    u16 temp[MEDIAN_FILTER_SIZE];
    int i, j;
    u16 key;

    /* 1. 拷贝输入数据到临时数组，避免修改原数组 */
    for (i = 0; i < MEDIAN_FILTER_SIZE; i++)
    {
        temp[i] = input[i];
    }

    /* 2. 插入排序（从小到大） */
    for (i = 1; i < MEDIAN_FILTER_SIZE; i++)
    {
        key = temp[i];
        j = i - 1;

        while (j >= 0 && temp[j] > key)
        {
            temp[j + 1] = temp[j];
            j--;
        }
        temp[j + 1] = key;
    }

    /* 3. MEDIAN_FILTER_SIZE 个元素，中值是第 MEDIAN_FILTER_SIZE/2 个*/
    return temp[MEDIAN_FILTER_SIZE / 2];   /* 19 / 2 = 9 */
}

/* 向数组加入新数据（滑动窗口，丢弃最旧） */
void push_check_distance(u16 new_val)
{
    for (int i = 0; i < MEDIAN_FILTER_SIZE - 1; i++) {
        check_distance[i] = check_distance[i + 1];
    }
    check_distance[MEDIAN_FILTER_SIZE - 1] = new_val;
}

static void ReportPredictionSerialized(u32 now_tick, s16 x_mm, s16 y_mm, s16 v_cm_s)
{
    s16   proc_x        = x_mm;
    s16   proc_y        = y_mm;
    s16   dx_mm         = 0;
    s16   dy_mm         = 0;
    float last_motion_rad = 0.0f;
    u8    motion_valid  = 0;
    u8    is_stationary = 1;
    u8    oldest        = 0;
    u8    newest        = 0;



    if (x_mm == 0 && y_mm == 0)
    {
        return;
    }

    if (app_factory_test_is_active())
    {
        // 0.5s打印一次
        if (tick_xy_mm == 0 || clock_time_exceed(tick_xy_mm, 1000000))
        {
            tick_xy_mm = clock_time();
            BLE_LOG_D("x = %d,  y = %d", x_mm, y_mm);
        }
        return;
    }
    // 测试程序不需要往下走了
    RadarMotionCachePush(now_tick, x_mm, y_mm);

    // Prefer direction derived from the 1s window edge points (oldest & newest)
    if (g_radar_pred.motion_cache_count >= 2)
    {
        oldest     = RadarMotionCacheIndexOldest();
        newest     = RadarMotionCacheIndexNewest();
        s16 dx_w   = (s16)(g_radar_motion_cache[newest].x_mm - g_radar_motion_cache[oldest].x_mm);
        s16 dy_w   = (s16)(g_radar_motion_cache[newest].y_mm - g_radar_motion_cache[oldest].y_mm);
        // dx_w*dx_w+dy_w*dy_w mm =200mm*200mm=40000mm
        u16 b_check_distance = dx_w * dx_w + dy_w * dy_w;
        push_check_distance(b_check_distance);
        u16 median_cd = median_filter_19(check_distance);
        // BLE_LOG_D("median_cd %d, dx %d, dy %d",median_cd,dx_w,dy_w);
        if (median_cd >= 14400 && move_flag == 0)
        {
            move_flag = 1;
            is_stationary = 0;
            motion_valid  = 1;
            RadarSessionOnMotion(now_tick);
        }else if (median_cd >= 3600 && move_flag == 1)
        {
            is_stationary = 0;
            motion_valid  = 1;
            RadarSessionOnMotion(now_tick);
        }
        last_motion_rad = lookup_atan2((float)dx_w, (float)dy_w);
        // if (motion_valid)
        if (b_check_distance > 14400)
        {
            motion_rad = last_motion_rad;
        }
        if (b_check_distance < 3600)
        {
            // 快速进入静止状态,不等滤波
            is_stationary = 1;
            motion_valid  = 0;
        }
        
    }
    else
    {
        return;
    }
    if (!move_flag)
    {
        return;
    }

    #if debug_point
        // 将原始坐标点和运动方向发送到上位机（用于 UI 显示）
        s16 motion_dir_deg10 = 0;
        if (motion_valid)
        {
            float d = motion_rad * (float)RAD_TO_DEG * 10.0f;
            if (d > 32767.0f)
            {
                d = 32767.0f;
            }
            else if (d < -32768.0f)
            {
                d = -32768.0f;
            }
            motion_dir_deg10 = (s16)d;
        }
        app_ctrl_radar_dbg_send_prev_raw(
            g_radar_motion_cache[oldest].x_mm, g_radar_motion_cache[oldest].y_mm,
            g_radar_motion_cache[newest].x_mm, g_radar_motion_cache[newest].y_mm,
            motion_valid, motion_dir_deg10);
    #endif

    /*
     * 运动时沿目标方向计算预测点；静止时执行局部随机或边界扫描。
     */
    {
        s16 track_x = proc_x;
        s16 track_y = proc_y;
#if RADAR_TRACK_LEAD_ENABLE
        if (motion_valid)
        {
            /* 目标正在运动：结束静止扫描，继续使用正常的运动预测算法。 */
            RadarStationaryTrackReset();
            RadarTrackComputeLeadMm(proc_x, proc_y, motion_valid, is_stationary,
                                    motion_rad, v_cm_s, &track_x, &track_y, 0);
        }
        else
        {
            /* 目标静止：在 500mm 圆内随机，越界后改为沿边界扫描。 */
            RadarTrackComputeStationaryMm(proc_x, proc_y, motion_rad, v_cm_s,
                                          &track_x, &track_y);
            app_radar_set_track_gimbal_interval_us(8000);
        }

        // BLE_LOG_D("PREDDBG: lead out=(%d,%d) inside=%d", track_x, track_y,RadarPointInsideSector((s32)track_x, (s32)track_y));
#else
        // RADAR_TRACK_LEAD_ENABLE=0 时 track=proc
#endif

        // 将计算后的预测点发送到上位机（idx=1 表示新序列起始）
        // 放在 hold_on_mode 检查之前，确保无论云台是否跟踪都发送
        #if debug_point
            app_ctrl_radar_dbg_send_predseq(1, track_x, track_y);
        #endif 

#if (UI_STEP_MOTOR_ENABLE)
        if (g_radar_hold_on_mode)
        {
            if (track_x == proc_x && track_y == proc_y)
            {
                // 不预测，直接跟踪目标点
                if (!RADAR_TRACK_LEAD_ENABLE && g_hunt_state == HUNT_STATE_ACTIVE)
                {
                    RadarGimbalApplyTargetMm(track_x, track_y, motion_rad);
                }
                // BLE_LOG_D("hold on, no motion, skip gimbal move");
                return;
            }
            else
            {
                if (g_hunt_state == HUNT_STATE_ACTIVE)
                {
                    /*
                     * 静止时保留当前随机目标直到两轴到位，避免每帧重算目标
                     * 导致电机始终追不上、实际移动距离很短。
                     */
                    if (motion_valid)
                    {
                        RadarGimbalApplyTargetMm(track_x, track_y, motion_rad);
                    }else{
                        if ((!StepMotor_IsRunning(STEP_MOTOR_AXIS_PAN) &&
                         !StepMotor_IsRunning(STEP_MOTOR_AXIS_TILT)))
                        {
                            RadarGimbalApplyTargetMm(track_x, track_y, motion_rad);
                        }
                    }
                }
            }
        }
#else
        (void)track_x;
        (void)track_y;
#endif
    }
}

#define RADAR_FPS_TEST 1
#if RADAR_FPS_TEST
static u32 radar_start_time = 0;
#endif

static void radar_uart_hw_drain_and_clear(void)
{
    unsigned char rx_cnt = reg_uart_buf_cnt & 0x0f;
    while (rx_cnt--)
    {
        (void)uart_ndma_read_byte();
    }
    uart_clear_parity_error();
}

static u8 g_radar_uart_inited = 0;

static void radar_uart_rx_state_reset(void)
{
    g_uart_ndma_rx_flag     = 0;
    g_uart_ndma_rx_byte_cnt = 0;
    memset((void *)g_uart_ndma_rx_byte, 0, sizeof(g_uart_ndma_rx_byte));
    uart_ndma_clear_rx_index();
    uart_ndma_clear_tx_index();
}
void app_radar_parse_and_report_frame(void)
{
    if (!g_radar_uart_inited)
    {
        return;
    }

    if (!g_radar_uart_warmup_done)
    {
        if (!clock_time_exceed(g_radar_uart_warmup_tick, RADAR_UART_WARMUP_US))
        {
            return;
        }

        radar_uart_rx_state_reset();
        radar_uart_hw_drain_and_clear();
        uart_irq_enable(1, 0);
        g_radar_uart_warmup_done = 1;
        return;
    }

    if (!g_uart_ndma_rx_flag)
    {
        return;
    }
    g_uart_ndma_rx_flag = 0;
#if RADAR_RX_IRQ_DEBUG
    g_radar_dbg_rx_flag_cleared_cnt++;
#endif
    // LOG_D("app_radar_parse_and_report_frame");

    if ((g_uart_ndma_rx_byte[0] != 0xAAU) || (g_uart_ndma_rx_byte[1] != 0xFFU) || (g_uart_ndma_rx_byte[2] != 0x03U) ||
        (g_uart_ndma_rx_byte[3] != 0x00U) || (g_uart_ndma_rx_byte[28] != 0x55U) || (g_uart_ndma_rx_byte[29] != 0xCCU))
    {
        LOG_D("radar frame invalid");
        return;
    }

    {
        u8  base  = 4;
        s16 x_mm  = DecodeRadarSigned15(g_uart_ndma_rx_byte[base + 0], g_uart_ndma_rx_byte[base + 1]);
        s16 y_mm  = DecodeRadarSigned15(g_uart_ndma_rx_byte[base + 2], g_uart_ndma_rx_byte[base + 3]);
        s16 v_cms = DecodeRadarSigned15(g_uart_ndma_rx_byte[base + 4], g_uart_ndma_rx_byte[base + 5]);

        radar_x_sum += x_mm;
        radar_y_sum += y_mm;
        radar_v_sum += v_cms;
        radar_sample_cnt++;

        if (radar_sample_cnt >= SAMPLE_COUNT)
        {
            // NOTE: preserves original behavior (uses bitshift, assumes SAMPLE_COUNT matches that logic)
            s16   x_avg      = (s16)(radar_x_sum >> (SAMPLE_COUNT >> 1));
            s16   y_avg      = (s16)(radar_y_sum >> (SAMPLE_COUNT >> 1));
            s16   v_avg      = (s16)(radar_v_sum >> (SAMPLE_COUNT >> 1));
            float proj_dist  = 0.0f;
            s16   x_in       = x_avg;
            s16   y_in       = y_avg;
            radar_x_sum      = 0;
            radar_y_sum      = 0;
            radar_v_sum      = 0;
            radar_sample_cnt = 0;

            g_radar_last_speed_cms = v_avg;
            // LOG_D("radar, x=%dmm y=%dmm v=%dcm/s", x_avg, y_avg, v_avg);
            u32 now_tick = clock_time();
            if (RadarSpeedAbs(v_avg) > RADAR_TARGET_MOVING_SPEED_THR_CMS)
            {
                // RadarSessionOnMotion(now_tick);
            }

            ReportPredictionSerialized(now_tick, x_in, y_in, v_avg);

#if RADAR_FPS_TEST
            // u32 current_time = clock_time() >> 4;
            // if (radar_start_time != 0)
            // {
            //     u32 dt = (current_time - radar_start_time);
            //     if (dt > 0)
            //     {
            //         u32 fps = 1000000 / dt;
            //         BLE_LOG_D("radar fps: %d", fps);
            //     }
            // }
            // radar_start_time = current_time;
#endif
        }
    }
}

u8 app_radar_has_recent_motion(u32 timeout_us)
{
    if (g_radar_last_motion_tick == 0)
    {
        return 0;
    }

    return clock_time_exceed(g_radar_last_motion_tick, timeout_us) ? 0 : 1;
}

void app_radar_set_enabled(u8 on)
{
    if (!on)
    {
        app_radar_power_state_reset();
        app_radar_power_switch(0);
        move_flag = 0;
        g_cat_total_active_ms = 0;
        memset(check_distance, 0, sizeof(check_distance));
        move_cnt = 0;
        move_cnt_window_tick = 0;
        g_hunt_state           = HUNT_STATE_OFF;
        g_hunt_completed       = 0;
        g_hunt_total_active_ms = 0;
        g_hunt_session_acc_ms  = 0;
        g_hunt_no_target_tick  = 0;
        g_hunt_prey_zone_tick  = 0;
    }
    else
    {
        app_radar_power_state_reset();
        g_hunt_state           = HUNT_STATE_IDLE;
        g_hunt_completed       = 0;
        g_hunt_total_active_ms = 0;
        g_hunt_session_acc_ms  = 0;
        g_hunt_no_target_tick  = 0;
        g_hunt_prey_zone_tick  = 0;
        g_hunt_success         = 0;
        g_hunt_acc_tick_last   = 0;
        g_hunt_sleep_end_tick  = 0;
        move_cnt = 0;
        move_cnt_window_tick = 0;
        app_radar_status_led_set(0);
        radar_working_mode_set(1);
        g_radar_hold_on_mode = 1;
        app_radar_power_switch(1);
    }
}

/* ========== 狩猎游戏辅助函数 ========== */

/** 将猎物点角度 (pan/tilt deg10) 转换为地面坐标 (x, y mm) */
static void hunt_prey_point_to_xy(s32 height_mm, s16 *out_x_mm, s16 *out_y_mm)
{
    if (!out_x_mm || !out_y_mm)
        return;
    if (g_prey_tilt_deg10 >= 0)
    {
        *out_x_mm = 0;
        *out_y_mm = 0;
        return;
    }
    s32 r1_mm = (s32)((float)height_mm * lookup_tan((900 + g_prey_tilt_deg10) * DEG_TO_RAD_10));
    s32 x_mm  = (s32)((float)r1_mm * lookup_sin(g_prey_pan_deg10 * DEG_TO_RAD_10));
    s32 y_mm  = (s32)((float)r1_mm * lookup_cos(g_prey_pan_deg10 * DEG_TO_RAD_10));
    if (x_mm > 32767)
        x_mm = 32767;
    else if (x_mm < -32768)
        x_mm = -32768;
    if (y_mm > 32767)
        y_mm = 32767;
    else if (y_mm < -32768)
        y_mm = -32768;
    *out_x_mm = (s16)x_mm;
    *out_y_mm = (s16)y_mm;
    BLE_LOG_D("prey point pan %d tilt %d -> x %d y %d", g_prey_pan_deg10, g_prey_tilt_deg10, *out_x_mm, *out_y_mm);
}

/** 检查最新的雷达目标位置是否在猎物点半径范围内 */
static u32 last_log_tick = 0;
static u8  hunt_is_target_near_prey_point(void)
{
    if (g_radar_pred.motion_cache_count == 0)
        return 0;

    u8  newest = RadarMotionCacheIndexNewest();
    s16 tx     = g_radar_motion_cache[newest].x_mm;
    s16 ty     = g_radar_motion_cache[newest].y_mm;

    s32 height_mm = g_radar_install_height_mm;
    if (height_mm <= 0)
        height_mm = 2500;

    if (!g_prey_xy_valid)
    {
        hunt_prey_point_to_xy(height_mm, &g_prey_px_mm, &g_prey_py_mm);
        g_prey_xy_valid = 1;
    }

    s32 dx = (s32)tx - (s32)g_prey_px_mm;
    s32 dy = (s32)ty - (s32)g_prey_py_mm;
    // 0.5s打印一次
    if (last_log_tick == 0 || clock_time_exceed(last_log_tick, 500000))
    {
        last_log_tick = clock_time();
        // 在目标点附近时或等到目标点时才打印，避免过多无关日志
        if (g_hunt_prey_zone_tick != 0 || g_hunt_state == HUNT_STATE_CELEBRATE)
            BLE_LOG_D("cur(%d,%d) per(%d,%d) dx %d dy %d T %d", tx, ty, g_prey_px_mm, g_prey_py_mm, dx, dy, HUNT_PREY_ZONE_RADIUS_MM);
    }

    return (dx < HUNT_PREY_ZONE_RADIUS_MM && dy < HUNT_PREY_ZONE_RADIUS_MM) ? 1 : 0;
}

/** 休眠超时后进入Idle */
static u32 hunt_sleep_duration_us(void)
{
    return (u32)g_hunt_sleep_duration_min * 60u * 1000000u;
}

/* ========== 狩猎游戏状态机主函数 ========== */
void app_radar_task_power_schedule(void)
{
    u32 now_tick = clock_time();

    // OFF ──(开机)──→ IDLE ──(检测到目标)──→ ACTIVE
    //                                      │
    //                 ┌────────────────────┼────────────────────┐
    //                 ↓                    ↓                    ↓
    //            STANDBY             PREY_ZONE_SLEEP     COMPLETE_MOVING
    //        (15s无目标,激光+        (15s在猎物点,           (移动到猎物点)
    //         电机关闭,雷达保持)      雷达+激光+电机关闭)        │
    //                 │              30s后→IDLE               ↓
    //                 │                                 CELEBRATE
    //                 └──(目标返回)──→ ACTIVE          (停留10秒,检查)
    //                                                     │
    //                                           ┌─────────┴────────┐
    //                                           ↓                  ↓
    //                                        SLEEP               IDLE
    //                                   (达成次数或累计        (继续等待)
    //                                    时长,重置计数)
    //                                       │
    //                                       └── 休眠到期 → IDLE
    switch (g_hunt_state)
    {

    /* -------- 关机 -------- */
    case HUNT_STATE_OFF:
        move_flag = 0;
        g_cat_total_active_ms = 0;
        memset(check_distance, 0, sizeof(check_distance));
        app_radar_power_switch(0);
        g_radar_hold_on_mode = 0;
        radar_working_mode_set(0);
        return;

    /* -------- 逗宠等待: radar on, 检测到目标后启动狩猎 -------- */
    case HUNT_STATE_IDLE: {
        if (!g_radar_power_on)
        {
            BLE_LOG_D("HUNT: IDLE -> power on radar");
            g_radar_hold_on_mode = 1;
            radar_working_mode_set(1);
            app_radar_power_switch(1);
            return;
        }
        g_radar_hold_on_mode = 1;
        // 检测到移动目标 → 开始狩猎
        if (move_flag)
        {
            BLE_LOG_D("HUNT: IDLE -> ACTIVE (target detected)");
            g_hunt_state          = HUNT_STATE_ACTIVE;
            g_hunt_session_acc_ms = 0;
            g_hunt_acc_tick_last  = now_tick;
            g_hunt_success        = 0;
            g_hunt_no_target_tick = 0;
            g_hunt_prey_zone_tick = 0;
            // 启动逗宠记录
            radar_working_mode_set(1);
            RadarSessionOnMotion(now_tick);
            radar_play_record_start();
            app_radar_status_led_set(1);
            // gpio_write(GPIO_LED_WHITE, LED_ON_LEVEL);
        }
        return;
    }

    /* -------- 狩猎中: 计时 + 跟踪 + 检测中断条件 -------- */
    case HUNT_STATE_ACTIVE: {
        if (!g_radar_power_on)
        {
            app_radar_power_switch(1);
        }
        g_radar_hold_on_mode = 1;

        /*
         * 累计当前 ACTIVE 的实际经过时间。
         * clock_time() 是 32 位 16MHz tick，直接用 clock_time_exceed() 判断
         * 600s 会在 us→tick 时溢出，因此长时长统一使用短间隔累计的毫秒值。
         */
        if (g_hunt_acc_tick_last)
        {
            u32 elapsed_us = (now_tick - g_hunt_acc_tick_last) >> 4;
            if (elapsed_us >= 1000000u)
            {
                u32 elapsed_ms = elapsed_us / 1000u;
                g_hunt_session_acc_ms += elapsed_ms;
                g_hunt_total_active_ms += elapsed_ms;
                g_cat_total_active_ms += elapsed_ms;
                g_hunt_acc_tick_last = now_tick;
                BLE_LOG_D("HUNT: active %ds/%ds total %ds",
                          g_hunt_session_acc_ms / 1000,
                          g_hunt_duration_s,
                          g_hunt_total_active_ms / 1000);
                BLE_LOG_D("last_motion %d", (g_radar_last_motion_tick / 1000000u) >> 4);
                // 调试的目标丢失累计时间打印
                if (g_hunt_no_target_tick != 0)
                {
                    if (g_cat_total_active_ms >= elapsed_ms)
                        g_cat_total_active_ms -= elapsed_ms;
                    else
                        g_cat_total_active_ms = 0;
                    BLE_LOG_D("HUNT: no target for %ds, total cat %d", ((now_tick - g_hunt_no_target_tick) / 1000000u) >> 4,
                     (g_cat_total_active_ms) / 1000);
                }
                // // 调试目标在猎物点附近累计时间打印
                // if (g_hunt_prey_zone_tick != 0)
                // {
                //     BLE_LOG_D("HUNT: target in prey zone for %ds", ((now_tick - g_hunt_prey_zone_tick) / 1000000u) >> 4);
                // }
            }
        }
        else
        {
            g_hunt_acc_tick_last = now_tick;
        }

        // 条件1: 1秒未检测到目标后开始计时，连续15s无目标 → 待机
        if (!app_radar_has_recent_motion(1000000))
        {
            if (g_hunt_no_target_tick == 0)
            {
                g_hunt_no_target_tick = now_tick;
                BLE_LOG_D("HUNT: no target detected, start timer %d", (g_hunt_no_target_tick / 1000000) >> 4);
            }
            else if (clock_time_exceed(g_hunt_no_target_tick, HUNT_NO_TARGET_TIMEOUT_US))
            {
                radar_play_record_end();  // 记录为未完成
                StepMotor_StopAll();
                app_radar_status_led_set(0);
                g_radar_hold_on_mode  = 0;
                g_hunt_state          = HUNT_STATE_STANDBY;
                move_flag = 0;
                memset(check_distance, 0, sizeof(check_distance));
                g_cat_total_active_ms = 0;
                g_hunt_no_target_tick = 0;
                g_hunt_prey_zone_tick = 0;
                BLE_LOG_D("HUNT: ACTIVE -> STANDBY (15s no target) total_ms %d", g_hunt_total_active_ms / 1000);
                return;
            }
        }
        else
        {
            g_hunt_no_target_tick = 0;
        }

        // 条件2: 连续15s目标在猎物点半径20cm内 → 30s休眠
        // if (hunt_is_target_near_prey_point())
        // {
        //     if (g_hunt_prey_zone_tick == 0)
        //     {
        //         g_hunt_prey_zone_tick = now_tick;
        //         BLE_LOG_D("HUNT: target in prey zone, start timer %d", (g_hunt_prey_zone_tick / 1000000) >> 4);
        //     }
        //     else if (clock_time_exceed(g_hunt_prey_zone_tick, HUNT_PREY_ZONE_TIMEOUT_US))
        //     {
        //         radar_play_record_end();  // 记录为未完成
        //         radar_working_mode_set(0);
        //         StepMotor_StopAll();
        //         app_radar_status_led_set(0);
        //         app_radar_power_switch(0);
        //         g_radar_hold_on_mode  = 0;
        //         g_hunt_state          = HUNT_STATE_PREY_ZONE_SLEEP;
        //         g_hunt_no_target_tick = 0;
        //         g_hunt_prey_zone_tick = 0;
        //         BLE_LOG_D("HUNT: ACTIVE -> PREY_ZONE_SLEEP (target in prey zone 15s) total_ms %d", g_hunt_total_active_ms / 1000);
        //         return;
        //     }
        // }
        // else
        // {
        //     g_hunt_prey_zone_tick = 0;
        // }

        // 条件3: 狩猎计时到达预设值(固定时长，不按猫运动的时长来判断) → 完成移动
        if (g_hunt_session_acc_ms >= (u32)g_hunt_duration_s * 1000u)
        {
            BLE_LOG_D("HUNT: ACTIVE -> COMPLETE_MOVING (timer %ds)", g_hunt_duration_s);
            BLE_LOG_D("HUNT: stop tracking and move to prey point");
            move_flag = 0;
            memset(check_distance, 0, sizeof(check_distance));
            radar_working_mode_set(0);
            StepMotor_StopAll();
            g_radar_hold_on_mode = 0;  // 停止雷达跟踪, 由云台移动到猎物点
            g_hunt_state         = HUNT_STATE_COMPLETE_MOVING;
            // 移动光斑到猎物点
            StepMotor_GimbalSetSpeedUs(8000);
            StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_PAN, (s32)g_prey_pan_deg10);
            StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_TILT, (s32)g_prey_tilt_deg10);
            app_radar_status_led_set(1);
            return;
        }

        // 条件4：总逗宠时长若达到预设值则直接进入休眠,
        // 目前不需要这个业务逻辑了，注释掉。
        // if (g_hunt_total_active_ms / 1000 >= (u32)g_hunt_duration_s * (u32)g_hunt_count)
        // {
        //     BLE_LOG_D("HUNT: ACTIVE -> SLEEP (total active %ds)", g_hunt_total_active_ms / 1000);
        //     radar_play_record_end();
        //     app_radar_power_switch(0);
        //     g_radar_hold_on_mode  = 0;
        //     g_hunt_state          = HUNT_STATE_SLEEP;
        //     g_hunt_sleep_end_tick = now_tick;
        // }

        return;
    }

    /* -------- 待机: 关闭激光+电机, 雷达保持, 检测到目标则恢复 -------- */
    case HUNT_STATE_STANDBY: {
        if (!g_radar_power_on)
            app_radar_power_switch(1);
        g_radar_hold_on_mode = 0;  // 不跟踪

        // 检测到目标 → 恢复狩猎
        if (move_flag)
        {
            BLE_LOG_D("HUNT: STANDBY -> ACTIVE (target returned)");
            g_hunt_session_acc_ms = 0;
            g_hunt_acc_tick_last  = now_tick;
            g_hunt_success        = 0;
            g_hunt_no_target_tick = 0;
            g_hunt_prey_zone_tick = 0;
            g_radar_hold_on_mode  = 1;
            g_hunt_state          = HUNT_STATE_ACTIVE;
            RadarSessionOnMotion(now_tick);
            radar_play_record_start();  // 启动新狩猎记录
            radar_working_mode_set(1);
            app_radar_status_led_set(1);
        }
        return;
    }

    /* -------- 30秒休眠 (目标在猎物点): 雷达+激光+电机关闭 -------- */
    case HUNT_STATE_PREY_ZONE_SLEEP: {
        move_flag = 0;
        g_cat_total_active_ms = 0;
        memset(check_distance, 0, sizeof(check_distance));
        if (g_hunt_prey_zone_tick == 0)
        {
            g_hunt_prey_zone_tick = now_tick;
        }
        app_radar_power_switch(0);
        g_radar_hold_on_mode = 0;
        app_radar_status_led_set(0);

        if (clock_time_exceed(g_hunt_prey_zone_tick, HUNT_PREY_ZONE_SLEEP_DUR_US))
        {
            BLE_LOG_D("HUNT: PREY_ZONE_SLEEP -> IDLE (30s up)");
            g_hunt_prey_zone_tick = 0;
            g_hunt_state          = HUNT_STATE_IDLE;
        }
        return;
    }

    /* -------- 移动到猎物点: 等待云台到达 -------- */
    case HUNT_STATE_COMPLETE_MOVING: {
        // 等待云台到达猎物点
        if (!StepMotor_IsRunning(STEP_MOTOR_AXIS_PAN) && !StepMotor_IsRunning(STEP_MOTOR_AXIS_TILT))
        {
            // s16 pan_cur  = (s16)StepMotor_GimbalGetCurrentDeg10(STEP_MOTOR_AXIS_PAN);
            // s16 tilt_cur = (s16)StepMotor_GimbalGetCurrentDeg10(STEP_MOTOR_AXIS_TILT);
            // if (abs(pan_cur - g_prey_pan_deg10) <= 10 && abs(tilt_cur - g_prey_tilt_deg10) <= 10)
            // {
            BLE_LOG_D("HUNT: COMPLETE_MOVING -> CELEBRATE (at prey point)");
            // StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_PAN, (s32)g_prey_pan_deg10);
            // StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_TILT, (s32)g_prey_tilt_deg10);
            g_hunt_celebration_tick = now_tick;
            g_hunt_success          = 0;
            /* Ignore advertisements seen before this capture window. */
            app_prey_ble_detect_clear();
            g_hunt_state            = HUNT_STATE_CELEBRATE;
            // }
        }
        return;
    }

    /* -------- 停留10秒: 检测猎物蓝牙广播 -------- */
    case HUNT_STATE_CELEBRATE: {
        app_radar_status_led_set(1);
        // 激光停在猎物点, 电机已停止
        StepMotor_StopAll();

        // // 检查目标是否进入猎物点半径20cm → 记录捕猎成功
        // if (!g_hunt_success && hunt_is_target_near_prey_point())
        // {
        //     g_hunt_success = 1;
        //     // 标记当前记录为成功
        //     g_radar_play_active_result = HUNT_RESULT_SUCCESS;
        //     BLE_LOG_D("HUNT: CELEBRATE -> SUCCESS! target entered prey zone");
        // }

        /* The scanner only latches WM_LT_TOY advertisements whose qualified-
         * vibration flag is set. */
        if (!g_hunt_success && app_prey_ble_is_detected())
        {
            g_hunt_success = 1;
            // 标记当前记录为成功
            g_radar_play_active_result = HUNT_RESULT_SUCCESS;
            BLE_LOG_D("HUNT: CELEBRATE -> SUCCESS! prey BLE detected");
        }

        // 10秒到 → 判定完成
        if (clock_time_exceed(g_hunt_celebration_tick, HUNT_CELEBRATION_DUR_US))
        {
            // 如果还没标记成功, 标记为完成(非成功)
            if (!g_hunt_success)
            {
                if (g_radar_play_active_result == HUNT_RESULT_INCOMPLETE)
                {
                    g_radar_play_active_result = HUNT_RESULT_COMPLETE;
                }
            }

            radar_play_record_end();

            g_hunt_completed++;
            BLE_LOG_D("HUNT: CELEBRATE done. completed=%d/%d, total_active=%ds/%ds",
                      g_hunt_completed,
                      g_hunt_count,
                      g_hunt_total_active_ms,
                      (u32)g_hunt_duration_s * (u32)g_hunt_count);
            app_radar_status_led_set(0);

            // 判断是否进入休眠
            if (g_hunt_completed >= g_hunt_count)
            {
                BLE_LOG_D("HUNT: CELEBRATE -> SLEEP (complete time limit reached)");
                app_radar_power_switch(0);
                g_radar_hold_on_mode  = 0;
                g_hunt_state          = HUNT_STATE_SLEEP;
                g_hunt_sleep_end_tick = now_tick;
            }
            else
            {
                BLE_LOG_D("HUNT: CELEBRATE -> IDLE");
                g_hunt_state = HUNT_STATE_IDLE;
            }
        }
        return;
    }

    /* -------- 休眠: 重置狩猎次数和累计时长, 到期后回到Idle -------- */
    case HUNT_STATE_SLEEP: {
        move_flag = 0;
        g_cat_total_active_ms = 0;
        memset(check_distance, 0, sizeof(check_distance));
        app_radar_power_switch(0);
        g_radar_hold_on_mode = 0;
        app_radar_status_led_set(0);

        if (clock_time_exceed(g_hunt_sleep_end_tick, hunt_sleep_duration_us()))
        {
            BLE_LOG_D("HUNT: SLEEP -> IDLE (sleep %dmin done)", g_hunt_sleep_duration_min);
            // 重置狩猎完成次数和累计游戏时长
            g_hunt_completed       = 0;
            g_hunt_total_active_ms = 0;
            g_hunt_state           = HUNT_STATE_IDLE;
        }
        return;
    }

    default:
        g_hunt_state = HUNT_STATE_IDLE;
        return;
    }
}

u8 app_radar_is_power_on(void)
{
    return g_radar_power_on;
}

void app_radar_uart_init(void)
{
    if (g_radar_uart_inited)
    {
        return;
    }
    g_radar_uart_inited = 1;

    gpio_write(LEIDA_SWITCH, 1);
    uart_gpio_set(GPIO_PD6, GPIO_PD5);
    uart_init_baudrate(256000, CLOCK_SYS_CLOCK_HZ, PARITY_NONE, STOP_BIT_ONE);
    uart_dma_enable(0, 0);
    uart_ndma_irq_triglevel(1, 0);

    radar_uart_rx_state_reset();
    radar_uart_hw_drain_and_clear();
    uart_irq_enable(0, 0);

    g_radar_uart_warmup_done = 0;
    g_radar_uart_warmup_tick = clock_time();
}

void app_radar_uart_deinit(void)
{
    if (!g_radar_uart_inited)
    {
        return;
    }
    g_radar_uart_inited = 0;

    uart_irq_enable(0, 0);
    radar_uart_rx_state_reset();
    radar_uart_hw_drain_and_clear();

    // 关闭雷达串口,将串口引脚设置为GPIO并拉低以降低断电后功耗
    gpio_write(LEIDA_SWITCH, 0);
    gpio_set_func(GPIO_PD6, AS_GPIO);
    gpio_set_func(GPIO_PD5, AS_GPIO);
    gpio_set_output_en(GPIO_PD6, 1);
    gpio_set_output_en(GPIO_PD5, 1);
    gpio_write(GPIO_PD6, 0);
    gpio_write(GPIO_PD5, 0);

    g_radar_uart_warmup_done = 0;
    g_radar_uart_warmup_tick = 0;
}

#if RADAR_RX_IRQ_DEBUG
extern u8 app_get_power_state(void);

void app_radar_debug_rx_poll(void)
{
    static u32 last_tick;
    static u32 snap_drain;
    static u32 snap_clr;
    static u32 snap_set;
    static u32 snap_irq;
    static u32 snap_asm;

    if (!last_tick)
    {
        last_tick = clock_time();
        return;
    }
    if (!clock_time_exceed(last_tick, 1000000u))
    {
        return;
    }
    last_tick = clock_time();

    u32 d_drain = g_radar_dbg_rx_drain_bytes - snap_drain;
    u32 d_clr   = g_radar_dbg_rx_flag_cleared_cnt - snap_clr;
    u32 d_set   = g_radar_dbg_rx_flag_set_cnt - snap_set;
    u32 d_irq   = g_radar_dbg_rx_uart_irq_cnt - snap_irq;
    u32 d_asm   = g_radar_dbg_rx_asm_bytes - snap_asm;
    snap_drain  = g_radar_dbg_rx_drain_bytes;
    snap_clr    = g_radar_dbg_rx_flag_cleared_cnt;
    snap_set    = g_radar_dbg_rx_flag_set_cnt;
    snap_irq    = g_radar_dbg_rx_uart_irq_cnt;
    snap_asm    = g_radar_dbg_rx_asm_bytes;

    u8 app_on     = app_get_power_state();
    u8 rad_on     = app_radar_is_power_on();
    u8 parse_gate = (app_on && rad_on) ? 1U : 0U;

    LOG_D(
        "radar_rx dbg/s: d_irq=%u d_asm=%u d_set=%u d_clr=%u d_drain=%u f=%u app=%u rad=%u gate=%u",
        (unsigned)d_irq,
        (unsigned)d_asm,
        (unsigned)d_set,
        (unsigned)d_clr,
        (unsigned)d_drain,
        (unsigned)g_uart_ndma_rx_flag,
        (unsigned)app_on,
        (unsigned)rad_on,
        (unsigned)parse_gate);

    if (d_drain > 0U && d_clr == 0U && g_uart_ndma_rx_flag)
    {
        LOG_D("radar_rx STUCK? drain without clr");
    }
    if (g_uart_ndma_rx_flag && !parse_gate)
    {
        LOG_D("radar_rx note: f=1 gate=0 (app/rad flags)");
    }
}
#else
void app_radar_debug_rx_poll(void)
{
}
#endif

/**
 * 按帧头 AA FF 03 00 重新对齐，避免丢字节/噪声后永远等不到「恰好 30 字节且尾为 55 CC」的旧逻辑死锁。
 * 收满 30 字节后仅校验帧尾；帧头已在同步阶段保证。
 */
static void radar_uart_ndma_rx_push_byte(u8 data)
{
    if (g_uart_ndma_rx_byte_cnt < 4)
    {
        if (g_uart_ndma_rx_byte_cnt == 0)
        {
            if (data == 0xAA)
            {
                g_uart_ndma_rx_byte[0]  = data;
                g_uart_ndma_rx_byte_cnt = 1;
            }
        }
        else if (g_uart_ndma_rx_byte_cnt == 1)
        {
            if (data == 0xFF)
            {
                g_uart_ndma_rx_byte[1]  = data;
                g_uart_ndma_rx_byte_cnt = 2;
            }
            else
            {
                g_uart_ndma_rx_byte_cnt = (data == 0xAA) ? 1 : 0;
                if (data == 0xAA)
                {
                    g_uart_ndma_rx_byte[0] = 0xAA;
                }
            }
        }
        else if (g_uart_ndma_rx_byte_cnt == 2)
        {
            if (data == 0x03)
            {
                g_uart_ndma_rx_byte[2]  = data;
                g_uart_ndma_rx_byte_cnt = 3;
            }
            else if (data == 0xAA)
            {
                g_uart_ndma_rx_byte[0]  = 0xAA;
                g_uart_ndma_rx_byte_cnt = 1;
            }
            else
            {
                g_uart_ndma_rx_byte_cnt = 0;
            }
        }
        else
        {
            if (data == 0x00)
            {
                g_uart_ndma_rx_byte[3]  = data;
                g_uart_ndma_rx_byte_cnt = 4;
            }
            else if (data == 0xAA)
            {
                g_uart_ndma_rx_byte[0]  = 0xAA;
                g_uart_ndma_rx_byte_cnt = 1;
            }
            else
            {
                g_uart_ndma_rx_byte_cnt = 0;
            }
        }
        return;
    }

    g_uart_ndma_rx_byte[g_uart_ndma_rx_byte_cnt++] = data;
    if (g_uart_ndma_rx_byte_cnt == RADAR_FRAME_LEN)
    {
        if (g_uart_ndma_rx_byte[RADAR_FRAME_LEN - 2] == 0x55 && g_uart_ndma_rx_byte[RADAR_FRAME_LEN - 1] == 0xCC)
        {
            g_uart_ndma_rx_flag = 1;
#if RADAR_RX_IRQ_DEBUG
            g_radar_dbg_rx_flag_set_cnt++;
#endif
        }
        g_uart_ndma_rx_byte_cnt = 0;
    }
}

void app_radar_uart_ndma_irq_proc(void)
{
    if (!uart_ndmairq_get())
    {
        return;
    }

#if RADAR_RX_IRQ_DEBUG
    g_radar_dbg_rx_uart_irq_cnt++;
#endif

    unsigned char rx_cnt = reg_uart_buf_cnt & 0x0f;

    if (g_uart_ndma_rx_flag)
    {
#if RADAR_RX_IRQ_DEBUG
        g_radar_dbg_rx_drain_irq_cnt++;
        g_radar_dbg_rx_drain_bytes += (u32)rx_cnt;
#endif
        while (rx_cnt--)
        {
            (void)uart_ndma_read_byte();
        }
        return;
    }

    while (rx_cnt--)
    {
#if RADAR_RX_IRQ_DEBUG
        g_radar_dbg_rx_asm_bytes++;
#endif
        radar_uart_ndma_rx_push_byte(uart_ndma_read_byte());
    }
}

/* ========== 狩猎游戏公开 API ========== */

u16 app_hunt_get_duration_s(void)
{
    return g_hunt_duration_s;
}

void app_hunt_set_duration_s(u16 s)
{
    if (s < 10)
        s = 10;
    if (s > 600)
        s = 600;
    g_hunt_duration_s = s;
}

u8 app_hunt_get_count(void)
{
    return g_hunt_count;
}

void app_hunt_set_count(u8 cnt)
{
    if (cnt < 1)
        cnt = 1;
    // 最大值: ceil(600 / 单次狩猎时长)
    u8 max_cnt = (u8)((600u + (u32)g_hunt_duration_s - 1u) / (u32)g_hunt_duration_s);
    if (cnt > max_cnt)
        cnt = max_cnt;
    g_hunt_count = cnt;
}

u8 app_hunt_get_sleep_duration_min(void)
{
    return g_hunt_sleep_duration_min;
}

void app_hunt_set_sleep_duration_min(u8 min)
{
    if (min < 1)
        min = 1;
    if (min > 20)
        min = 20;
    g_hunt_sleep_duration_min = min;
}

void app_hunt_get_prey_point_deg10(s16 *pan_deg10, s16 *tilt_deg10)
{
    if (pan_deg10)
        *pan_deg10 = g_prey_pan_deg10;
    if (tilt_deg10)
        *tilt_deg10 = g_prey_tilt_deg10;
}

void app_hunt_set_prey_point_deg10(s16 pan_deg10, s16 tilt_deg10)
{
    // 水平限制 ±60°
    if (pan_deg10 > GIMBAL_PAN_LIMIT_DEG10_POS)
        pan_deg10 = GIMBAL_PAN_LIMIT_DEG10_POS;
    if (pan_deg10 < GIMBAL_PAN_LIMIT_DEG10_NEG)
        pan_deg10 = GIMBAL_PAN_LIMIT_DEG10_NEG;
    // 俯仰限制 -10°~-80°
    if (tilt_deg10 > GIMBAL_TILT_LIMIT_DEG10_POS)
        tilt_deg10 = GIMBAL_TILT_LIMIT_DEG10_POS;
    if (tilt_deg10 < GIMBAL_TILT_LIMIT_DEG10_NEG)
        tilt_deg10 = GIMBAL_TILT_LIMIT_DEG10_NEG;
    g_prey_pan_deg10  = pan_deg10;
    g_prey_tilt_deg10 = tilt_deg10;
    hunt_prey_point_invalidate_xy();
    radar_prey_point_cfg_save_to_flash();
}

// 随机移动循环状态机
static u8  g_prey_random_active = 0;
static u8  g_prey_random_state  = 0;  // 0=IDLE, 1=MOVING, 2=WAITING
static u32 g_prey_random_tick   = 0;

#define PREY_RANDOM_WAIT_US 000000u  // 到达后停留 0.5s

void app_hunt_prey_random_move(void)
{
    // 水平角度（-60-60°）俯仰角（25°~35°）间随机移动
    s16 pan_deg10  = (s16)RadarRandRangeI32(DEGx10(-60), DEGx10(60));
    s16 tilt_deg10 = (s16)RadarRandRangeI32(200 - 900, 350 - 900);  // 20°-35°

#if (UI_STEP_MOTOR_ENABLE)
    StepMotor_GimbalSetSpeedUs(1200);
    StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_PAN, (s32)pan_deg10);
    StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_TILT, (s32)tilt_deg10);
#endif
}

void app_hunt_prey_random_set_active(u8 active)
{
    if (active)
    {
        g_prey_random_active = 1;
        g_prey_random_state  = 0;  // IDLE → task will trigger first move
        g_prey_random_tick   = clock_time();
    }
    else
    {
        g_prey_random_active = 0;
        g_prey_random_state  = 0;
    }
}

void app_hunt_prey_save(u8 active)
{
    g_prey_random_active = 0;
    g_prey_random_state  = 0;
    hunt_prey_point_invalidate_xy();
    if (active)
    {
#if (UI_STEP_MOTOR_ENABLE)
        s16 pan  = (s16)StepMotor_GimbalGetCurrentDeg10(STEP_MOTOR_AXIS_PAN);
        s16 tilt = (s16)StepMotor_GimbalGetCurrentDeg10(STEP_MOTOR_AXIS_TILT);
        StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_PAN, (s32)pan);
        StepMotor_GimbalSetTargetDeg10(STEP_MOTOR_AXIS_TILT, (s32)tilt);
        app_hunt_set_prey_point_deg10(pan, tilt);
        StepMotor_StopAll();
        BLE_LOG_D("prey random stop, auto-save: pan=%d, tilt=%d", pan, tilt);
#endif
    }
}

u8 app_hunt_prey_random_is_active(void)
{
    return g_prey_random_active;
}

void app_hunt_prey_random_task(void)
{
    if (!g_prey_random_active)
    {
        return;
    }

    switch (g_prey_random_state)
    {
    case 0:  // IDLE — 启动第一次移动
        app_hunt_prey_random_move();
        g_prey_random_state = 1;
        break;

    case 1:  // MOVING — 检查电机是否到达目标
#if (UI_STEP_MOTOR_ENABLE)
        if (!StepMotor_IsRunning(STEP_MOTOR_AXIS_PAN) && !StepMotor_IsRunning(STEP_MOTOR_AXIS_TILT))
        {
            g_prey_random_tick  = clock_time();
            g_prey_random_state = 2;
        }
#endif
        break;

    case 2:  // WAITING — 停留 PREY_RANDOM_WAIT_US 后继续下一随机点
        if (clock_time_exceed(g_prey_random_tick, PREY_RANDOM_WAIT_US))
        {
            app_hunt_prey_random_move();
            g_prey_random_state = 1;
        }
        break;
    }
}

u8 app_hunt_is_hunting(void)
{
    return (g_hunt_state == HUNT_STATE_ACTIVE ||
            g_hunt_state == HUNT_STATE_CELEBRATE ||
            g_hunt_state == HUNT_STATE_COMPLETE_MOVING)
               ? 1
               : 0;
}

u8 app_hunt_is_standby(void)
{
    return (g_hunt_state == HUNT_STATE_STANDBY ||
            g_hunt_state == HUNT_STATE_IDLE)
               ? 1
               : 0;
}

u8 app_hunt_is_sleeping(void)
{
    return (g_hunt_state == HUNT_STATE_SLEEP || g_hunt_state == HUNT_STATE_PREY_ZONE_SLEEP) ? 1 : 0;
}

#endif /* UI_RADAR_ENABLE */
