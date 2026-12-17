/********************************************************************************************************
 * @file    app_ctrl.h
 *
 * @brief   Application control protocol header (generic business logic over custom BLE service)
 *
 *******************************************************************************************************/
#ifndef APP_CTRL_H_
#define APP_CTRL_H_

#include "tl_common.h"
#include "app_config.h"
#include "printf.h"
#include <string.h>

/**
 * @brief   Control protocol basic definitions
 */

// Protocol version
#define CTRL_PROTO_VERSION               0x01

// Message types
enum{
    CTRL_MSG_TYPE_CMD   = 0x01,
    CTRL_MSG_TYPE_RSP   = 0x02,
    CTRL_MSG_TYPE_EVENT = 0x03,
};

// Command IDs (can be extended freely)
enum{
    CTRL_CMD_POWER_CTRL = 0x12,   // power on/off for auto play
    CTRL_CMD_STATUS_GET = 0x13,   // get device status (power/boundary/height)
    CTRL_CMD_BATTERY_TEMP_GET = 0x14,   // query and report latest battery temperature

    CTRL_CMD_MOTOR_CTRL      = 0x20,   // 2-axis motor control (target/speed/query/stop)
    CTRL_CMD_MOTOR_SET_ZERO  = 0x21,   // set motor logical zero (origin)
    CTRL_CMD_MOTOR_DIR_CTRL  = 0x22,   // direction control (up/down/left/right, optional speed, threshold notify)

    CTRL_CMD_TIME_SET        = 0x32,   // set device time (YYYY-MM-DD HH:MM:SS)
    CTRL_CMD_PLAY_RECORD_GET = 0x33,   // get play records (start/end time)
    CTRL_CMD_UID_GET         = 0x34,   // get flash UID (16 bytes, split into 2 responses)
    CTRL_CMD_PLAY_RECORD_DELETE = 0x35,   // delete a specific play record by ID
    /** Get latest WM_LT_TOY data. RSP: status,format,power,battery_low. */
    CTRL_CMD_VIB_DATA_GET        = 0x36,

    CTRL_CMD_RADAR_RESET_FLASH_CONFIG   = 0x56,   // reset radar install height and boundary in flash
    /** APP -> device: request boundary quad (device emits 4x EVENT sub BOUNDARY_PT); RSP status only */
    CTRL_CMD_RADAR_DEBUG_GET_BOUNDARY  = 0x57,
    /** APP -> device: set radar track gimbal step interval; payload u16 LE interval_us (µs) */
    CTRL_CMD_RADAR_TRACK_SPEED         = 0x58,
    
    // 新简化配置接口
    /** APP -> device: set gimbal pan/tilt offset (deg10, s16 LE) */
    CTRL_CMD_RADAR_PAN_OFFSET          = 0x51,
    /** APP -> device: set height (applied immediately) */
    CTRL_CMD_RADAR_CONFIG_SET_HEIGHT   = 0x50,

	CTRL_CMD_TEXT_CHUNK = 0x40,   // long text transfer in chunks

    /** APP -> device: get firmware version, 返回响应 payload[0..3]=APP_FIRMWARE_VERSION(u32 LE) */
    CTRL_CMD_FW_VERSION_GET           = 0x5B,
    /** 设备主动 EVENT: OTA 状态上报, payload[0]=status(0=空闲 1=更新中 2=成功 3=失败) */
    CTRL_CMD_OTA_STATUS_EVENT         = 0x5C,
    /** APP -> device: request a soft reboot (MCU reset). */
    CTRL_CMD_DEVICE_REBOOT            = 0x5A,
    CTRL_CMD_FACTORY_TEST_ENTER       = 0x5D,   // enter factory test mode / control test modules

    // 狩猎游戏设置
    /** 进入狩猎设置模式 */
    CTRL_CMD_HUNT_SETTINGS_ENTER      = 0x60,
    /** 退出狩猎设置模式; payload[0]=0 丢弃, =1 应用 */
    CTRL_CMD_HUNT_SETTINGS_EXIT       = 0x61,
    /** 猎物点随机移动循环; payload[0]=1 开始, =0 停止(自动保存) */
    CTRL_CMD_HUNT_PREY_RANDOM         = 0x62,
    /** 统一设置狩猎参数(时长/次数/休眠)；payload [1-2]=duration_s(u16 LE) [3]=count [4]=sleep_min */
    CTRL_CMD_HUNT_SETTINGS_SET        = 0x63,
    /** 获取当前狩猎设置；无 payload；RSP payload[0]=status [1-2]=duration_s(u16 LE) [3]=count [4]=sleep_min */
    CTRL_CMD_HUNT_SETTINGS_GET        = 0x64,
};

/** payload[0] for radar debug EVENTs (cmdId=0x57) */
enum{
    /** prev,raw 4xs16 + motion_valid(u8) + motion_dir_deg10(s16 LE), deg10=degrees*10, 0 if invalid -> 12 B */
    CTRL_RADAR_DBG_SUB_PREV_RAW = 0x01,
    CTRL_RADAR_DBG_SUB_PRED_STA = 0x02,   // ax,ay,bx,by (s16 LE) -> 9 B
    CTRL_RADAR_DBG_SUB_PREDSEQ  = 0x03,   // idx (u8), x,y (s16 LE) -> 6 B
    /** corner index 0..3, x_mm,y_mm (s16 LE, clamped from s32 in firmware) -> 6 B */
    CTRL_RADAR_DBG_SUB_BOUNDARY_PT = 0x04,
    /** 环形扇区参数 (sub=0x05): cx,cy,ri,ro,start_deg10,end_deg10 各 s16 LE -> 13 B */
    CTRL_RADAR_DBG_SUB_SECTOR = 0x05,
};

// Error codes for response payload[0]
enum{
    CTRL_STATUS_OK              = 0x00,
    CTRL_STATUS_LEN_ERROR       = 0x01,
    CTRL_STATUS_UNSUPPORTED_CMD = 0x02,
    CTRL_STATUS_PARAM_ERROR     = 0x03,
    CTRL_STATUS_INTERNAL_ERROR  = 0x04,
    CTRL_STATUS_REJECT_ERROR  = 0x05,
    CTRL_STATUS_NO_DATA       = 0x06,
};

// power ctrl reason field (RSP payload[2])
enum{
    CTRL_REASON_NONE        = 0x00,
    CTRL_REASON_LOW_BATTERY = 0x01,
    CTRL_REASON_POWER_ON_COOLDOWN_10S  = 0x02,  // 30s 冷却中，禁止开机
    CTRL_REASON_POWER_OFF_COOLDOWN_10S = 0x03,  // 30s 冷却中，禁止关机
    CTRL_REASON_BATTERY_TEMP_HIGH      = 0x04,  // 电池温度过高，禁止开机
    CTRL_REASON_BATTERY_TEMP_LOW       = 0x05,  // 电池温度过低，禁止开机
};

enum{
    CTRL_FACTORY_TEST_MODULE_RADAR = 0x01,
    CTRL_FACTORY_TEST_MODULE_MOTOR = 0x02,
    CTRL_FACTORY_TEST_MODULE_LASER = 0x03,
};

// ATT value max length for RX/TX.
// 受 MCU RAM 限制，此处仅支持单帧 20 字节（默认 MTU=23 时 ATT 有效负载为 20）。
#define CTRL_RX_MAX_LEN                 20
#define CTRL_TX_MAX_LEN                 20
// 每个 TEXT_CHUNK 分片内可携带的纯文本字节数（注意头+分片字段总长必须 ≤ 20）
#define CTRL_TEXT_CHUNK_DATA_MAX        10

// Global RX/TX buffers used by ATT layer & control layer
extern u8 g_ctrlRxBuf[CTRL_RX_MAX_LEN];
extern u8 g_ctrlTxBuf[CTRL_TX_MAX_LEN];


/**
 * @brief   Initialize control module
 */
void app_ctrl_init(void);
#if (BLE_OTA_SERVER_ENABLE)
void app_ctrl_print_ota_md5(void);
void app_ctrl_print_downloaded_ota_md5(void);
#endif

/**
 * @brief   Poll motor direction control limit and notify APP when reached
 */
void app_ctrl_motor_dir_task(void);

/**
 * @brief   Called by ATT write callback when CTRL_RX characteristic receives data
 *
 * @param[in] data - pointer to received data (already copied to g_ctrlRxBuf)
 * @param[in] len  - data length
 */
void app_ctrl_onRx(u8 *data, u16 len);
void app_ctrl_on_ble_connected(void);
void app_ctrl_notify_play_record_changed(void);
void app_ctrl_task(void);
void app_ctrl_radar_boundary_enter(void);

/**
 * @brief   Send one control frame to APP via CTRL_TX characteristic
 *
 * @param[in] msgType    - CTRL_MSG_TYPE_xxx
 * @param[in] cmdId      - CTRL_CMD_xxx
 * @param[in] seq        - sequence number
 * @param[in] payload    - payload buffer
 * @param[in] payloadLen - payload length
 *
 * @return 0: success, other: fail
 */
int app_ctrl_send(u8 msgType, u8 cmdId, u8 seq, u8 *payload, u16 payloadLen);

/**
 * @brief   Ctrl TX Notify 已开启时，上报 POWER_CTRL 开机失败（电池温度过高）
 */
void app_ctrl_notify_power_rejected_battery_temp_high(void);
void app_ctrl_notify_power_rejected_battery_temp_low(void);

/**
 * @brief   Send arbitrary bytes/text to PC visualizer via Ctrl TX notify (EVENT: CTRL_CMD_TEXT_CHUNK, 0x40).
 *          Best-effort: if not connected, the call returns without sending.
 */
void app_ctrl_text_send_bytes(const u8 *data, u16 len);

/**
 * @brief   Send log text to PC via dedicated Log TX characteristic (0x03 UUID).
 *          Best-effort: if not connected, the call returns without sending.
 */
void app_ctrl_log_send_bytes(const u8 *data, u16 len);

static inline void app_ctrl_log_send_str(const char *s)
{
    if (!s) return;
    app_ctrl_log_send_bytes((const u8 *)s, (u16)strlen(s));
}

static inline void app_ctrl_text_send_str(const char *s)
{
    if (!s)
    {
        return;
    }
    app_ctrl_text_send_bytes((const u8 *)s, (u16)strlen(s));
}

#if DEBUG_MODE
/**
 * @brief   Use this macro at LOG sites to send the formatted string to PC over BLE.
 *          It does NOT hook printf, and does NOT use FIFO buffering.
 *
 * @note    Buffer is limited (local stack). Long lines will be truncated.
 *          Payload is chunked internally to fit 20-byte ATT values.
 */
char _ble_log_buf[96];
#define BLE_LOG_D(fmt, ...)                                                                 \
    do                                                                                      \
    {                                                                                       \
        /* 注意：该宏可能在 BLE/ATT 回调上下文触发，回调栈较小。                                \
         * 之前使用栈上 96B buffer + sprintf，存在栈溢出导致“冷启动式重启”的风险。            \
         * 这里改为静态 buffer（非线程安全，但足够用于调试输出）。 */                         \
        tl_sprintf(_ble_log_buf, fmt "\r\n", ##__VA_ARGS__);                                \
        app_ctrl_log_send_bytes((const u8 *)_ble_log_buf, (u16)strlen(_ble_log_buf));       \
    } while (0)
#else
#define BLE_LOG_D(fmt, ...) ((void)0)
#endif
#if (UI_RADAR_ENABLE)
void app_ctrl_radar_dbg_send_prev_raw(s16 prev_x, s16 prev_y, s16 raw_x, s16 raw_y, u8 motion_valid, s16 motion_dir_deg10);
void app_ctrl_radar_dbg_send_pred_sta(s16 ax_mm, s16 ay_mm, s16 bx_mm, s16 by_mm);
void app_ctrl_radar_dbg_send_predseq(u8 idx, s16 x_mm, s16 y_mm);
void app_ctrl_radar_dbg_send_boundary_quad_all(void);
void app_ctrl_send_ota_status(u8 status);
void app_ctrl_status_notify_task(void);
#endif

u8 app_ctrl_is_setting_mode(void);


/**
 * @brief      this function is used to get the firmware version.
 * @param[in]  none
 * @return     none
 */
void app_get_firmware_version(void);

#endif /* APP_CTRL_H_ */
