#ifndef __WIFI_H
#define __WIFI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define WIFI_DEVICE_ID          1
#define WIFI_SSID               "Feagine_A03_2" //ÇæÓð¿Æ¼¼1
#define WIFI_PASSWORD           "Feagine666"
#define WIFI_SERVER_IP          "192.168.137.1"
#define WIFI_DISCOVERY_UDP_PORT 25310U
#define WIFI_CONTROL_TCP_PORT   25311U
#define WIFI_SERVER_PORT        WIFI_CONTROL_TCP_PORT
#define WIFI_DISCOVERY_TIMEOUT_MS 300U
#define WIFI_DISCOVERY_RETRY_COUNT 2U

#define WIFI_RX_DMA_SIZE        256U
#define WIFI_RX_LOG_SIZE        2048U
#define WIFI_PC_RX_QUEUE_SIZE   512U
#define WIFI_RECONNECT_INTERVAL_MS 1000U

typedef enum
{
    WIFI_STATUS_RESET = 0,
    WIFI_STATUS_UART_READY,
    WIFI_STATUS_WIFI_CONNECTED,
    WIFI_STATUS_TCP_CONNECTED,
    WIFI_STATUS_REGISTERED,
    WIFI_STATUS_ERROR
} Wifi_Status_t;

typedef enum
{
    WIFI_ERR_NONE = 0,
    WIFI_ERR_AT_TIMEOUT,
    WIFI_ERR_CWMODE,
    WIFI_ERR_CWJAP,
    WIFI_ERR_CIPMUX,
    WIFI_ERR_CIPSTART,
    WIFI_ERR_CIPSEND,
    WIFI_ERR_PAYLOAD_SEND,
    WIFI_ERR_CLOSED
} Wifi_Error_t;
typedef enum
{
    WIFI_DISCONNECT_REASON_NONE = 0,
    WIFI_DISCONNECT_REASON_MODULE_CLOSED,
    WIFI_DISCONNECT_REASON_CONTROL_STALE
} Wifi_DisconnectReason_t;

typedef enum
{
    WIFI_RX_TOKEN_NONE = 0,
    WIFI_RX_TOKEN_OK,
    WIFI_RX_TOKEN_ERROR,
    WIFI_RX_TOKEN_FAIL,
    WIFI_RX_TOKEN_BUSY,
    WIFI_RX_TOKEN_CLOSED,
    WIFI_RX_TOKEN_CONNECT,
    WIFI_RX_TOKEN_DISCONNECT,
    WIFI_RX_TOKEN_SEND_FAIL,
    WIFI_RX_TOKEN_PROMPT,
    WIFI_RX_TOKEN_READY,
    WIFI_RX_TOKEN_GOT_IP
} Wifi_RxToken_t;
typedef struct
{
    uint32_t ack_due_count;
    uint32_t ack_queue_ok_count;
    uint32_t tx_start_count;
    uint32_t tx_cplt_count;
    uint32_t tx_busy_count;
    uint32_t tx_fail_count;
    uint16_t tx_busy_ms;
    uint8_t last_hal_status;
    uint32_t rx_byte_count;
    uint32_t raw_parse_count;
    Wifi_DisconnectReason_t disconnect_reason;
    uint8_t connect_step;
    Wifi_Status_t status;
    Wifi_Error_t last_error;
    uint8_t connect_fail_step;
    Wifi_Error_t connect_fail_error;
    uint8_t last_cmd_step;
    Wifi_RxToken_t last_rx_token;
    uint32_t last_rx_tick;
    uint32_t last_raw_parse_tick;
    uint32_t last_control_pop_tick;
    uint32_t control_pop_count;
    uint8_t tcp_connected;
    uint8_t registered;
    uint8_t transparent_mode;
} WifiWatch_t;

typedef struct
{
    uint8_t valid;
    uint8_t checksum_ok;
    uint8_t cmd;
    uint8_t len;
    uint16_t frame_len;
    uint8_t frame[128];
    uint8_t payload[64];
    uint16_t value_count;
    int16_t raw_values[10];
    float values[10];
    float theta[3];
    float phi[3];
    uint8_t gripper;
    uint16_t rx_hz;
    uint32_t frame_count;
    uint32_t last_tick;
} Wifi_RxDecoded_t;

typedef struct
{
    UART_HandleTypeDef *huart;
    Wifi_Status_t status;
    Wifi_Error_t last_error;
    uint8_t device_id;
    uint8_t tcp_connected;
    uint8_t registered;

    uint32_t last_state_tick;
    uint32_t connect_try_count;
    uint8_t connect_step;
    uint8_t connect_fail_step;
    Wifi_Error_t connect_fail_error;
    uint32_t connect_fail_count;
    uint32_t last_reconnect_tick;
    uint32_t last_pc_seq;
    uint32_t expected_pc_seq;
    uint32_t pc_seq_error_count;
    uint8_t pc_seq_ok;
    uint8_t reconnect_pending;
    uint32_t reconnect_reset_count;
    uint8_t transparent_mode;
    uint32_t tcp_stale_count;
    uint16_t tcp_stale_age_ms;
    uint16_t uart_rx_event_hz;
    uint16_t uart_rx_bytes_hz;
    uint16_t uart_rx_last_size;
    uint16_t uart_rx_age_ms;
    uint32_t uart_rx_event_count;
    uint32_t uart_rx_byte_count;
    uint16_t pc_rx_hz;
    uint32_t pc_rx_total_count;
    uint16_t ctrl_input_hz;
    uint16_t ctrl_input_age_ms;
    uint32_t ctrl_input_count;
    uint16_t ctrl_call_hz;
    uint16_t ctrl_apply_hz;
    uint32_t ctrl_call_count;
    uint32_t ctrl_apply_count;
    uint32_t ctrl_no_data_count;
    uint32_t ctrl_no_new_count;
    uint32_t ctrl_missed_frame_count;
    uint32_t ctrl_blocked_count;
    uint16_t ctrl_queue_depth;
    uint32_t ctrl_queue_drop_count;
    uint16_t ctrl_popped_count;
    uint8_t ctrl_latest_used;
    uint32_t ctrl_last_frame_count;
    uint32_t ctrl_frame_gap;
    uint8_t ctrl_direct_mode;
    uint32_t ctrl_direct_apply_count;
    uint16_t ctrl_direct_apply_hz;
    uint8_t ctrl_has_new;
    uint8_t ctrl_applied;
    uint8_t ctrl_mode_ok;
    uint8_t motion_reached;
    uint8_t motion_stopped;
    uint16_t wifi_parse_dt_ms;
    uint32_t raw_parse_count;
    uint16_t raw_parse_age_ms;
    uint32_t raw_no_header_count;
    uint32_t raw_bad_frame_count;
    uint32_t raw_short_frame_count;
    uint32_t raw_log_overflow_count;
    uint16_t raw_log_len;
    uint8_t comm_only_mode;
    uint32_t ack_send_count;
    uint16_t ack_dt_ms;
    uint16_t ctrl_dt_ms;
    uint8_t ctrl_target_changed;
    uint8_t ctrl_smooth_changed;
    uint16_t ctrl_motor_cmd_changed_mask;
    uint16_t ctrl_motor_moving_mask;
    uint8_t ctrl_stop_reason;
    char ssid[32];
    char server_ip[24];
    uint16_t server_port;
    Wifi_RxDecoded_t rx;
} Wifi_t;

extern Wifi_t Wifi;
extern WifiWatch_t WifiWatch;

void Wifi_Init(UART_HandleTypeDef *huart);
void Wifi_Task(void);
void Wifi_BackgroundTask(void);
void Wifi_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);
void Wifi_TxCpltCallback(UART_HandleTypeDef *huart);
uint8_t Wifi_PopControlFrame(Wifi_RxDecoded_t *out);

Wifi_Status_t Wifi_GetStatus(void);
uint8_t Wifi_IsTcpConnected(void);
uint8_t Wifi_SendToPc(const char *payload);

#ifdef __cplusplus
}
#endif

#endif
