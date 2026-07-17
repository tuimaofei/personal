#include "wifi.h"

#ifdef BOOTLOADER_A03_TARGET

Wifi_t Wifi;
WifiWatch_t WifiWatch;

void Wifi_Init(UART_HandleTypeDef *huart)
{
    (void)huart;
}

void Wifi_Task(void)
{
}

void Wifi_BackgroundTask(void)
{
}

void Wifi_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    (void)huart;
    (void)size;
}

void Wifi_TxCpltCallback(UART_HandleTypeDef *huart)
{
    (void)huart;
}

uint8_t Wifi_PopControlFrame(Wifi_RxDecoded_t *out)
{
    (void)out;
    return 0U;
}

Wifi_Status_t Wifi_GetStatus(void)
{
    return WIFI_STATUS_RESET;
}

uint8_t Wifi_IsTcpConnected(void)
{
    return 0U;
}

uint8_t Wifi_SendToPc(const char *payload)
{
    (void)payload;
    return 0U;
}

#else

#include "control_frame_buffer.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

#define WIFI_ACK_INTERVAL_MS 500U
#define WIFI_RX_HZ_ZERO_TIMEOUT_MS 300U
#define WIFI_TCP_STALE_TIMEOUT_MS 3000U
#define WIFI_PC_FRAME_HEAD1 0xFFU
#define WIFI_PC_FRAME_HEAD2 0xFEU
#define WIFI_PC_FRAME_TAIL  0xFCU
#define WIFI_PC_FRAME_MIN_LEN 6U
#define WIFI_PC_CMD_ANGLE 0x01U
#define WIFI_PC_CMD_APP_INFO_QUERY 0x04U
#define WIFI_PC_CMD_FEEDBACK_CONFIG_QUERY 0x37U
#define WIFI_PC_CMD_APP_INFO_REPORT 0x87U
#define WIFI_PC_ANGLE_VALUE_SCALE 0.02f
#define WIFI_APP_INFO_STRING "model=Feagine-A03;version=0.1.0"
#define WIFI_FEEDBACK_CONFIG_DEFAULT 0xDDU
#define WIFI_STARTUP_WAIT_MS 1000U
#define WIFI_ESCAPE_GUARD_MS 1100U
#define WIFI_CIPSEND_BUSY_RETRY_MS 200U
#define WIFI_CIPSEND_BUSY_MAX_RETRY 5U
#define WIFI_TRANSPARENT_TX_TIMEOUT_MS 20U
#define WIFI_FW_TAG "405_0612_2"

typedef enum
{
    WIFI_STEP_WAIT_RETRY = 0,
    WIFI_STEP_STARTUP_WAIT,
    WIFI_STEP_AT,
    WIFI_STEP_FORCE_GUARD_BEFORE,
    WIFI_STEP_FORCE_SEND_ESCAPE,
    WIFI_STEP_FORCE_GUARD_AFTER,
    WIFI_STEP_ATE0,
    WIFI_STEP_CIPMODE_COMMAND,
    WIFI_STEP_CWMODE,
    WIFI_STEP_CWJAP_QUERY,
    WIFI_STEP_CWJAP,
    WIFI_STEP_CIPMUX,
    WIFI_STEP_CIPCLOSE_DISCOVERY,
    WIFI_STEP_DISCOVERY_START,
    WIFI_STEP_DISCOVERY_SEND_PROMPT,
    WIFI_STEP_DISCOVERY_SEND_PAYLOAD,
    WIFI_STEP_DISCOVERY_WAIT_PC,
    WIFI_STEP_CIPCLOSE_TCP,
    WIFI_STEP_TCP_START,
    WIFI_STEP_CIPMODE_TRANSPARENT,
    WIFI_STEP_CIPSEND_TRANSPARENT,
    WIFI_STEP_CIPSEND_BUSY_BACKOFF,
    WIFI_STEP_READY
} Wifi_Step_t;

#define WIFI_CONNECT_STEP_IDLE ((uint8_t)WIFI_STEP_READY)
#define WIFI_CONNECT_STEP_AT ((uint8_t)WIFI_STEP_AT)
#define WIFI_CONNECT_STEP_CWMODE ((uint8_t)WIFI_STEP_CWMODE)
#define WIFI_CONNECT_STEP_CWJAP ((uint8_t)WIFI_STEP_CWJAP)
#define WIFI_CONNECT_STEP_CIPMUX ((uint8_t)WIFI_STEP_CIPMUX)
#define WIFI_CONNECT_STEP_DISCOVER ((uint8_t)WIFI_STEP_DISCOVERY_START)
#define WIFI_CONNECT_STEP_CIPSTART ((uint8_t)WIFI_STEP_TCP_START)
#define WIFI_CONNECT_STEP_TRANSPARENT ((uint8_t)WIFI_STEP_CIPSEND_TRANSPARENT)
#define WIFI_CONNECT_STEP_REGISTER ((uint8_t)WIFI_STEP_READY)

typedef enum
{
    WIFI_WAIT_PENDING = 0,
    WIFI_WAIT_OK,
    WIFI_WAIT_FAIL
} Wifi_WaitResult_t;

typedef struct
{
    uint32_t seq;
    uint32_t err_count;
    uint16_t rx_count;
    uint16_t ok_count;
    uint8_t ok;
} Wifi_AckItem_t;

Wifi_t Wifi;
WifiWatch_t WifiWatch;

static uint8_t wifi_dma_rx_buf[WIFI_RX_DMA_SIZE];
static char wifi_rx_log[WIFI_RX_LOG_SIZE];
static volatile uint16_t wifi_rx_log_len;
static uint8_t wifi_tx_active_buf[448];
static uint8_t wifi_tx_pending_buf[448];
static volatile uint16_t wifi_tx_active_len;
static volatile uint16_t wifi_tx_pending_len;
static volatile uint8_t wifi_tx_busy;
static volatile uint32_t wifi_tx_start_tick;

static uint8_t pc_rx_queue[WIFI_PC_RX_QUEUE_SIZE];
static volatile uint16_t pc_rx_head;
static volatile uint16_t pc_rx_tail;
static Wifi_AckItem_t wifi_ack_latest;
static uint32_t wifi_last_ack_tick;
static uint32_t wifi_last_uart_rx_tick;
static uint32_t wifi_last_angle_tick;
static uint32_t wifi_last_raw_parse_tick;
static volatile uint8_t wifi_reconnect_reset_pending;
static volatile uint8_t wifi_tcp_stale_latched;
static uint8_t wifi_pc_reply_buf[96];
static volatile uint16_t wifi_pc_reply_len;
static volatile uint8_t wifi_pc_reply_pending;
static Wifi_RxDecoded_t wifi_latest_control_frame;
static volatile uint32_t wifi_latest_control_frame_seq;
static uint32_t wifi_last_consumed_control_frame_seq;
static Wifi_Step_t wifi_step;
static uint8_t wifi_waiting;
static uint8_t wifi_command_mode_retry;
static uint8_t wifi_discovery_retry;
static uint8_t wifi_cipsend_busy_retry;
static uint32_t wifi_connect_start_tick;
static uint32_t wifi_wait_start_tick;
static uint32_t wifi_wait_timeout_ms;
static const char *wifi_wait_ok;
static const char *wifi_wait_err;

static void wifi_start_dma_rx(void);
static void wifi_append_rx_log(const uint8_t *data, uint16_t len);
static void wifi_clear_rx_log(void);
static uint8_t wifi_rx_log_has(const char *pattern);
static uint8_t wifi_data_has_pattern(const uint8_t *data, uint16_t len, const char *pattern);
static void wifi_watch_record_rx_tokens(const uint8_t *data, uint16_t len);
static void wifi_watch_sync_link_state(void);
static Wifi_WaitResult_t wifi_wait_for_response(uint32_t now);
static Wifi_WaitResult_t wifi_run_cmd(const char *cmd, const char *ok, const char *err, uint32_t timeout_ms);
static Wifi_WaitResult_t wifi_run_payload(const char *payload, const char *ok, const char *err, uint32_t timeout_ms);
static Wifi_WaitResult_t wifi_run_wait(const char *ok, const char *err, uint32_t timeout_ms);
static uint8_t wifi_uart_init(UART_HandleTypeDef *huart);
static uint8_t wifi_uart_send_poll(const uint8_t *data, uint16_t len, uint32_t timeout_ms);
static uint8_t wifi_uart_send_dma_latest(const uint8_t *data, uint16_t len);
static void wifi_uart_tx_service(void);
static uint8_t wifi_send_payload(const char *payload);
static uint8_t wifi_send_payload_raw_line(const char *payload);
static void wifi_enter_step(Wifi_Step_t step, uint8_t clear_rx);
static void wifi_schedule_retry(uint32_t now);
static void wifi_mark_disconnected(uint32_t now);
static void wifi_process_connect_step(uint32_t now);
static uint8_t wifi_parse_pc_here(const uint8_t *data, uint16_t len, char *ip_buf, uint16_t ip_buf_size, uint16_t *port);
static void wifi_parse_ipd(void);
static void wifi_parse_raw_tcp(void);
static void wifi_record_raw_parse_burst(uint16_t parsed_frame_count);
static void wifi_update_uart_rx_diagnostics(uint16_t size);
static void wifi_update_control_input_diagnostics(void);
static uint16_t wifi_elapsed_ms_u16(uint32_t now, uint32_t then);
static void wifi_update_age_diagnostics(uint32_t now);
static void wifi_check_tcp_stale(uint32_t now);
static void wifi_handle_pc_payload(const uint8_t *payload, uint16_t len);
static uint8_t wifi_decode_pc_frame(const uint8_t *frame, uint16_t len);
static void wifi_control_delivery_push(const Wifi_RxDecoded_t *frame);
static uint8_t wifi_handle_pc_query_frame(void);
static uint8_t wifi_queue_pc_frame(uint8_t cmd, const uint8_t *payload, uint8_t len);
static void wifi_send_pending_pc_frame(void);
static int16_t wifi_read_int16_be(const uint8_t *data);
static uint8_t wifi_parse_pc_seq(const uint8_t *data, uint16_t len);
static void wifi_send_seq_ack(void);
static void wifi_update_ack_status(uint32_t seq, uint8_t ok, uint32_t err_count);
static void wifi_record_connect_fail(uint8_t step, Wifi_Error_t error);
static uint16_t wifi_read_pc_data(uint8_t *buf, uint16_t max_len);
static void pc_queue_push(const uint8_t *data, uint16_t len);
static void wifi_set_status(Wifi_Status_t status);
static void wifi_set_error(Wifi_Error_t error);

void Wifi_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return;
    }

    memset(&Wifi, 0, sizeof(Wifi));
    memset(&WifiWatch, 0, sizeof(WifiWatch));
    Wifi.huart = huart;
    Wifi.device_id = WIFI_DEVICE_ID;
    Wifi.server_port = WIFI_SERVER_PORT;
    strncpy(Wifi.ssid, WIFI_SSID, sizeof(Wifi.ssid) - 1U);
    strncpy(Wifi.server_ip, WIFI_SERVER_IP, sizeof(Wifi.server_ip) - 1U);
    wifi_set_status(WIFI_STATUS_RESET);
    wifi_set_error(WIFI_ERR_NONE);

    wifi_rx_log_len = 0U;
    wifi_tx_active_len = 0U;
    wifi_tx_pending_len = 0U;
    wifi_tx_busy = 0U;
    wifi_tx_start_tick = 0U;
    pc_rx_head = 0U;
    pc_rx_tail = 0U;
    memset(&wifi_ack_latest, 0, sizeof(wifi_ack_latest));
    wifi_ack_latest.ok = 1U;
    wifi_last_ack_tick = 0U;
    wifi_last_uart_rx_tick = 0U;
    wifi_last_angle_tick = 0U;
    wifi_last_raw_parse_tick = 0U;
    wifi_reconnect_reset_pending = 0U;
    wifi_tcp_stale_latched = 0U;
    wifi_pc_reply_len = 0U;
    wifi_pc_reply_pending = 0U;
    memset(&wifi_latest_control_frame, 0, sizeof(wifi_latest_control_frame));
    wifi_latest_control_frame_seq = 0U;
    wifi_last_consumed_control_frame_seq = 0U;
    wifi_waiting = 0U;
    wifi_command_mode_retry = 0U;
    wifi_discovery_retry = 0U;
    wifi_cipsend_busy_retry = 0U;
    wifi_connect_start_tick = HAL_GetTick();
    wifi_wait_start_tick = 0U;
    wifi_wait_timeout_ms = 0U;
    wifi_wait_ok = NULL;
    wifi_wait_err = NULL;
    memset(wifi_rx_log, 0, sizeof(wifi_rx_log));
    memset(wifi_tx_active_buf, 0, sizeof(wifi_tx_active_buf));
    memset(wifi_tx_pending_buf, 0, sizeof(wifi_tx_pending_buf));
    memset(pc_rx_queue, 0, sizeof(pc_rx_queue));
    memset(wifi_pc_reply_buf, 0, sizeof(wifi_pc_reply_buf));

    if (wifi_uart_init(Wifi.huart) == 0U) {
        wifi_set_status(WIFI_STATUS_ERROR);
        return;
    }
    wifi_start_dma_rx();
    wifi_set_status(WIFI_STATUS_UART_READY);
    Wifi.server_port = WIFI_CONTROL_TCP_PORT;
    wifi_enter_step(WIFI_STEP_STARTUP_WAIT, 1U);
}

void Wifi_Task(void)
{
    uint32_t now = HAL_GetTick();

    if (Wifi.transparent_mode != 0U) {
        if (wifi_rx_log_has("WIFI DISCONNECT") || wifi_rx_log_has("CLOSED") || wifi_rx_log_has("SEND FAIL")) {
            wifi_mark_disconnected(now);
            wifi_clear_rx_log();
        } else {
            wifi_parse_raw_tcp();
        }
    } else {
        wifi_parse_ipd();
    }
    wifi_update_age_diagnostics(now);
    wifi_check_tcp_stale(now);

    if ((Wifi_IsTcpConnected() == 0U || Wifi.registered == 0U) &&
        (wifi_step == WIFI_STEP_READY) &&
        ((now - Wifi.last_reconnect_tick) >= WIFI_RECONNECT_INTERVAL_MS)) {
        wifi_schedule_retry(now);
    }
}

void Wifi_BackgroundTask(void)
{
    uint32_t now = HAL_GetTick();

    wifi_process_connect_step(now);
    wifi_uart_tx_service();

    if ((Wifi.transparent_mode != 0U) &&
        (Wifi_IsTcpConnected() != 0U) &&
        ((wifi_last_ack_tick == 0U) || ((now - wifi_last_ack_tick) >= WIFI_ACK_INTERVAL_MS))) {
        wifi_send_seq_ack();
    }

    if (wifi_pc_reply_pending != 0U) {
        wifi_send_pending_pc_frame();
    }
}

void Wifi_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (Wifi.huart == NULL || huart == NULL || huart->Instance != Wifi.huart->Instance) {
        return;
    }

    wifi_update_uart_rx_diagnostics(size);
    WifiWatch.rx_byte_count += size;
    wifi_append_rx_log(wifi_dma_rx_buf, size);
    wifi_watch_record_rx_tokens(wifi_dma_rx_buf, size);
    wifi_start_dma_rx();
}

void Wifi_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (Wifi.huart == NULL || huart == NULL || huart->Instance != Wifi.huart->Instance) {
        return;
    }

    __disable_irq();
    wifi_tx_busy = 0U;
    wifi_tx_active_len = 0U;
    WifiWatch.tx_cplt_count++;
    WifiWatch.tx_busy_ms = wifi_elapsed_ms_u16(HAL_GetTick(), wifi_tx_start_tick);
    __enable_irq();
    wifi_uart_tx_service();
}

uint8_t Wifi_PopControlFrame(Wifi_RxDecoded_t *out)
{
    Wifi_RxDecoded_t frame;
    uint8_t has_frame = 0U;

    if (out == NULL) {
        return 0U;
    }

    __disable_irq();
    if (wifi_latest_control_frame_seq != wifi_last_consumed_control_frame_seq) {
        frame = wifi_latest_control_frame;
        wifi_last_consumed_control_frame_seq = wifi_latest_control_frame_seq;
        Wifi.rx = frame;
        Wifi.ctrl_queue_depth = 0U;
        Wifi.ctrl_popped_count++;
        Wifi.ctrl_latest_used = 1U;
        WifiWatch.last_control_pop_tick = HAL_GetTick();
        WifiWatch.control_pop_count++;
        has_frame = 1U;
    } else {
        Wifi.ctrl_queue_depth = 0U;
        Wifi.ctrl_latest_used = 0U;
    }
    __enable_irq();

    if (has_frame == 0U) {
        return 0U;
    }

    *out = frame;
    return 1U;
}

Wifi_Status_t Wifi_GetStatus(void)
{
    return Wifi.status;
}

uint8_t Wifi_IsTcpConnected(void)
{
    return Wifi.tcp_connected;
}

uint8_t Wifi_SendToPc(const char *payload)
{
    if (payload == NULL || payload[0] == '\0' || Wifi_IsTcpConnected() == 0U) {
        return 0U;
    }

    return wifi_send_payload(payload);
}

static uint16_t wifi_read_pc_data(uint8_t *buf, uint16_t max_len)
{
    uint16_t read_len = 0U;

    if (buf == NULL || max_len == 0U) {
        return 0U;
    }

    __disable_irq();
    while (pc_rx_head != pc_rx_tail && read_len < max_len) {
        buf[read_len++] = pc_rx_queue[pc_rx_head];
        pc_rx_head = (uint16_t)((pc_rx_head + 1U) % WIFI_PC_RX_QUEUE_SIZE);
    }
    __enable_irq();

    return read_len;
}

static void wifi_start_dma_rx(void)
{
    if (Wifi.huart == NULL) {
        return;
    }

    HAL_UARTEx_ReceiveToIdle_DMA(Wifi.huart, wifi_dma_rx_buf, WIFI_RX_DMA_SIZE);
    if (Wifi.huart->hdmarx != NULL) {
        __HAL_DMA_DISABLE_IT(Wifi.huart->hdmarx, DMA_IT_HT);
    }
}

static void wifi_append_rx_log(const uint8_t *data, uint16_t len)
{
    uint16_t copy_len;

    if (data == NULL || len == 0U) {
        return;
    }

    if (len >= (WIFI_RX_LOG_SIZE - 1U)) {
        data = &data[len - (WIFI_RX_LOG_SIZE - 2U)];
        len = WIFI_RX_LOG_SIZE - 2U;
    }

    if ((wifi_rx_log_len + len) >= (WIFI_RX_LOG_SIZE - 1U)) {
        Wifi.raw_log_overflow_count++;
        copy_len = WIFI_RX_LOG_SIZE / 2U;
        memmove(wifi_rx_log, &wifi_rx_log[wifi_rx_log_len - copy_len], copy_len);
        wifi_rx_log_len = copy_len;
    }

    memcpy(&wifi_rx_log[wifi_rx_log_len], data, len);
    wifi_rx_log_len = (uint16_t)(wifi_rx_log_len + len);
    wifi_rx_log[wifi_rx_log_len] = '\0';
    Wifi.raw_log_len = wifi_rx_log_len;
}

static void wifi_clear_rx_log(void)
{
    __disable_irq();
    wifi_rx_log_len = 0U;
    wifi_rx_log[0] = '\0';
    Wifi.raw_log_len = 0U;
    __enable_irq();
}

static uint8_t wifi_rx_log_has(const char *pattern)
{
    uint8_t found;

    if (pattern == NULL) {
        return 0U;
    }

    __disable_irq();
    found = (strstr(wifi_rx_log, pattern) != NULL) ? 1U : 0U;
    __enable_irq();

    return found;
}

static uint8_t wifi_data_has_pattern(const uint8_t *data, uint16_t len, const char *pattern)
{
    uint16_t pattern_len;
    uint16_t i;

    if (data == NULL || pattern == NULL || len == 0U) {
        return 0U;
    }

    pattern_len = (uint16_t)strlen(pattern);
    if (pattern_len == 0U || pattern_len > len) {
        return 0U;
    }

    for (i = 0U; i <= (uint16_t)(len - pattern_len); i++) {
        if (memcmp(&data[i], pattern, pattern_len) == 0) {
            return 1U;
        }
    }

    return 0U;
}

static void wifi_watch_record_rx_tokens(const uint8_t *data, uint16_t len)
{
    WifiWatch.last_rx_tick = HAL_GetTick();

    if (wifi_data_has_pattern(data, len, "SEND FAIL") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_SEND_FAIL;
    } else if (wifi_data_has_pattern(data, len, "WIFI DISCONNECT") != 0U ||
               wifi_data_has_pattern(data, len, "DISCONNECT") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_DISCONNECT;
    } else if (wifi_data_has_pattern(data, len, "CLOSED") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_CLOSED;
    } else if (wifi_data_has_pattern(data, len, "ERROR") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_ERROR;
    } else if (wifi_data_has_pattern(data, len, "busy") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_BUSY;
    } else if (wifi_data_has_pattern(data, len, "FAIL") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_FAIL;
    } else if (wifi_data_has_pattern(data, len, ">") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_PROMPT;
    } else if (wifi_data_has_pattern(data, len, "WIFI GOT IP") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_GOT_IP;
    } else if (wifi_data_has_pattern(data, len, "ready") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_READY;
    } else if (wifi_data_has_pattern(data, len, "CONNECT") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_CONNECT;
    } else if (wifi_data_has_pattern(data, len, "OK") != 0U) {
        WifiWatch.last_rx_token = WIFI_RX_TOKEN_OK;
    }
}

static void wifi_watch_sync_link_state(void)
{
    WifiWatch.status = Wifi.status;
    WifiWatch.tcp_connected = Wifi.tcp_connected;
    WifiWatch.registered = Wifi.registered;
    WifiWatch.transparent_mode = Wifi.transparent_mode;
}

static Wifi_WaitResult_t wifi_wait_for_response(uint32_t now)
{
    if (wifi_wait_ok != NULL && wifi_rx_log_has(wifi_wait_ok) != 0U) {
        wifi_waiting = 0U;
        return WIFI_WAIT_OK;
    }
    if (wifi_wait_err != NULL && wifi_rx_log_has(wifi_wait_err) != 0U) {
        wifi_waiting = 0U;
        return WIFI_WAIT_FAIL;
    }
    if (wifi_rx_log_has("ERROR") != 0U || wifi_rx_log_has("FAIL") != 0U) {
        wifi_waiting = 0U;
        return WIFI_WAIT_FAIL;
    }
    if ((now - wifi_wait_start_tick) >= wifi_wait_timeout_ms) {
        wifi_waiting = 0U;
        return WIFI_WAIT_FAIL;
    }

    return WIFI_WAIT_PENDING;
}

static Wifi_WaitResult_t wifi_run_cmd(const char *cmd, const char *ok, const char *err, uint32_t timeout_ms)
{
    char tx_buf[192];
    uint16_t len;

    if (wifi_waiting == 0U) {
        if (cmd == NULL || ok == NULL) {
            return WIFI_WAIT_FAIL;
        }

        wifi_clear_rx_log();
        len = (uint16_t)snprintf(tx_buf, sizeof(tx_buf), "%s\r\n", cmd);
        if (len == 0U || len >= sizeof(tx_buf)) {
            return WIFI_WAIT_FAIL;
        }
        if (wifi_uart_send_poll((uint8_t *)tx_buf, len, 1000U) == 0U) {
            return WIFI_WAIT_FAIL;
        }

        WifiWatch.last_cmd_step = Wifi.connect_step;
        wifi_waiting = 1U;
        wifi_wait_start_tick = HAL_GetTick();
        wifi_wait_timeout_ms = timeout_ms;
        wifi_wait_ok = ok;
        wifi_wait_err = err;
    }

    return wifi_wait_for_response(HAL_GetTick());
}

static Wifi_WaitResult_t wifi_run_payload(const char *payload, const char *ok, const char *err, uint32_t timeout_ms)
{
    uint16_t len;

    if (wifi_waiting == 0U) {
        if (payload == NULL || ok == NULL) {
            return WIFI_WAIT_FAIL;
        }

        len = (uint16_t)strlen(payload);
        if (len == 0U || wifi_uart_send_poll((uint8_t *)payload, len, 1000U) == 0U) {
            return WIFI_WAIT_FAIL;
        }

        WifiWatch.last_cmd_step = Wifi.connect_step;
        wifi_waiting = 1U;
        wifi_wait_start_tick = HAL_GetTick();
        wifi_wait_timeout_ms = timeout_ms;
        wifi_wait_ok = ok;
        wifi_wait_err = err;
    }

    return wifi_wait_for_response(HAL_GetTick());
}

static Wifi_WaitResult_t wifi_run_wait(const char *ok, const char *err, uint32_t timeout_ms)
{
    if (wifi_waiting == 0U) {
        if (ok == NULL) {
            return WIFI_WAIT_FAIL;
        }

        WifiWatch.last_cmd_step = Wifi.connect_step;
        wifi_waiting = 1U;
        wifi_wait_start_tick = HAL_GetTick();
        wifi_wait_timeout_ms = timeout_ms;
        wifi_wait_ok = ok;
        wifi_wait_err = err;
    }

    return wifi_wait_for_response(HAL_GetTick());
}

static uint8_t wifi_uart_init(UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return 0U;
    }

    if (huart->Instance == NULL && huart == &huart6) {
        huart->Instance = USART6;
    }

    if (huart->Instance == NULL) {
        return 0U;
    }

    huart->Init.BaudRate = 115200;
    huart->Init.WordLength = UART_WORDLENGTH_8B;
    huart->Init.StopBits = UART_STOPBITS_1;
    huart->Init.Parity = UART_PARITY_NONE;
    huart->Init.Mode = UART_MODE_TX_RX;
    huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart->Init.OverSampling = UART_OVERSAMPLING_16;

    return (HAL_UART_Init(huart) == HAL_OK) ? 1U : 0U;
}

static uint8_t wifi_uart_send_poll(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (data == NULL || len == 0U) {
        return 0U;
    }

    if (Wifi.huart == NULL) {
        return 0U;
    }

    return (HAL_UART_Transmit(Wifi.huart, (uint8_t *)data, len, timeout_ms) == HAL_OK) ? 1U : 0U;
}

static uint8_t wifi_uart_send_dma_latest(const uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status;

    if (data == NULL || len == 0U) {
        return 0U;
    }

    if (Wifi.huart == NULL || Wifi.huart->hdmatx == NULL) {
        return 0U;
    }

    if (len > sizeof(wifi_tx_active_buf)) {
        len = sizeof(wifi_tx_active_buf);
    }

    __disable_irq();
    if (wifi_tx_busy != 0U) {
        WifiWatch.tx_busy_count++;
        WifiWatch.tx_busy_ms = wifi_elapsed_ms_u16(HAL_GetTick(), wifi_tx_start_tick);
        memcpy(wifi_tx_pending_buf, data, len);
        wifi_tx_pending_len = len;
        __enable_irq();
        return 1U;
    }

    memcpy(wifi_tx_active_buf, data, len);
    wifi_tx_active_len = len;
    wifi_tx_pending_len = 0U;
    wifi_tx_busy = 1U;
    wifi_tx_start_tick = HAL_GetTick();
    WifiWatch.tx_start_count++;
    __enable_irq();

    status = HAL_UART_Transmit_DMA(Wifi.huart, wifi_tx_active_buf, len);
    WifiWatch.last_hal_status = (uint8_t)status;
    if (status != HAL_OK) {
        __disable_irq();
        wifi_tx_busy = 0U;
        wifi_tx_active_len = 0U;
        WifiWatch.tx_fail_count++;
        __enable_irq();
        wifi_set_error(WIFI_ERR_PAYLOAD_SEND);
        return 0U;
    }

    return 1U;
}

static void wifi_uart_tx_service(void)
{
    uint8_t frame[448];
    uint16_t len;
    HAL_StatusTypeDef status;

    if (Wifi.huart == NULL || Wifi.huart->hdmatx == NULL) {
        return;
    }

    __disable_irq();
    if (wifi_tx_busy != 0U || wifi_tx_pending_len == 0U) {
        __enable_irq();
        return;
    }

    len = wifi_tx_pending_len;
    memcpy(frame, wifi_tx_pending_buf, len);
    wifi_tx_pending_len = 0U;
    memcpy(wifi_tx_active_buf, frame, len);
    wifi_tx_active_len = len;
    wifi_tx_busy = 1U;
    wifi_tx_start_tick = HAL_GetTick();
    WifiWatch.tx_start_count++;
    __enable_irq();

    status = HAL_UART_Transmit_DMA(Wifi.huart, wifi_tx_active_buf, len);
    WifiWatch.last_hal_status = (uint8_t)status;
    if (status != HAL_OK) {
        __disable_irq();
        wifi_tx_busy = 0U;
        wifi_tx_active_len = 0U;
        WifiWatch.tx_fail_count++;
        __enable_irq();
        wifi_set_error(WIFI_ERR_PAYLOAD_SEND);
    }
}

static uint8_t wifi_send_payload(const char *payload)
{
    return wifi_send_payload_raw_line(payload);
}

static uint8_t wifi_send_payload_raw_line(const char *payload)
{
    char tx_buf[448];
    uint16_t payload_len;
    uint16_t tx_len;

    if (payload == NULL) {
        return 0U;
    }

    payload_len = (uint16_t)strlen(payload);
    if (payload_len == 0U) {
        return 0U;
    }

    if (payload_len >= (sizeof(tx_buf) - 2U)) {
        payload_len = sizeof(tx_buf) - 2U;
    }

    memcpy(tx_buf, payload, payload_len);
    tx_len = payload_len;
    if (tx_buf[tx_len - 1U] != '\n') {
        tx_buf[tx_len++] = '\n';
    }

    if (wifi_uart_send_dma_latest((uint8_t *)tx_buf, tx_len) == 0U) {
        wifi_set_error(WIFI_ERR_PAYLOAD_SEND);
        return 0U;
    }

    return 1U;
}

static void wifi_enter_step(Wifi_Step_t step, uint8_t clear_rx)
{
    wifi_step = step;
    Wifi.connect_step = (uint8_t)step;
    WifiWatch.connect_step = (uint8_t)step;
    wifi_watch_sync_link_state();
    wifi_waiting = 0U;
    wifi_wait_ok = NULL;
    wifi_wait_err = NULL;
    if (clear_rx != 0U) {
        wifi_clear_rx_log();
    }
}

static void wifi_schedule_retry(uint32_t now)
{
    Wifi.tcp_connected = 0U;
    Wifi.registered = 0U;
    Wifi.transparent_mode = 0U;
    Wifi.last_reconnect_tick = now;
    wifi_set_status(WIFI_STATUS_ERROR);
    wifi_enter_step(WIFI_STEP_WAIT_RETRY, 1U);
}

static void wifi_mark_disconnected(uint32_t now)
{
    wifi_reconnect_reset_pending = 1U;
    WifiWatch.disconnect_reason = WIFI_DISCONNECT_REASON_MODULE_CLOSED;
    wifi_set_error(WIFI_ERR_CLOSED);
    wifi_schedule_retry(now);
}

static uint8_t wifi_parse_pc_here(const uint8_t *data, uint16_t len, char *ip_buf, uint16_t ip_buf_size, uint16_t *port)
{
    char msg[160];
    char *ip_start;
    char *port_start;
    uint16_t copy_len;
    uint16_t ip_len = 0U;
    uint32_t parsed_port = 0U;

    if (data == NULL || len == 0U || ip_buf == NULL || ip_buf_size == 0U || port == NULL) {
        return 0U;
    }

    copy_len = (len >= sizeof(msg)) ? (uint16_t)(sizeof(msg) - 1U) : len;
    memcpy(msg, data, copy_len);
    msg[copy_len] = '\0';

    if (strstr(msg, "PC_HERE") == NULL) {
        return 0U;
    }

    ip_start = strstr(msg, "IP=");
    if (ip_start == NULL) {
        return 0U;
    }
    ip_start += 3;

    while (ip_start[ip_len] != '\0' &&
           ip_start[ip_len] != ',' &&
           ip_start[ip_len] != ';' &&
           ip_start[ip_len] != ' ' &&
           ip_len < (uint16_t)(ip_buf_size - 1U)) {
        ip_buf[ip_len] = ip_start[ip_len];
        ip_len++;
    }
    ip_buf[ip_len] = '\0';

    if (ip_len == 0U) {
        return 0U;
    }

    port_start = strstr(msg, "PORT=");
    if (port_start != NULL) {
        port_start += 5;
        while (*port_start >= '0' && *port_start <= '9') {
            parsed_port = (parsed_port * 10U) + (uint32_t)(*port_start - '0');
            port_start++;
        }
        if (parsed_port > 0U && parsed_port <= 65535U) {
            *port = (uint16_t)parsed_port;
        }
    }

    return 1U;
}

static uint8_t wifi_parse_pc_seq(const uint8_t *data, uint16_t len)
{
    char msg[160];
    char *seq_start;
    uint16_t copy_len;
    uint32_t seq = 0U;
    uint8_t has_digit = 0U;

    if (data == NULL || len == 0U) {
        return 0U;
    }

    copy_len = (len >= sizeof(msg)) ? (uint16_t)(sizeof(msg) - 1U) : len;
    memcpy(msg, data, copy_len);
    msg[copy_len] = '\0';

    seq_start = strstr(msg, "SEQ=");
    if (seq_start == NULL) {
        return 0U;
    }

    seq_start += 4;
    while (*seq_start >= '0' && *seq_start <= '9') {
        has_digit = 1U;
        seq = (seq * 10U) + (uint32_t)(*seq_start - '0');
        seq_start++;
    }

    if (has_digit == 0U) {
        return 0U;
    }

    Wifi.last_pc_seq = seq;

    if (Wifi.expected_pc_seq == 0U || seq == Wifi.expected_pc_seq) {
        Wifi.pc_seq_ok = 1U;
    } else {
        Wifi.pc_seq_ok = 0U;
        Wifi.pc_seq_error_count++;
    }

    Wifi.expected_pc_seq = seq + 1U;
    return 1U;
}

static void wifi_send_seq_ack(void)
{
    char ack[192];
    Wifi_AckItem_t item;
    uint32_t now;

    if (Wifi.transparent_mode == 0U || Wifi_IsTcpConnected() == 0U) {
        return;
    }

    now = HAL_GetTick();
    WifiWatch.ack_due_count++;
    Wifi.ack_dt_ms = wifi_elapsed_ms_u16(now, wifi_last_ack_tick);
    Wifi.ack_send_count++;
    __disable_irq();
    item = wifi_ack_latest;
    wifi_last_ack_tick = now;
    wifi_ack_latest.rx_count = 0U;
    wifi_ack_latest.ok_count = 0U;
    wifi_ack_latest.ok = 1U;
    __enable_irq();

    if (wifi_last_angle_tick == 0U || (now - wifi_last_angle_tick) >= WIFI_RX_HZ_ZERO_TIMEOUT_MS) {
        Wifi.ctrl_input_hz = 0U;
        Wifi.pc_rx_hz = 0U;
    }
    Wifi.rx.rx_hz = Wifi.pc_rx_hz;

    snprintf(ack,
             sizeof(ack),
             "ARM_ACK,ID=%u,FW=%s,S=%lu,ACKDT=%u,RXHZ=%u,CALLHZ=%u,APPHZ=%u,MODEOK=%u,REACHED=%u,STOP=%u,BLOCK=%u",
             WIFI_DEVICE_ID,
             WIFI_FW_TAG,
             (unsigned long)item.seq,
             (unsigned int)Wifi.ack_dt_ms,
             (unsigned int)Wifi.pc_rx_hz,
             (unsigned int)Wifi.ctrl_call_hz,
             (unsigned int)Wifi.ctrl_apply_hz,
             (unsigned int)Wifi.ctrl_mode_ok,
             (unsigned int)Wifi.motion_reached,
             (unsigned int)Wifi.motion_stopped,
             (unsigned int)Wifi.ctrl_stop_reason);
    if (wifi_send_payload(ack) != 0U) {
        WifiWatch.ack_queue_ok_count++;
    }
}

static void wifi_process_connect_step(uint32_t now)
{
    Wifi_WaitResult_t result;
    char cmd[192];
    char discover_msg[64];
    uint8_t rx_buf[160];
    uint16_t rx_len;
    uint16_t pc_port = Wifi.server_port;

    if (Wifi_IsTcpConnected() != 0U && Wifi.registered != 0U && Wifi.transparent_mode != 0U) {
        wifi_enter_step(WIFI_STEP_READY, 0U);
        return;
    }

    switch (wifi_step) {
    case WIFI_STEP_WAIT_RETRY:
        if ((now - Wifi.last_reconnect_tick) >= WIFI_RECONNECT_INTERVAL_MS) {
            wifi_command_mode_retry = 0U;
            wifi_discovery_retry = 0U;
            wifi_cipsend_busy_retry = 0U;
            wifi_connect_start_tick = now;
            strncpy(Wifi.server_ip, WIFI_SERVER_IP, sizeof(Wifi.server_ip) - 1U);
            Wifi.server_ip[sizeof(Wifi.server_ip) - 1U] = '\0';
            Wifi.server_port = WIFI_CONTROL_TCP_PORT;
            if (wifi_reconnect_reset_pending != 0U) {
                wifi_reconnect_reset_pending = 0U;
                Wifi.reconnect_reset_count++;
                wifi_wait_start_tick = now;
                wifi_enter_step(WIFI_STEP_FORCE_GUARD_BEFORE, 1U);
            } else {
                wifi_enter_step(WIFI_STEP_AT, 1U);
            }
        }
        break;

    case WIFI_STEP_STARTUP_WAIT:
        if (wifi_rx_log_has("ready") != 0U || (now - wifi_connect_start_tick) >= WIFI_STARTUP_WAIT_MS) {
            wifi_enter_step(WIFI_STEP_AT, 1U);
        }
        break;

    case WIFI_STEP_AT:
        result = wifi_run_cmd("AT", "OK", "ERROR", 1500U);
        if (result == WIFI_WAIT_OK) {
            Wifi.connect_try_count++;
            Wifi.tcp_connected = 0U;
            Wifi.registered = 0U;
            Wifi.transparent_mode = 0U;
            wifi_set_error(WIFI_ERR_NONE);
            wifi_set_status(WIFI_STATUS_UART_READY);
            wifi_enter_step(WIFI_STEP_ATE0, 1U);
        } else if (result == WIFI_WAIT_FAIL) {
            if (wifi_command_mode_retry == 0U) {
                wifi_command_mode_retry = 1U;
                wifi_wait_start_tick = now;
                wifi_enter_step(WIFI_STEP_FORCE_GUARD_BEFORE, 1U);
            } else {
                wifi_reconnect_reset_pending = 1U;
                wifi_record_connect_fail(WIFI_CONNECT_STEP_AT, WIFI_ERR_AT_TIMEOUT);
                wifi_schedule_retry(now);
            }
        }
        break;

    case WIFI_STEP_FORCE_GUARD_BEFORE:
        if ((now - wifi_wait_start_tick) >= WIFI_ESCAPE_GUARD_MS) {
            wifi_enter_step(WIFI_STEP_FORCE_SEND_ESCAPE, 1U);
        }
        break;

    case WIFI_STEP_FORCE_SEND_ESCAPE:
        if (wifi_uart_send_poll((uint8_t *)"+++", 3U, 100U) != 0U) {
            Wifi.transparent_mode = 0U;
            wifi_wait_start_tick = now;
            wifi_enter_step(WIFI_STEP_FORCE_GUARD_AFTER, 1U);
        } else {
            wifi_schedule_retry(now);
        }
        break;

    case WIFI_STEP_FORCE_GUARD_AFTER:
        if ((now - wifi_wait_start_tick) >= WIFI_ESCAPE_GUARD_MS) {
            wifi_enter_step(WIFI_STEP_AT, 1U);
        }
        break;

    case WIFI_STEP_ATE0:
        result = wifi_run_cmd("ATE0", "OK", "ERROR", 1000U);
        if (result != WIFI_WAIT_PENDING) {
            wifi_enter_step(WIFI_STEP_CIPMODE_COMMAND, 1U);
        }
        break;

    case WIFI_STEP_CIPMODE_COMMAND:
        result = wifi_run_cmd("AT+CIPMODE=0", "OK", "ERROR", 1000U);
        if (result != WIFI_WAIT_PENDING) {
            wifi_enter_step(WIFI_STEP_CWMODE, 1U);
        }
        break;

    case WIFI_STEP_CWMODE:
        result = wifi_run_cmd("AT+CWMODE=1", "OK", "ERROR", 1500U);
        if (result == WIFI_WAIT_OK) {
            wifi_enter_step(WIFI_STEP_CWJAP_QUERY, 1U);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_record_connect_fail(WIFI_CONNECT_STEP_CWMODE, WIFI_ERR_CWMODE);
            wifi_schedule_retry(now);
        }
        break;

    case WIFI_STEP_CWJAP_QUERY:
        result = wifi_run_cmd("AT+CWJAP?", "+CWJAP:", "ERROR", 1500U);
        if (result == WIFI_WAIT_OK) {
            if (wifi_rx_log_has(WIFI_SSID) != 0U) {
                wifi_set_status(WIFI_STATUS_WIFI_CONNECTED);
                wifi_enter_step(WIFI_STEP_CIPMUX, 1U);
            } else {
                wifi_enter_step(WIFI_STEP_CWJAP, 1U);
            }
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_enter_step(WIFI_STEP_CWJAP, 1U);
        }
        break;

    case WIFI_STEP_CWJAP:
        snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", WIFI_SSID, WIFI_PASSWORD);
        result = wifi_run_cmd(cmd, "OK", "ERROR", 20000U);
        if (result == WIFI_WAIT_OK || wifi_rx_log_has("WIFI GOT IP") != 0U) {
            wifi_set_status(WIFI_STATUS_WIFI_CONNECTED);
            wifi_enter_step(WIFI_STEP_CIPMUX, 1U);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_record_connect_fail(WIFI_CONNECT_STEP_CWJAP, WIFI_ERR_CWJAP);
            wifi_schedule_retry(now);
        }
        break;

    case WIFI_STEP_CIPMUX:
        result = wifi_run_cmd("AT+CIPMUX=0", "OK", "ERROR", 1500U);
        if (result == WIFI_WAIT_OK) {
            wifi_enter_step(WIFI_STEP_CIPCLOSE_DISCOVERY, 1U);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_record_connect_fail(WIFI_CONNECT_STEP_CIPMUX, WIFI_ERR_CIPMUX);
            wifi_schedule_retry(now);
        }
        break;

    case WIFI_STEP_CIPCLOSE_DISCOVERY:
        result = wifi_run_cmd("AT+CIPCLOSE", "OK", "ERROR", 800U);
        if (result != WIFI_WAIT_PENDING) {
            wifi_enter_step(WIFI_STEP_DISCOVERY_START, 1U);
        }
        break;

    case WIFI_STEP_DISCOVERY_START:
        snprintf(cmd,
                 sizeof(cmd),
                 "AT+CIPSTART=\"UDP\",\"255.255.255.255\",%u,%u,2",
                 WIFI_DISCOVERY_UDP_PORT,
                 WIFI_DISCOVERY_UDP_PORT);
        result = wifi_run_cmd(cmd, "OK", "ERROR", 3000U);
        if (result == WIFI_WAIT_OK) {
            wifi_discovery_retry = 0U;
            wifi_enter_step(WIFI_STEP_DISCOVERY_SEND_PROMPT, 1U);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_enter_step(WIFI_STEP_CIPCLOSE_TCP, 1U);
        }
        break;

    case WIFI_STEP_DISCOVERY_SEND_PROMPT:
        snprintf(discover_msg,
                 sizeof(discover_msg),
                 "ARM_DISCOVER,ID=%u,PORT=%u",
                 WIFI_DEVICE_ID,
                 WIFI_CONTROL_TCP_PORT);
        snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u", (unsigned int)strlen(discover_msg));
        result = wifi_run_cmd(cmd, ">", "ERROR", 2000U);
        if (result == WIFI_WAIT_OK) {
            wifi_enter_step(WIFI_STEP_DISCOVERY_SEND_PAYLOAD, 1U);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_enter_step(WIFI_STEP_CIPCLOSE_TCP, 1U);
        }
        break;

    case WIFI_STEP_DISCOVERY_SEND_PAYLOAD:
        snprintf(discover_msg,
                 sizeof(discover_msg),
                 "ARM_DISCOVER,ID=%u,PORT=%u",
                 WIFI_DEVICE_ID,
                 WIFI_CONTROL_TCP_PORT);
        result = wifi_run_payload(discover_msg, "SEND OK", "ERROR", 3000U);
        if (result == WIFI_WAIT_OK) {
            wifi_enter_step(WIFI_STEP_DISCOVERY_WAIT_PC, 0U);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_enter_step(WIFI_STEP_CIPCLOSE_TCP, 1U);
        }
        break;

    case WIFI_STEP_DISCOVERY_WAIT_PC:
        wifi_parse_ipd();
        rx_len = wifi_read_pc_data(rx_buf, sizeof(rx_buf));
        if (rx_len > 0U &&
            wifi_parse_pc_here(rx_buf, rx_len, Wifi.server_ip, sizeof(Wifi.server_ip), &pc_port) != 0U) {
            Wifi.server_port = pc_port;
            wifi_enter_step(WIFI_STEP_CIPCLOSE_TCP, 1U);
            break;
        }
        result = wifi_run_wait("PC_HERE", NULL, WIFI_DISCOVERY_TIMEOUT_MS);
        if (result == WIFI_WAIT_OK) {
            (void)wifi_parse_pc_here((const uint8_t *)wifi_rx_log,
                                     wifi_rx_log_len,
                                     Wifi.server_ip,
                                     sizeof(Wifi.server_ip),
                                     &pc_port);
            Wifi.server_port = pc_port;
            wifi_enter_step(WIFI_STEP_CIPCLOSE_TCP, 1U);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_discovery_retry++;
            if (wifi_discovery_retry < WIFI_DISCOVERY_RETRY_COUNT) {
                wifi_enter_step(WIFI_STEP_DISCOVERY_SEND_PROMPT, 1U);
            } else {
                wifi_enter_step(WIFI_STEP_CIPCLOSE_TCP, 1U);
            }
        }
        break;

    case WIFI_STEP_CIPCLOSE_TCP:
        result = wifi_run_cmd("AT+CIPCLOSE", "OK", "ERROR", 800U);
        if (result != WIFI_WAIT_PENDING) {
            wifi_enter_step(WIFI_STEP_TCP_START, 1U);
        }
        break;

    case WIFI_STEP_TCP_START:
        snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%u", Wifi.server_ip, (unsigned int)Wifi.server_port);
        result = wifi_run_cmd(cmd, "CONNECT", "ERROR", 8000U);
        if (result == WIFI_WAIT_OK || wifi_rx_log_has("ALREADY CONNECT") != 0U) {
            Wifi.tcp_connected = 1U;
            wifi_set_status(WIFI_STATUS_TCP_CONNECTED);
            wifi_enter_step(WIFI_STEP_CIPMODE_TRANSPARENT, 1U);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_record_connect_fail(WIFI_CONNECT_STEP_CIPSTART, WIFI_ERR_CIPSTART);
            wifi_schedule_retry(now);
        }
        break;

    case WIFI_STEP_CIPMODE_TRANSPARENT:
        result = wifi_run_cmd("AT+CIPMODE=1", "OK", "ERROR", 1500U);
        if (result == WIFI_WAIT_OK) {
            wifi_cipsend_busy_retry = 0U;
            wifi_enter_step(WIFI_STEP_CIPSEND_TRANSPARENT, 1U);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_set_error(WIFI_ERR_CIPSEND);
            wifi_reconnect_reset_pending = 1U;
            wifi_record_connect_fail(WIFI_CONNECT_STEP_TRANSPARENT, Wifi.last_error);
            wifi_schedule_retry(now);
        }
        break;

    case WIFI_STEP_CIPSEND_TRANSPARENT:
        result = wifi_run_cmd("AT+CIPSEND", ">", "ERROR", 3000U);
        if (result == WIFI_WAIT_OK) {
            wifi_cipsend_busy_retry = 0U;
            Wifi.transparent_mode = 1U;
            Wifi.registered = 1U;
            wifi_set_status(WIFI_STATUS_REGISTERED);
            wifi_enter_step(WIFI_STEP_READY, 1U);
        } else if (strstr(wifi_rx_log, "busy") != NULL &&
                   wifi_cipsend_busy_retry < WIFI_CIPSEND_BUSY_MAX_RETRY) {
            wifi_cipsend_busy_retry++;
            wifi_wait_start_tick = now;
            wifi_enter_step(WIFI_STEP_CIPSEND_BUSY_BACKOFF, 1U);
        } else if (strstr(wifi_rx_log, "busy") != NULL) {
            wifi_set_error(WIFI_ERR_CIPSEND);
            wifi_reconnect_reset_pending = 1U;
            wifi_record_connect_fail(WIFI_CONNECT_STEP_TRANSPARENT, Wifi.last_error);
            wifi_schedule_retry(now);
        } else if (result == WIFI_WAIT_FAIL) {
            wifi_set_error(WIFI_ERR_CIPSEND);
            wifi_reconnect_reset_pending = 1U;
            wifi_record_connect_fail(WIFI_CONNECT_STEP_TRANSPARENT, Wifi.last_error);
            wifi_schedule_retry(now);
        }
        break;

    case WIFI_STEP_CIPSEND_BUSY_BACKOFF:
        if ((now - wifi_wait_start_tick) >= WIFI_CIPSEND_BUSY_RETRY_MS) {
            wifi_enter_step(WIFI_STEP_CIPSEND_TRANSPARENT, 1U);
        }
        break;

    case WIFI_STEP_READY:
    default:
        break;
    }
}

static void wifi_parse_ipd(void)
{
    char *ipd;
    char *colon;
    char *len_start;
    int payload_len;
    uint8_t payload[128];
    uint16_t copy_len;
    uint16_t consumed;

    while (1) {
        payload_len = 0;
        copy_len = 0U;
        consumed = 0U;

        __disable_irq();
        ipd = strstr(wifi_rx_log, "+IPD,");
        if (ipd == NULL) {
            __enable_irq();
            return;
        }

        colon = strchr(ipd, ':');
        if (colon == NULL) {
            __enable_irq();
            return;
        }

        len_start = ipd + 5;
        while (len_start < colon) {
            if (*len_start >= '0' && *len_start <= '9') {
                payload_len = (payload_len * 10) + (*len_start - '0');
            } else if (*len_start == ',') {
                payload_len = 0;
            }
            len_start++;
        }

        if (payload_len <= 0 || (colon + 1 + payload_len) > (wifi_rx_log + wifi_rx_log_len)) {
            __enable_irq();
            return;
        }

        copy_len = (payload_len > (int)sizeof(payload)) ? (uint16_t)sizeof(payload) : (uint16_t)payload_len;
        memcpy(payload, colon + 1, copy_len);
        consumed = (uint16_t)((colon + 1 + payload_len) - wifi_rx_log);
        memmove(wifi_rx_log, &wifi_rx_log[consumed], wifi_rx_log_len - consumed);
        wifi_rx_log_len = (uint16_t)(wifi_rx_log_len - consumed);
        wifi_rx_log[wifi_rx_log_len] = '\0';
        __enable_irq();

        wifi_handle_pc_payload(payload, copy_len);
    }
}

static void wifi_record_raw_parse_burst(uint16_t parsed_frame_count)
{
    (void)parsed_frame_count;
}

static void wifi_update_uart_rx_diagnostics(uint16_t size)
{
    static uint32_t window_tick = 0U;
    static uint32_t window_event_count = 0U;
    static uint32_t window_byte_count = 0U;
    uint32_t now;
    uint32_t elapsed;
    uint32_t event_hz;
    uint32_t bytes_hz;

    now = HAL_GetTick();
    wifi_last_uart_rx_tick = now;
    Wifi.uart_rx_last_size = size;
    Wifi.uart_rx_event_count++;
    Wifi.uart_rx_byte_count += size;

    if (window_tick == 0U) {
        window_tick = now;
    }
    window_event_count++;
    window_byte_count += size;

    elapsed = now - window_tick;
    if (elapsed >= 1000U) {
        event_hz = (window_event_count * 1000U) / elapsed;
        bytes_hz = (window_byte_count * 1000U) / elapsed;
        Wifi.uart_rx_event_hz = (event_hz > 65535U) ? 65535U : (uint16_t)event_hz;
        Wifi.uart_rx_bytes_hz = (bytes_hz > 65535U) ? 65535U : (uint16_t)bytes_hz;
        window_event_count = 0U;
        window_byte_count = 0U;
        window_tick = now;
    }
}

static uint16_t wifi_elapsed_ms_u16(uint32_t now, uint32_t then)
{
    uint32_t elapsed;

    if (then == 0U) {
        return 65535U;
    }

    elapsed = now - then;
    return (elapsed > 65535U) ? 65535U : (uint16_t)elapsed;
}

static void wifi_update_age_diagnostics(uint32_t now)
{
    Wifi.uart_rx_age_ms = wifi_elapsed_ms_u16(now, wifi_last_uart_rx_tick);
    Wifi.raw_parse_age_ms = wifi_elapsed_ms_u16(now, wifi_last_raw_parse_tick);
    Wifi.ctrl_input_age_ms = wifi_elapsed_ms_u16(now, wifi_last_angle_tick);
    Wifi.raw_log_len = wifi_rx_log_len;
}

static void wifi_check_tcp_stale(uint32_t now)
{
    uint32_t stale_age;

    if ((Wifi.transparent_mode == 0U) ||
        (Wifi_IsTcpConnected() == 0U) ||
        (Wifi.registered == 0U) ||
        (wifi_last_angle_tick == 0U)) {
        return;
    }

    stale_age = now - wifi_last_angle_tick;
    Wifi.tcp_stale_age_ms = (stale_age > 65535U) ? 65535U : (uint16_t)stale_age;
    if (stale_age < WIFI_TCP_STALE_TIMEOUT_MS) {
        wifi_tcp_stale_latched = 0U;
        return;
    }

    if (wifi_tcp_stale_latched != 0U) {
        return;
    }
    wifi_tcp_stale_latched = 1U;
    Wifi.tcp_stale_count++;
    WifiWatch.disconnect_reason = WIFI_DISCONNECT_REASON_CONTROL_STALE;
    __disable_irq();
    Wifi.rx.valid = 0U;
    Wifi.rx.checksum_ok = 0U;
    __enable_irq();
}

static void wifi_control_delivery_push(const Wifi_RxDecoded_t *frame)
{
    if (frame == NULL) {
        return;
    }

    __disable_irq();
    if (wifi_latest_control_frame_seq != wifi_last_consumed_control_frame_seq) {
        Wifi.ctrl_queue_drop_count++;
    }
    wifi_latest_control_frame = *frame;
    wifi_latest_control_frame_seq++;
    Wifi.ctrl_queue_depth = 1U;
    __enable_irq();
}

static void wifi_update_control_input_diagnostics(void)
{
    static uint32_t window_tick = 0U;
    static uint32_t window_count = 0U;
    uint32_t now;
    uint32_t elapsed;
    uint32_t input_hz;

    now = HAL_GetTick();
    Wifi.ctrl_input_count++;

    if (window_tick == 0U) {
        window_tick = now;
    }
    window_count++;

    elapsed = now - window_tick;
    if (elapsed >= 1000U) {
        input_hz = (window_count * 1000U) / elapsed;
        Wifi.ctrl_input_hz = (input_hz > 65535U) ? 65535U : (uint16_t)input_hz;
        Wifi.pc_rx_hz = Wifi.ctrl_input_hz;
        window_count = 0U;
        window_tick = now;
    }
}

static void wifi_parse_raw_tcp(void)
{
    uint8_t payload[128];
    uint16_t frame_head;
    uint16_t frame_len;
    uint8_t data_len;
    uint8_t checksum;
    uint8_t calc_checksum;
    uint16_t consumed;
    uint16_t i;

    while (1) {
        frame_head = WIFI_RX_LOG_SIZE;
        frame_len = 0U;
        data_len = 0U;
        checksum = 0U;
        calc_checksum = 0U;
        consumed = 0U;

        __disable_irq();
        if (wifi_rx_log_len < WIFI_PC_FRAME_MIN_LEN) {
            if (wifi_rx_log_len > 0U) {
                Wifi.raw_short_frame_count++;
            }
            Wifi.raw_log_len = wifi_rx_log_len;
            __enable_irq();
            wifi_record_raw_parse_burst(0U);
            return;
        }

        for (i = 0U; (i + 1U) < wifi_rx_log_len; i++) {
            if (((uint8_t)wifi_rx_log[i] == WIFI_PC_FRAME_HEAD1) &&
                ((uint8_t)wifi_rx_log[i + 1U] == WIFI_PC_FRAME_HEAD2)) {
                frame_head = i;
                break;
            }
        }

        if (frame_head == WIFI_RX_LOG_SIZE) {
            Wifi.raw_no_header_count++;
            if ((uint8_t)wifi_rx_log[wifi_rx_log_len - 1U] == WIFI_PC_FRAME_HEAD1) {
                wifi_rx_log[0] = (char)WIFI_PC_FRAME_HEAD1;
                wifi_rx_log_len = 1U;
            } else {
                wifi_rx_log_len = 0U;
            }
            wifi_rx_log[wifi_rx_log_len] = '\0';
            Wifi.raw_log_len = wifi_rx_log_len;
            __enable_irq();
            wifi_record_raw_parse_burst(0U);
            return;
        }

        if (frame_head > 0U) {
            memmove(wifi_rx_log, &wifi_rx_log[frame_head], wifi_rx_log_len - frame_head);
            wifi_rx_log_len = (uint16_t)(wifi_rx_log_len - frame_head);
            wifi_rx_log[wifi_rx_log_len] = '\0';
        }

        if (wifi_rx_log_len < 4U) {
            Wifi.raw_short_frame_count++;
            Wifi.raw_log_len = wifi_rx_log_len;
            __enable_irq();
            wifi_record_raw_parse_burst(0U);
            return;
        }

        data_len = (uint8_t)wifi_rx_log[3];
        frame_len = (uint16_t)(WIFI_PC_FRAME_MIN_LEN + data_len);
        if (frame_len > sizeof(payload)) {
            Wifi.raw_bad_frame_count++;
            memmove(wifi_rx_log, &wifi_rx_log[1], wifi_rx_log_len - 1U);
            wifi_rx_log_len--;
            wifi_rx_log[wifi_rx_log_len] = '\0';
            Wifi.raw_log_len = wifi_rx_log_len;
            __enable_irq();
            continue;
        }

        if (wifi_rx_log_len < frame_len) {
            Wifi.raw_short_frame_count++;
            Wifi.raw_log_len = wifi_rx_log_len;
            __enable_irq();
            wifi_record_raw_parse_burst(0U);
            return;
        }

        checksum = (uint8_t)wifi_rx_log[4U + data_len];
        for (i = 2U; i < (uint16_t)(4U + data_len); i++) {
            calc_checksum = (uint8_t)(calc_checksum + (uint8_t)wifi_rx_log[i]);
        }

        if (((uint8_t)wifi_rx_log[5U + data_len] != WIFI_PC_FRAME_TAIL) ||
            (checksum != calc_checksum)) {
            Wifi.raw_bad_frame_count++;
            memmove(wifi_rx_log, &wifi_rx_log[1], wifi_rx_log_len - 1U);
            wifi_rx_log_len--;
            wifi_rx_log[wifi_rx_log_len] = '\0';
            Wifi.raw_log_len = wifi_rx_log_len;
            __enable_irq();
            continue;
        }

        memcpy(payload, wifi_rx_log, frame_len);
        consumed = frame_len;
        memmove(wifi_rx_log, &wifi_rx_log[consumed], wifi_rx_log_len - consumed);
        wifi_rx_log_len = (uint16_t)(wifi_rx_log_len - consumed);
        wifi_rx_log[wifi_rx_log_len] = '\0';
        Wifi.raw_log_len = wifi_rx_log_len;
        __enable_irq();

        {
            uint32_t now = HAL_GetTick();
            Wifi.wifi_parse_dt_ms = wifi_elapsed_ms_u16(now, wifi_last_raw_parse_tick);
            wifi_last_raw_parse_tick = now;
            WifiWatch.last_raw_parse_tick = now;
            Wifi.raw_parse_count++;
            WifiWatch.raw_parse_count = Wifi.raw_parse_count;
        }
        wifi_handle_pc_payload(payload, frame_len);
        wifi_record_raw_parse_burst(1U);
        return;
    }
}

static void wifi_handle_pc_payload(const uint8_t *payload, uint16_t len)
{
    Wifi_RxDecoded_t previous_frame;
    Wifi_RxDecoded_t decoded_frame;
    uint8_t frame_ok = 0U;

    if (payload == NULL || len == 0U) {
        return;
    }

    if (Wifi.transparent_mode == 0U) {
        pc_queue_push(payload, len);
        return;
    }

    if (Wifi.transparent_mode != 0U && Wifi_IsTcpConnected() != 0U) {
        previous_frame = Wifi.rx;
        frame_ok = wifi_decode_pc_frame(payload, len);
        Wifi.pc_rx_total_count++;
        if (frame_ok != 0U) {
            Wifi.rx.frame_count = Wifi.pc_rx_total_count;
        }

        if (frame_ok != 0U && wifi_handle_pc_query_frame() != 0U) {
            Wifi.rx = previous_frame;
            return;
        }

        if ((frame_ok != 0U) && (Wifi.rx.cmd == WIFI_PC_CMD_ANGLE)) {
            if (wifi_parse_pc_seq(payload, len) != 0U) {
                wifi_update_ack_status(Wifi.last_pc_seq, (uint8_t)(Wifi.pc_seq_ok && frame_ok), Wifi.pc_seq_error_count);
            } else {
                wifi_update_ack_status(Wifi.pc_rx_total_count, frame_ok, Wifi.pc_seq_error_count);
            }
            if (Wifi.rx.value_count > 0U) {
                wifi_update_control_input_diagnostics();
                decoded_frame = Wifi.rx;
                ControlFrameBuffer_PushWifiFrame(&decoded_frame);
                return;
            }
        }
        Wifi.rx = previous_frame;
    }
}

static uint8_t wifi_decode_pc_frame(const uint8_t *frame, uint16_t len)
{
    uint8_t cmd;
    uint8_t data_len;
    uint16_t total_len;
    uint8_t calc_checksum = 0U;
    uint8_t value_count;
    uint16_t copy_len;
    uint16_t i;

    if (frame == NULL || len < WIFI_PC_FRAME_MIN_LEN) {
        Wifi.rx.valid = 0U;
        Wifi.rx.checksum_ok = 0U;
        return 0U;
    }

    if (frame[0] != WIFI_PC_FRAME_HEAD1 || frame[1] != WIFI_PC_FRAME_HEAD2) {
        Wifi.rx.valid = 0U;
        Wifi.rx.checksum_ok = 0U;
        return 0U;
    }

    cmd = frame[2];
    data_len = frame[3];
    total_len = (uint16_t)(WIFI_PC_FRAME_MIN_LEN + data_len);
    if (len != total_len || frame[5U + data_len] != WIFI_PC_FRAME_TAIL) {
        Wifi.rx.valid = 0U;
        Wifi.rx.checksum_ok = 0U;
        return 0U;
    }

    for (i = 2U; i < (uint16_t)(4U + data_len); i++) {
        calc_checksum = (uint8_t)(calc_checksum + frame[i]);
    }
    if (calc_checksum != frame[4U + data_len]) {
        Wifi.rx.valid = 0U;
        Wifi.rx.checksum_ok = 0U;
        return 0U;
    }

    memset(&Wifi.rx, 0, sizeof(Wifi.rx));
    Wifi.rx.valid = 1U;
    Wifi.rx.checksum_ok = 1U;
    Wifi.rx.cmd = cmd;
    Wifi.rx.len = data_len;
    Wifi.rx.frame_len = len;
    copy_len = (len > sizeof(Wifi.rx.frame)) ? (uint16_t)sizeof(Wifi.rx.frame) : len;
    memcpy(Wifi.rx.frame, frame, copy_len);
    copy_len = (data_len > sizeof(Wifi.rx.payload)) ? (uint16_t)sizeof(Wifi.rx.payload) : data_len;
    if (copy_len > 0U) {
        memcpy(Wifi.rx.payload, &frame[4], copy_len);
    }

    if ((cmd == WIFI_PC_CMD_ANGLE) &&
        ((data_len % 2U) == 0U) &&
        (data_len >= 4U) &&
        (data_len <= 20U)) {
        value_count = (uint8_t)(data_len / 2U);
        Wifi.rx.value_count = value_count;
        for (i = 0U; i < value_count && i < 10U; i++) {
            int16_t raw = wifi_read_int16_be(&frame[4U + (i * 2U)]);
            Wifi.rx.raw_values[i] = raw;
            Wifi.rx.values[i] = (float)raw * WIFI_PC_ANGLE_VALUE_SCALE;
        }

        if (value_count >= 2U) {
            Wifi.rx.theta[0] = Wifi.rx.values[0];
            Wifi.rx.phi[0] = Wifi.rx.values[1];
        }
        if (value_count >= 4U) {
            Wifi.rx.theta[1] = Wifi.rx.values[2];
            Wifi.rx.phi[1] = Wifi.rx.values[3];
        }
        if (value_count >= 6U) {
            Wifi.rx.theta[2] = Wifi.rx.values[4];
            Wifi.rx.phi[2] = Wifi.rx.values[5];
        }
        if (value_count >= 7U) {
            Wifi.rx.gripper = (Wifi.rx.raw_values[6] != 0) ? 1U : 0U;
        } else if (value_count == 5U) {
            Wifi.rx.gripper = (Wifi.rx.raw_values[4] != 0) ? 1U : 0U;
        }
    }

    Wifi.rx.rx_hz = Wifi.pc_rx_hz;
    Wifi.rx.frame_count = Wifi.pc_rx_total_count;
    Wifi.rx.last_tick = HAL_GetTick();
    return 1U;
}

static uint8_t wifi_handle_pc_query_frame(void)
{
    const uint8_t *app_info = (const uint8_t *)WIFI_APP_INFO_STRING;
    uint8_t feedback_config = WIFI_FEEDBACK_CONFIG_DEFAULT;

    if (Wifi.rx.valid == 0U || Wifi.rx.checksum_ok == 0U) {
        return 0U;
    }

    if (Wifi.rx.cmd == WIFI_PC_CMD_APP_INFO_QUERY && Wifi.rx.len == 0U) {
        return wifi_queue_pc_frame(WIFI_PC_CMD_APP_INFO_REPORT,
                                   app_info,
                                   (uint8_t)(sizeof(WIFI_APP_INFO_STRING) - 1U));
    }

    if (Wifi.rx.cmd == WIFI_PC_CMD_FEEDBACK_CONFIG_QUERY && Wifi.rx.len == 0U) {
        return wifi_queue_pc_frame(WIFI_PC_CMD_FEEDBACK_CONFIG_QUERY, &feedback_config, 1U);
    }

    return 0U;
}

static uint8_t wifi_queue_pc_frame(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[96];
    uint16_t frame_len;
    uint8_t checksum;
    uint8_t i;

    if ((len > 0U && payload == NULL) || len > (uint8_t)(sizeof(frame) - WIFI_PC_FRAME_MIN_LEN)) {
        return 0U;
    }

    frame[0] = WIFI_PC_FRAME_HEAD1;
    frame[1] = WIFI_PC_FRAME_HEAD2;
    frame[2] = cmd;
    frame[3] = len;
    if (len > 0U) {
        memcpy(&frame[4], payload, len);
    }

    checksum = (uint8_t)(cmd + len);
    for (i = 0U; i < len; i++) {
        checksum = (uint8_t)(checksum + payload[i]);
    }
    frame[4U + len] = checksum;
    frame[5U + len] = WIFI_PC_FRAME_TAIL;
    frame_len = (uint16_t)(WIFI_PC_FRAME_MIN_LEN + len);

    __disable_irq();
    memcpy(wifi_pc_reply_buf, frame, frame_len);
    wifi_pc_reply_len = frame_len;
    wifi_pc_reply_pending = 1U;
    __enable_irq();
    return 1U;
}

static void wifi_send_pending_pc_frame(void)
{
    uint8_t frame[96];
    uint16_t frame_len;

    __disable_irq();
    if (wifi_pc_reply_pending == 0U || wifi_pc_reply_len == 0U || wifi_pc_reply_len > sizeof(frame)) {
        wifi_pc_reply_pending = 0U;
        wifi_pc_reply_len = 0U;
        __enable_irq();
        return;
    }
    frame_len = wifi_pc_reply_len;
    memcpy(frame, wifi_pc_reply_buf, frame_len);
    wifi_pc_reply_pending = 0U;
    wifi_pc_reply_len = 0U;
    __enable_irq();

    if (Wifi.transparent_mode == 0U || Wifi_IsTcpConnected() == 0U) {
        return;
    }

    if (wifi_uart_send_dma_latest(frame, frame_len) == 0U) {
        wifi_set_error(WIFI_ERR_PAYLOAD_SEND);
    }
}

static int16_t wifi_read_int16_be(const uint8_t *data)
{
    return (int16_t)((uint16_t)((uint16_t)data[0] << 8U) | (uint16_t)data[1]);
}

static void wifi_update_ack_status(uint32_t seq, uint8_t ok, uint32_t err_count)
{
    __disable_irq();
    wifi_ack_latest.seq = seq;
    wifi_ack_latest.err_count = err_count;
    wifi_last_angle_tick = HAL_GetTick();
    wifi_tcp_stale_latched = 0U;
    if (wifi_ack_latest.rx_count < 65535U) {
        wifi_ack_latest.rx_count++;
        if (ok != 0U) {
            wifi_ack_latest.ok_count++;
        }
    }
    wifi_ack_latest.ok = (wifi_ack_latest.rx_count == wifi_ack_latest.ok_count) ? 1U : 0U;
    __enable_irq();
}

static void wifi_record_connect_fail(uint8_t step, Wifi_Error_t error)
{
    Wifi.connect_fail_step = step;
    Wifi.connect_fail_error = error;
    Wifi.connect_fail_count++;
    WifiWatch.connect_fail_step = step;
    WifiWatch.connect_fail_error = error;
    wifi_set_error(error);
}

static void pc_queue_push(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    if (data == NULL || len == 0U) {
        return;
    }

    __disable_irq();
    for (i = 0U; i < len; i++) {
        pc_rx_queue[pc_rx_tail] = data[i];
        pc_rx_tail = (uint16_t)((pc_rx_tail + 1U) % WIFI_PC_RX_QUEUE_SIZE);
        if (pc_rx_tail == pc_rx_head) {
            pc_rx_head = (uint16_t)((pc_rx_head + 1U) % WIFI_PC_RX_QUEUE_SIZE);
        }
    }
    __enable_irq();
}

static void wifi_set_status(Wifi_Status_t status)
{
    Wifi.status = status;
    Wifi.last_state_tick = HAL_GetTick();
    wifi_watch_sync_link_state();
}

static void wifi_set_error(Wifi_Error_t error)
{
    Wifi.last_error = error;
    WifiWatch.last_error = error;
}

#endif
