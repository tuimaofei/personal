#include "YIS106.h"
#include "stm32f4xx_hal.h"
#include <math.h>
#include <string.h>

#define GET_INTERNAL(hdev) ((struct YIS106_Internal *)(hdev))

#define YIS106_FRAME_HEADER1 0x59
#define YIS106_FRAME_HEADER2 0x53
#define YIS106_FRAME_MIN_LEN 7
#define YIS106_FRAME_MAX_LEN 262
#define YIS106_CRC_START_POS 2
#define YIS106_PARSE_BUF_SIZE YIS106_FRAME_MAX_LEN
#define YIS106_STREAM_BUF_SIZE (YIS106_FRAME_MAX_LEN * 2U)
#define YIS106_DATA_QUEUE_SIZE 32U
#define YIS106_RX_CHUNK_QUEUE_SIZE 4U

#define YIS106_IMU_TEMP_ID 0x01
#define YIS106_ACCEL_ID 0x10
#define YIS106_ANGLE_ID 0x20
#define YIS106_MAG_NORM_ID 0x30
#define YIS106_MAG_ID 0x31
#define YIS106_EULER_ID 0x40
#define YIS106_QUATERNION_ID 0x41
#define YIS106_UTC_ID 0x50
#define YIS106_SAMPLE_TS_ID 0x51
#define YIS106_DATA_READY_TS_ID 0x52

#define YIS106_SCALE_1E6 0.000001f
#define YIS106_SCALE_1E3 0.001f
#define YIS106_SCALE_1E2 0.01f

#define YIS106_CMD_UART_BAUD 0x02
#define YIS106_CMD_OUTPUT_RATE 0x03
#define YIS106_CMD_OUTPUT_CONTENT 0x04
#define YIS106_CMD_FUNCTION_MODE 0x4D
#define YIS106_CMD_OP_QUERY 0x00
#define YIS106_CMD_OP_WRITE_RAM 0x01
#define YIS106_CMD_OP_WRITE_FLASH 0x02
#define YIS106_CMD_SUBTYPE_ALGORITHM_MODE 0x02

#ifndef YIS106_MAG_CALIBRATION_ENABLE
#define YIS106_MAG_CALIBRATION_ENABLE 1
#endif

#define YIS106_MAG_HARD_IRON_X (-694.292f)
#define YIS106_MAG_HARD_IRON_Y (-288.267f)
#define YIS106_MAG_HARD_IRON_Z (268.732f)

#define YIS106_MAG_SOFT_IRON_XX 1.085286f
#define YIS106_MAG_SOFT_IRON_XY 0.048687f
#define YIS106_MAG_SOFT_IRON_XZ (-0.057918f)
#define YIS106_MAG_SOFT_IRON_YX 0.048687f
#define YIS106_MAG_SOFT_IRON_YY 0.932484f
#define YIS106_MAG_SOFT_IRON_YZ 0.026035f
#define YIS106_MAG_SOFT_IRON_ZX (-0.057918f)
#define YIS106_MAG_SOFT_IRON_ZY 0.026035f
#define YIS106_MAG_SOFT_IRON_ZZ 0.982230f
#define YIS106_MAG_NORM_EPS 1.0e-6f

#define YIS106_INIT_RETRY_INTERVAL_MS 1000U
#define YIS106_BAUD_CANDIDATE_COUNT 11U

typedef enum {
    YIS106_INIT_STATE_NOT_READY = 0,
    YIS106_INIT_STATE_READY
} YIS106_InitState_t;

struct YIS106_Internal {
    UART_HandleTypeDef *huart;
    uint8_t rx_dma_buf[YIS106_RX_DMA_BUF_SIZE];
    uint8_t rx_parse_buf[YIS106_PARSE_BUF_SIZE];
    uint8_t rx_stream_buf[YIS106_STREAM_BUF_SIZE];
    uint16_t rx_stream_len;
    uint8_t rx_chunk_queue[YIS106_RX_CHUNK_QUEUE_SIZE][YIS106_RX_DMA_BUF_SIZE];
    uint16_t rx_chunk_len[YIS106_RX_CHUNK_QUEUE_SIZE];
    uint32_t rx_chunk_time_us[YIS106_RX_CHUNK_QUEUE_SIZE];
    uint8_t rx_chunk_head;
    uint8_t rx_chunk_count;
    uint32_t current_receive_time_us;
    YIS106_Data_t data;
    YIS106_Data_t data_queue[YIS106_DATA_QUEUE_SIZE];
    uint8_t data_queue_head;
    uint8_t data_queue_count;
    bool data_updated;
    bool valid_frame_received;
    YIS106_InitState_t init_state;
    YIS106_StatusTypeDef last_status;
    uint32_t last_retry_tick;
    uint32_t current_baud;
    YIS106_Diagnostics_t diagnostics;
};

typedef char YIS106_PrivateStorageTooSmall[
    (sizeof(struct YIS106_Internal) <= sizeof(YIS106_HandleTypeDef)) ? 1 : -1];

static const uint32_t yis106_baud_candidates[YIS106_BAUD_CANDIDATE_COUNT] = {
    YIS106_UART_DEFAULT_BAUD,
    YIS106_UART_TARGET_BAUD,
    460800U,
    115200U,
    230400U,
    921600U,
    57600U,
    38400U,
    19200U,
    9600U,
    76800U
};

static int16_t YIS106_GetSignedShort(const uint8_t *data);
static int32_t YIS106_GetSignedInt(const uint8_t *data);
static uint32_t YIS106_GetUnsignedInt(const uint8_t *data);
static uint16_t YIS106_CalcChecksum(const uint8_t *data, uint16_t len);
static void YIS106_UpdateCalibratedMagNorm(YIS106_Data_t *data);
static void YIS106_ResetProtocolState(struct YIS106_Internal *internal, UART_HandleTypeDef *huart);
static bool YIS106_TryInit(struct YIS106_Internal *internal);
static bool YIS106_TryInitAtBaud(struct YIS106_Internal *internal, uint32_t baud);
static bool YIS106_SyncBaudToTarget(struct YIS106_Internal *internal, uint32_t current_baud);
static HAL_StatusTypeDef YIS106_SetUartBaud(struct YIS106_Internal *internal, uint32_t baud);
static void YIS106_ProcessPending(struct YIS106_Internal *internal);
static void YIS106_ClearDataQueue(struct YIS106_Internal *internal);
static void YIS106_PushDataSample(struct YIS106_Internal *internal);
static bool YIS106_PopDataSample(struct YIS106_Internal *internal, YIS106_Data_t *output);
static void YIS106_SetInitStatus(struct YIS106_Internal *internal, YIS106_StatusTypeDef status);
static YIS106_StatusTypeDef YIS106_SendCommand(struct YIS106_Internal *internal,
                                               uint8_t data_class,
                                               uint8_t operation,
                                               const uint8_t *payload,
                                               uint16_t payload_len);
static YIS106_StatusTypeDef YIS106_AppendAndParse(struct YIS106_Internal *internal, const uint8_t *data, uint16_t len);
static YIS106_StatusTypeDef YIS106_ParseFrame(struct YIS106_Internal *internal, const uint8_t *frame, uint16_t len);
static YIS106_StatusTypeDef YIS106_ParsePayload(struct YIS106_Internal *internal, const uint8_t *payload, uint16_t payload_len);

YIS106_StatusTypeDef YIS106_Begin(YIS106_HandleTypeDef *hdev,
                                  UART_HandleTypeDef *imu_uart)
{
    struct YIS106_Internal *internal;
    uint32_t now;

    if (hdev == 0 || imu_uart == 0) {
        return YIS106_ERROR_PARAM;
    }

    internal = GET_INTERNAL(hdev);
    memset(internal, 0, sizeof(*internal));
    internal->huart = imu_uart;
    internal->init_state = YIS106_INIT_STATE_NOT_READY;
    internal->last_status = YIS106_OK;
    internal->current_baud = YIS106_UART_DEFAULT_BAUD;

    now = HAL_GetTick();
    internal->last_retry_tick = now - YIS106_INIT_RETRY_INTERVAL_MS;

    return YIS106_OK;
}

void YIS106_Task(YIS106_HandleTypeDef *hdev)
{
    struct YIS106_Internal *internal;
    uint32_t now;

    if (hdev == 0) {
        return;
    }

    internal = GET_INTERNAL(hdev);
    YIS106_ProcessPending(internal);
    if (internal->init_state == YIS106_INIT_STATE_READY) {
        return;
    }

    now = HAL_GetTick();
    if ((now - internal->last_retry_tick) >= YIS106_INIT_RETRY_INTERVAL_MS) {
        internal->last_retry_tick = now;
        (void)YIS106_TryInit(internal);
    }
}

bool YIS106_IsReady(YIS106_HandleTypeDef *hdev)
{
    struct YIS106_Internal *internal;

    if (hdev == 0) {
        return false;
    }

    internal = GET_INTERNAL(hdev);
    return internal->init_state == YIS106_INIT_STATE_READY;
}

bool YIS106_IsRxUart(YIS106_HandleTypeDef *hdev, UART_HandleTypeDef *huart)
{
    struct YIS106_Internal *internal;

    if (hdev == 0 || huart == 0) {
        return false;
    }

    internal = GET_INTERNAL(hdev);
    return internal->huart == huart;
}

static void YIS106_ResetProtocolState(struct YIS106_Internal *internal, UART_HandleTypeDef *huart)
{
    if (internal == 0) {
        return;
    }

    internal->huart = huart;
    memset(internal->rx_dma_buf, 0, sizeof(internal->rx_dma_buf));
    memset(internal->rx_parse_buf, 0, sizeof(internal->rx_parse_buf));
    memset(internal->rx_stream_buf, 0, sizeof(internal->rx_stream_buf));
    memset(&internal->data, 0, sizeof(internal->data));
    internal->rx_stream_len = 0U;
    internal->rx_chunk_head = 0U;
    internal->rx_chunk_count = 0U;
    YIS106_ClearDataQueue(internal);
    internal->valid_frame_received = false;
}

static void YIS106_ClearDataQueue(struct YIS106_Internal *internal)
{
    if (internal == 0) {
        return;
    }

    memset(internal->data_queue, 0, sizeof(internal->data_queue));
    internal->data_queue_head = 0U;
    internal->data_queue_count = 0U;
    internal->data_updated = false;
}

static void YIS106_PushDataSample(struct YIS106_Internal *internal)
{
    uint8_t tail;

    if (internal == 0) {
        return;
    }

    internal->data.host_receive_timestamp_us = internal->current_receive_time_us;
    __disable_irq();
    if (internal->data_queue_count >= YIS106_DATA_QUEUE_SIZE) {
        internal->diagnostics.queue_overflow_count++;
        internal->data_queue_head = (uint8_t)((internal->data_queue_head + 1U) % YIS106_DATA_QUEUE_SIZE);
        internal->data_queue_count = (uint8_t)(YIS106_DATA_QUEUE_SIZE - 1U);
    }

    tail = (uint8_t)((internal->data_queue_head + internal->data_queue_count) % YIS106_DATA_QUEUE_SIZE);
    memcpy(&internal->data_queue[tail], &internal->data, sizeof(internal->data_queue[tail]));
    internal->data_queue_count++;
    internal->data_updated = true;
    internal->diagnostics.valid_sample_count++;
    __enable_irq();
}

static bool YIS106_PopDataSample(struct YIS106_Internal *internal, YIS106_Data_t *output)
{
    if (internal == 0 || output == 0) {
        return false;
    }

    __disable_irq();
    if (internal->data_queue_count == 0U) {
        internal->data_updated = false;
        __enable_irq();
        return false;
    }

    memcpy(output, &internal->data_queue[internal->data_queue_head], sizeof(*output));
    internal->data_queue_head = (uint8_t)((internal->data_queue_head + 1U) % YIS106_DATA_QUEUE_SIZE);
    internal->data_queue_count--;
    internal->data_updated = (internal->data_queue_count > 0U);
    __enable_irq();

    return true;
}

static bool YIS106_TryInit(struct YIS106_Internal *internal)
{
    uint32_t i;

    for (i = 0U; i < YIS106_BAUD_CANDIDATE_COUNT; i++) {
        uint32_t j;
        bool already_tried = false;

        for (j = 0U; j < i; j++) {
            if (yis106_baud_candidates[j] == yis106_baud_candidates[i]) {
                already_tried = true;
                break;
            }
        }

        if (!already_tried && YIS106_TryInitAtBaud(internal, yis106_baud_candidates[i])) {
            return true;
        }
    }

    return false;
}

static bool YIS106_TryInitAtBaud(struct YIS106_Internal *internal, uint32_t baud)
{
    YIS106_HandleTypeDef *hdev = (YIS106_HandleTypeDef *)internal;
    YIS106_StatusTypeDef status;

    if (YIS106_SetUartBaud(internal, baud) != HAL_OK) {
        YIS106_SetInitStatus(internal, YIS106_ERROR_HAL);
        return false;
    }

    YIS106_ResetProtocolState(internal, internal->huart);

    if (!YIS106_SyncBaudToTarget(internal, baud)) {
        return false;
    }

    (void)HAL_UART_AbortReceive(internal->huart);
    YIS106_ResetProtocolState(internal, internal->huart);

    status = YIS106_Configure(hdev);
    if (status != YIS106_OK) {
        YIS106_SetInitStatus(internal, status);
        return false;
    }

    status = YIS106_StartReceive(hdev);
    if (status != YIS106_OK) {
        YIS106_SetInitStatus(internal, status);
        return false;
    }

    internal->init_state = YIS106_INIT_STATE_READY;
    internal->last_status = YIS106_OK;
    return true;
}

static bool YIS106_SyncBaudToTarget(struct YIS106_Internal *internal, uint32_t current_baud)
{
#if (YIS106_UART_SYNC_TO_TARGET_BAUD != 0)
    YIS106_HandleTypeDef *hdev = (YIS106_HandleTypeDef *)internal;
    YIS106_UartBaud_t target_baud_code;
    YIS106_StatusTypeDef status;

    if (current_baud == YIS106_UART_TARGET_BAUD) {
        return true;
    }

    if (!YIS106_GetUartBaudCode(YIS106_UART_TARGET_BAUD, &target_baud_code)) {
        YIS106_SetInitStatus(internal, YIS106_ERROR_PARAM);
        return false;
    }

    (void)HAL_UART_AbortReceive(internal->huart);

    status = YIS106_SetUartBaudRate(hdev,
                                    target_baud_code,
                                    (YIS106_UART_BAUD_SAVE_TO_FLASH != 0));
    if (status != YIS106_OK) {
        YIS106_SetInitStatus(internal, status);
        return false;
    }

    HAL_Delay(20U);

    if (YIS106_SetUartBaud(internal, YIS106_UART_TARGET_BAUD) != HAL_OK) {
        YIS106_SetInitStatus(internal, YIS106_ERROR_HAL);
        return false;
    }

    YIS106_ResetProtocolState(internal, internal->huart);

    status = YIS106_StartReceive(hdev);
    if (status != YIS106_OK) {
        YIS106_SetInitStatus(internal, status);
        return false;
    }

#else
    (void)current_baud;
#endif

    return true;
}

static HAL_StatusTypeDef YIS106_SetUartBaud(struct YIS106_Internal *internal, uint32_t baud)
{
    HAL_StatusTypeDef status;

    if (internal == 0 || internal->huart == 0) {
        return HAL_ERROR;
    }

    (void)HAL_UART_AbortReceive(internal->huart);

    if (internal->huart->Init.BaudRate == baud && internal->current_baud == baud) {
        return HAL_OK;
    }

    internal->huart->Init.BaudRate = baud;
    status = HAL_UART_Init(internal->huart);
    if (status == HAL_OK) {
        internal->current_baud = baud;
    }

    return status;
}

static void YIS106_SetInitStatus(struct YIS106_Internal *internal, YIS106_StatusTypeDef status)
{
    internal->init_state = YIS106_INIT_STATE_NOT_READY;
    internal->last_status = status;
}

YIS106_StatusTypeDef YIS106_Configure(YIS106_HandleTypeDef *hdev)
{
    YIS106_StatusTypeDef status;
    bool save_to_flash = (YIS106_CONFIG_SAVE_TO_FLASH != 0);

#if (YIS106_USE_MAG != 0)
    status = YIS106_SetMagReferenceHeading(hdev,
                                           (YIS106_CONFIG_MAG_REFERENCE_HEADING != 0),
                                           save_to_flash);
#else
    status = YIS106_SetAlgorithmMode(hdev, YIS106_ALGORITHM_VRU_6AXIS, save_to_flash);
#endif
    if (status != YIS106_OK) {
        return status;
    }

    status = YIS106_SetOutputRate(hdev, (YIS106_OutputRate_t)YIS106_CONFIG_OUTPUT_RATE, save_to_flash);
    if (status != YIS106_OK) {
        return status;
    }

#if (YIS106_USE_MAG != 0)
    return YIS106_SetOutputContent(hdev, (uint16_t)YIS106_OUTPUT_MASK_9AXIS_ALL, save_to_flash);
#else
    return YIS106_SetOutputContent(hdev, (uint16_t)YIS106_OUTPUT_MASK_6AXIS_ALL, save_to_flash);
#endif
}

YIS106_StatusTypeDef YIS106_SetOutputRate(YIS106_HandleTypeDef *hdev, YIS106_OutputRate_t rate, bool save_to_flash)
{
    struct YIS106_Internal *internal;
    uint8_t payload = (uint8_t)rate;

    if (hdev == 0) {
        return YIS106_ERROR_PARAM;
    }

    internal = GET_INTERNAL(hdev);
    return YIS106_SendCommand(internal,
                              YIS106_CMD_OUTPUT_RATE,
                              save_to_flash ? YIS106_CMD_OP_WRITE_FLASH : YIS106_CMD_OP_WRITE_RAM,
                              &payload,
                              sizeof(payload));
}

YIS106_StatusTypeDef YIS106_SetOutputContent(YIS106_HandleTypeDef *hdev, uint16_t output_mask, bool save_to_flash)
{
    struct YIS106_Internal *internal;
    uint8_t payload[2];

    if (hdev == 0) {
        return YIS106_ERROR_PARAM;
    }

    payload[0] = (uint8_t)(output_mask & 0xFFU);
    payload[1] = (uint8_t)(output_mask >> 8);

    internal = GET_INTERNAL(hdev);
    return YIS106_SendCommand(internal,
                              YIS106_CMD_OUTPUT_CONTENT,
                              save_to_flash ? YIS106_CMD_OP_WRITE_FLASH : YIS106_CMD_OP_WRITE_RAM,
                              payload,
                              sizeof(payload));
}

YIS106_StatusTypeDef YIS106_SetAlgorithmMode(YIS106_HandleTypeDef *hdev, YIS106_AlgorithmMode_t mode, bool save_to_flash)
{
    struct YIS106_Internal *internal;
    uint8_t payload[2];

    if (hdev == 0) {
        return YIS106_ERROR_PARAM;
    }

    payload[0] = YIS106_CMD_SUBTYPE_ALGORITHM_MODE;
    payload[1] = (uint8_t)mode;

    internal = GET_INTERNAL(hdev);
    return YIS106_SendCommand(internal,
                              YIS106_CMD_FUNCTION_MODE,
                              save_to_flash ? YIS106_CMD_OP_WRITE_FLASH : YIS106_CMD_OP_WRITE_RAM,
                              payload,
                              sizeof(payload));
}

YIS106_StatusTypeDef YIS106_SetMagReferenceHeading(YIS106_HandleTypeDef *hdev, bool enable, bool save_to_flash)
{
    return YIS106_SetAlgorithmMode(hdev,
                                   enable ? YIS106_ALGORITHM_AHRS_9AXIS : YIS106_ALGORITHM_VRU_6AXIS,
                                   save_to_flash);
}

YIS106_StatusTypeDef YIS106_SetUartBaudRate(YIS106_HandleTypeDef *hdev, YIS106_UartBaud_t baud, bool save_to_flash)
{
    struct YIS106_Internal *internal;
    uint8_t payload = (uint8_t)baud;

    if (hdev == 0) {
        return YIS106_ERROR_PARAM;
    }

    internal = GET_INTERNAL(hdev);
    return YIS106_SendCommand(internal,
                              YIS106_CMD_UART_BAUD,
                              save_to_flash ? YIS106_CMD_OP_WRITE_FLASH : YIS106_CMD_OP_WRITE_RAM,
                              &payload,
                              sizeof(payload));
}

bool YIS106_GetUartBaudCode(uint32_t baud, YIS106_UartBaud_t *baud_code)
{
    if (baud_code == 0) {
        return false;
    }

    switch (baud) {
    case 9600U:
        *baud_code = YIS106_UART_BAUD_9600;
        return true;
    case 19200U:
        *baud_code = YIS106_UART_BAUD_19200;
        return true;
    case 38400U:
        *baud_code = YIS106_UART_BAUD_38400;
        return true;
    case 57600U:
        *baud_code = YIS106_UART_BAUD_57600;
        return true;
    case 76800U:
        *baud_code = YIS106_UART_BAUD_76800;
        return true;
    case 115200U:
        *baud_code = YIS106_UART_BAUD_115200;
        return true;
    case 230400U:
        *baud_code = YIS106_UART_BAUD_230400;
        return true;
    case 460800U:
        *baud_code = YIS106_UART_BAUD_460800;
        return true;
    case 921600U:
        *baud_code = YIS106_UART_BAUD_921600;
        return true;
    default:
        return false;
    }
}

YIS106_StatusTypeDef YIS106_StartReceive(YIS106_HandleTypeDef *hdev)
{
    struct YIS106_Internal *internal;
    HAL_StatusTypeDef status;

    if (hdev == 0) {
        return YIS106_ERROR_PARAM;
    }

    internal = GET_INTERNAL(hdev);
    status = HAL_UARTEx_ReceiveToIdle_DMA(internal->huart,
                                          internal->rx_dma_buf,
                                          YIS106_RX_DMA_BUF_SIZE);

    if (status != HAL_OK) {
        internal->diagnostics.rx_restart_error_count++;
        return YIS106_ERROR_HAL;
    }

    return YIS106_OK;
}

static void YIS106_ProcessPending(struct YIS106_Internal *internal)
{
    uint8_t chunk[YIS106_RX_DMA_BUF_SIZE];
    uint16_t len;

    while (internal->rx_chunk_count > 0U) {
        __disable_irq();
        len = internal->rx_chunk_len[internal->rx_chunk_head];
        internal->current_receive_time_us = internal->rx_chunk_time_us[internal->rx_chunk_head];
        memcpy(chunk, internal->rx_chunk_queue[internal->rx_chunk_head], len);
        internal->rx_chunk_head = (uint8_t)((internal->rx_chunk_head + 1U) % YIS106_RX_CHUNK_QUEUE_SIZE);
        internal->rx_chunk_count--;
        __enable_irq();
        (void)YIS106_AppendAndParse(internal, chunk, len);
    }
}

YIS106_StatusTypeDef YIS106_RxEventCallback(YIS106_HandleTypeDef *hdev, const uint8_t *data,
                                            uint16_t len, uint32_t receive_time_us)
{
    struct YIS106_Internal *internal;
    uint8_t tail;
    YIS106_StatusTypeDef result = YIS106_OK;

    if (hdev == 0 || data == 0 || len == 0U || len > YIS106_RX_DMA_BUF_SIZE) {
        return YIS106_ERROR_PARAM;
    }

    internal = GET_INTERNAL(hdev);
    if (internal->rx_chunk_count >= YIS106_RX_CHUNK_QUEUE_SIZE) {
        internal->diagnostics.queue_overflow_count++;
        result = YIS106_ERROR_HAL;
    } else {
        tail = (uint8_t)((internal->rx_chunk_head + internal->rx_chunk_count) %
                         YIS106_RX_CHUNK_QUEUE_SIZE);
        memcpy(internal->rx_chunk_queue[tail], data, len);
        internal->rx_chunk_len[tail] = len;
        internal->rx_chunk_time_us[tail] = receive_time_us;
        internal->rx_chunk_count++;
    }

    if (YIS106_StartReceive(hdev) != YIS106_OK) {
        result = YIS106_ERROR_HAL;
    }
    return result;
}

bool YIS106_GetData(YIS106_HandleTypeDef *hdev, YIS106_Data_t *output)
{
    struct YIS106_Internal *internal;

    if (hdev == 0 || output == 0) {
        return false;
    }

    internal = GET_INTERNAL(hdev);
    return YIS106_PopDataSample(internal, output);
}

bool YIS106_TakeValidFrame(YIS106_HandleTypeDef *hdev)
{
    struct YIS106_Internal *internal;
    bool valid_frame_received;

    if (hdev == 0) {
        return false;
    }

    internal = GET_INTERNAL(hdev);

    __disable_irq();
    valid_frame_received = internal->valid_frame_received;
    internal->valid_frame_received = false;
    __enable_irq();

    return valid_frame_received;
}

const uint8_t *YIS106_GetRxBuffer(YIS106_HandleTypeDef *hdev)
{
    struct YIS106_Internal *internal;

    if (hdev == 0) {
        return 0;
    }

    internal = GET_INTERNAL(hdev);
    return internal->rx_dma_buf;
}

bool YIS106_GetDiagnostics(YIS106_HandleTypeDef *hdev, YIS106_Diagnostics_t *output)
{
    struct YIS106_Internal *internal;

    if (hdev == 0 || output == 0) {
        return false;
    }

    internal = GET_INTERNAL(hdev);
    __disable_irq();
    *output = internal->diagnostics;
    __enable_irq();
    return true;
}

static int16_t YIS106_GetSignedShort(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static int32_t YIS106_GetSignedInt(const uint8_t *data)
{
    return (int32_t)((uint32_t)data[0] |
                    ((uint32_t)data[1] << 8) |
                    ((uint32_t)data[2] << 16) |
                    ((uint32_t)data[3] << 24));
}

static uint32_t YIS106_GetUnsignedInt(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static uint16_t YIS106_CalcChecksum(const uint8_t *data, uint16_t len)
{
    uint8_t check_a = 0;
    uint8_t check_b = 0;
    uint16_t i;

    for (i = 0; i < len; i++) {
        check_a = (uint8_t)(check_a + data[i]);
        check_b = (uint8_t)(check_b + check_a);
    }

    return (uint16_t)(((uint16_t)check_b << 8) | check_a);
}

static void YIS106_UpdateCalibratedMagNorm(YIS106_Data_t *data)
{
#if (YIS106_MAG_CALIBRATION_ENABLE != 0)
    float mx0;
    float my0;
    float mz0;
    float mx1;
    float my1;
    float mz1;
    float norm;

    if (data == 0 || !data->mag_valid) {
        return;
    }

    mx0 = data->mag_x - YIS106_MAG_HARD_IRON_X;
    my0 = data->mag_y - YIS106_MAG_HARD_IRON_Y;
    mz0 = data->mag_z - YIS106_MAG_HARD_IRON_Z;

    mx1 = YIS106_MAG_SOFT_IRON_XX * mx0 +
          YIS106_MAG_SOFT_IRON_XY * my0 +
          YIS106_MAG_SOFT_IRON_XZ * mz0;
    my1 = YIS106_MAG_SOFT_IRON_YX * mx0 +
          YIS106_MAG_SOFT_IRON_YY * my0 +
          YIS106_MAG_SOFT_IRON_YZ * mz0;
    mz1 = YIS106_MAG_SOFT_IRON_ZX * mx0 +
          YIS106_MAG_SOFT_IRON_ZY * my0 +
          YIS106_MAG_SOFT_IRON_ZZ * mz0;

    norm = sqrtf(mx1 * mx1 + my1 * my1 + mz1 * mz1);
    if (norm <= YIS106_MAG_NORM_EPS) {
        data->mag_norm_valid = false;
        data->mag_cal_valid = false;
        return;
    }

    data->mag_cal_x = mx1;
    data->mag_cal_y = my1;
    data->mag_cal_z = mz1;
    data->mag_cal_norm = norm;
    data->mag_cal_valid = true;
    data->mag_norm_x = mx1 / norm;
    data->mag_norm_y = my1 / norm;
    data->mag_norm_z = mz1 / norm;
    data->mag_norm_valid = true;
#else
    (void)data;
#endif
}

static YIS106_StatusTypeDef YIS106_SendCommand(struct YIS106_Internal *internal,
                                               uint8_t data_class,
                                               uint8_t operation,
                                               const uint8_t *payload,
                                               uint16_t payload_len)
{
    uint8_t frame[2U + 3U + 16U + 2U];
    uint16_t control;
    uint16_t checksum;
    HAL_StatusTypeDef status;

    if (internal == 0 || internal->huart == 0 || payload_len > 16U ||
        (payload_len > 0U && payload == 0) || operation > 0x07U) {
        return YIS106_ERROR_PARAM;
    }

    control = (uint16_t)(((uint16_t)payload_len << 3) | operation);

    frame[0] = YIS106_FRAME_HEADER1;
    frame[1] = YIS106_FRAME_HEADER2;
    frame[2] = data_class;
    frame[3] = (uint8_t)(control & 0xFFU);
    frame[4] = (uint8_t)(control >> 8);
    if (payload_len > 0U) {
        memcpy(&frame[5], payload, payload_len);
    }

    checksum = YIS106_CalcChecksum(&frame[2], (uint16_t)(3U + payload_len));
    frame[5U + payload_len] = (uint8_t)(checksum & 0xFFU);
    frame[6U + payload_len] = (uint8_t)(checksum >> 8);

    status = HAL_UART_Transmit(internal->huart, frame, (uint16_t)(7U + payload_len), 100U);
    HAL_Delay(20U);

    return (status == HAL_OK) ? YIS106_OK : YIS106_ERROR_HAL;
}

static YIS106_StatusTypeDef YIS106_AppendAndParse(struct YIS106_Internal *internal, const uint8_t *data, uint16_t len)
{
    uint16_t pos = 0;
    YIS106_StatusTypeDef status = YIS106_OK;

    if ((uint32_t)internal->rx_stream_len + len > YIS106_STREAM_BUF_SIZE) {
        internal->rx_stream_len = 0;
    }

    memcpy(&internal->rx_stream_buf[internal->rx_stream_len], data, len);
    internal->rx_stream_len = (uint16_t)(internal->rx_stream_len + len);

    while (pos < internal->rx_stream_len) {
        uint8_t payload_len;
        uint16_t total_frame_len;

        if (internal->rx_stream_buf[pos] != YIS106_FRAME_HEADER1) {
            pos++;
            continue;
        }

        if ((pos + 1U) >= internal->rx_stream_len) {
            break;
        }

        if (internal->rx_stream_buf[pos + 1U] != YIS106_FRAME_HEADER2) {
            pos++;
            continue;
        }

        if ((pos + 4U) >= internal->rx_stream_len) {
            break;
        }

        payload_len = internal->rx_stream_buf[pos + 4U];
        total_frame_len = (uint16_t)payload_len + YIS106_FRAME_MIN_LEN;

        if (total_frame_len > YIS106_FRAME_MAX_LEN) {
            pos++;
            continue;
        }

        if ((pos + total_frame_len) > internal->rx_stream_len) {
            break;
        }

        memcpy(internal->rx_parse_buf, &internal->rx_stream_buf[pos], total_frame_len);
        status = YIS106_ParseFrame(internal, internal->rx_parse_buf, total_frame_len);
        pos = (uint16_t)(pos + total_frame_len);
    }

    if (pos > 0U) {
        internal->rx_stream_len = (uint16_t)(internal->rx_stream_len - pos);
        if (internal->rx_stream_len > 0U) {
            memmove(internal->rx_stream_buf, &internal->rx_stream_buf[pos], internal->rx_stream_len);
        }
    }

    return status;
}

static YIS106_StatusTypeDef YIS106_ParseFrame(struct YIS106_Internal *internal, const uint8_t *frame, uint16_t len)
{
    uint8_t payload_len;
    uint16_t calc_crc;
    uint16_t recv_crc;
    YIS106_StatusTypeDef status;

    if (frame[0] != YIS106_FRAME_HEADER1 || frame[1] != YIS106_FRAME_HEADER2) {
        return YIS106_ERROR_PARAM;
    }

    payload_len = frame[4];
    if (len != ((uint16_t)payload_len + YIS106_FRAME_MIN_LEN)) {
        internal->diagnostics.length_error_count++;
        return YIS106_ERROR_FRAME_LEN;
    }

    calc_crc = YIS106_CalcChecksum(&frame[YIS106_CRC_START_POS], (uint16_t)payload_len + 3U);
    recv_crc = (uint16_t)(((uint16_t)frame[len - 1U] << 8) | frame[len - 2U]);

    if (calc_crc != recv_crc) {
        internal->diagnostics.crc_error_count++;
        return YIS106_ERROR_CRC;
    }

    status = YIS106_ParsePayload(internal, &frame[5], payload_len);
    if (status != YIS106_OK) {
        return status;
    }

    internal->valid_frame_received = true;
    return YIS106_OK;
}

static YIS106_StatusTypeDef YIS106_ParsePayload(struct YIS106_Internal *internal, const uint8_t *payload, uint16_t payload_len)
{
    YIS106_Data_t *data = &internal->data;
    uint16_t pos = 0;
    bool updated = false;
    bool accel_updated = false;
    bool angle_updated = false;
    bool quat_updated = false;
    bool mag_updated = false;
    bool mag_raw_updated = false;

    memset(data, 0, sizeof(*data));

    while (pos < payload_len) {
        uint8_t data_id;
        uint8_t data_len;
        const uint8_t *data_ptr;

        if ((pos + 2U) > payload_len) {
            break;
        }

        data_id = payload[pos];
        data_len = payload[pos + 1U];
        data_ptr = &payload[pos + 2U];

        if ((pos + 2U + data_len) > payload_len) {
            break;
        }

        switch (data_id) {
        case YIS106_IMU_TEMP_ID:
            if (data_len == 2U) {
                data->imu_temp = (float)YIS106_GetSignedShort(data_ptr) * YIS106_SCALE_1E2;
                data->imu_temp_valid = true;
            }
            break;

        case YIS106_ACCEL_ID:
            if (data_len == 12U) {
                data->accel_x = (float)YIS106_GetSignedInt(data_ptr) * YIS106_SCALE_1E6;
                data->accel_y = (float)YIS106_GetSignedInt(data_ptr + 4U) * YIS106_SCALE_1E6;
                data->accel_z = (float)YIS106_GetSignedInt(data_ptr + 8U) * YIS106_SCALE_1E6;
                data->accel_valid = true;
                accel_updated = true;
                updated = true;
            }
            break;

        case YIS106_ANGLE_ID:
            if (data_len == 12U) {
                data->angle_x = (float)YIS106_GetSignedInt(data_ptr) * YIS106_SCALE_1E6;
                data->angle_y = (float)YIS106_GetSignedInt(data_ptr + 4U) * YIS106_SCALE_1E6;
                data->angle_z = (float)YIS106_GetSignedInt(data_ptr + 8U) * YIS106_SCALE_1E6;
                data->angle_valid = true;
                angle_updated = true;
                updated = true;
            }
            break;

        case YIS106_MAG_NORM_ID:
            if (data_len == 12U) {
                data->mag_norm_x = (float)YIS106_GetSignedInt(data_ptr) * YIS106_SCALE_1E6;
                data->mag_norm_y = (float)YIS106_GetSignedInt(data_ptr + 4U) * YIS106_SCALE_1E6;
                data->mag_norm_z = (float)YIS106_GetSignedInt(data_ptr + 8U) * YIS106_SCALE_1E6;
                data->mag_norm_valid = true;
                mag_updated = true;
                updated = true;
            }
            break;

        case YIS106_MAG_ID:
            if (data_len == 12U) {
                data->mag_x = (float)YIS106_GetSignedInt(data_ptr) * YIS106_SCALE_1E3;
                data->mag_y = (float)YIS106_GetSignedInt(data_ptr + 4U) * YIS106_SCALE_1E3;
                data->mag_z = (float)YIS106_GetSignedInt(data_ptr + 8U) * YIS106_SCALE_1E3;
                data->mag_valid = true;
                mag_updated = true;
                mag_raw_updated = true;
                updated = true;
            }
            break;

        case YIS106_EULER_ID:
            if (data_len == 12U) {
                data->pitch = (float)YIS106_GetSignedInt(data_ptr) * YIS106_SCALE_1E6;
                data->roll = (float)YIS106_GetSignedInt(data_ptr + 4U) * YIS106_SCALE_1E6;
                data->yaw = (float)YIS106_GetSignedInt(data_ptr + 8U) * YIS106_SCALE_1E6;
                data->euler_valid = true;
            }
            break;

        case YIS106_QUATERNION_ID:
            if (data_len == 16U) {
                data->q0 = (float)YIS106_GetSignedInt(data_ptr) * YIS106_SCALE_1E6;
                data->q1 = (float)YIS106_GetSignedInt(data_ptr + 4U) * YIS106_SCALE_1E6;
                data->q2 = (float)YIS106_GetSignedInt(data_ptr + 8U) * YIS106_SCALE_1E6;
                data->q3 = (float)YIS106_GetSignedInt(data_ptr + 12U) * YIS106_SCALE_1E6;
                data->quaternion_valid = true;
                quat_updated = true;
            }
            break;

        case YIS106_UTC_ID:
            if (data_len == 11U) {
                data->utc.msecond = YIS106_GetUnsignedInt(data_ptr);
                data->utc.year = data_ptr[4U];
                data->utc.month = data_ptr[6U];
                data->utc.day = data_ptr[7U];
                data->utc.hour = data_ptr[8U];
                data->utc.minute = data_ptr[9U];
                data->utc.second = data_ptr[10U];
                data->utc_valid = true;
            }
            break;

        case YIS106_SAMPLE_TS_ID:
            if (data_len == 4U) {
                data->sample_timestamp = YIS106_GetUnsignedInt(data_ptr);
                data->timestamp_valid = true;
                data->sample_timestamp_valid = true;
            }
            break;

        case YIS106_DATA_READY_TS_ID:
            if (data_len == 4U) {
                data->data_ready_timestamp = YIS106_GetUnsignedInt(data_ptr);
                data->timestamp_valid = true;
                data->data_ready_timestamp_valid = true;
            }
            break;

        default:
            break;
        }

        pos = (uint16_t)(pos + 2U + data_len);
    }

    if (mag_raw_updated) {
        YIS106_UpdateCalibratedMagNorm(data);
    }

#if (YIS106_USE_MAG != 0)
    if (updated && data->accel_valid && data->angle_valid && data->quaternion_valid &&
        (data->mag_valid || data->mag_norm_valid) &&
        accel_updated && angle_updated && quat_updated && mag_updated) {
        YIS106_PushDataSample(internal);
    }
#else
    (void)mag_updated;
    if (updated && data->accel_valid && data->angle_valid && data->quaternion_valid &&
        accel_updated && angle_updated && quat_updated) {
        YIS106_PushDataSample(internal);
    }
#endif

    return YIS106_OK;
}
