# STM32F405 Dual-IMU Validation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make `test` acquire ICM45686 over SPI1 and YIS106 over USART1, run both raw streams through the exact same current six-axis attitude implementation, and emit/record diagnostics over USART3.

**Architecture:** Keep the newly generated STM32F405 HAL/CubeMX project as the base. One application orchestrator owns two independent `IMU_Attitude_t` instances, while focused modules own ICM communication/health, axis mapping/timing, YIS parsing, and fixed-schema telemetry. YIS built-in attitude remains reference-only.

**Tech Stack:** STM32F405RGT6, STM32CubeF4 HAL 1.28.3, Keil MDK project, C99 host tests with MinGW GCC, Python 3.11 `unittest`, NumPy, pyserial, VOFA JustFloat.

---

## Current generated baseline

The user regenerated `test` on 2026-07-13. Preserve CAN1 and all unrelated generated settings. The current dual-IMU gaps are explicit:

- PA4 chip select is not configured;
- SPI1 is 42 MHz, above the ICM45686 24 MHz maximum;
- USART1 is 115200 and has no RX DMA;
- USART3 PC10/PB11 is absent;
- generated HAL SPI/UART sources and Keil entries now exist;
- CubeMX and Keil command-line executables are not currently discoverable on PATH or common install paths.

Use SPI prescaler 8, giving 10.5 MHz from the 84 MHz APB2 SPI clock. This prioritizes communication margin for the reported intermittent ICM fault and is far above the bandwidth required for a 200 Hz 15-byte transaction.

## Final file structure

### Generated/HAL integration

- Modify: `test/test.ioc` — authoritative pin, DMA, NVIC, baud, and SPI settings.
- Modify: `test/Core/Inc/main.h` — PA4 ICM CS definition.
- Modify: `test/Core/Inc/stm32f4xx_hal_conf.h` — retain HAL SPI/UART/DMA enablement.
- Modify: `test/Core/Inc/stm32f4xx_it.h` — DMA2 Stream2 and USART1 handlers.
- Modify: `test/Core/Src/main.c` — initialize peripherals and call the application task only.
- Modify: `test/Core/Src/gpio.c` — PA4 output high at startup.
- Modify: `test/Core/Src/spi.c` — SPI1 mode 0, prescaler 8.
- Modify: `test/Core/Src/usart.c` — USART1 460800 with RX DMA2 Stream2 Channel4; USART3 921600.
- Create: `test/Core/Inc/dma.h` and `test/Core/Src/dma.c` — DMA2 clock/IRQ setup.
- Modify: `test/Core/Src/stm32f4xx_it.c` — HAL IRQ forwarding and YIS Receive-to-Idle callback.
- Modify: `test/MDK-ARM/test.uvprojx` — all application and HAL source entries.

### Application modules

- Create: `test/Core/Inc/imu_attitude.h`, `test/Core/Src/imu_attitude.c` — byte-equivalent copies of the approved current algorithm.
- Create: `test/Core/Inc/YIS106.h`, `test/Core/Src/YIS106.c` — HAL UART DMA parser plus diagnostics accessor.
- Create: `test/Core/Inc/icm45686.h`, `test/Core/Src/icm45686.c` — HAL SPI driver, DRDY check, sample classification, diagnostics.
- Create: `test/Core/Inc/axis_map.h`, `test/Core/Src/axis_map.c` — one explicit 3x3 transform per sensor, identity initially.
- Create: `test/Core/Inc/sample_scheduler.h`, `test/Core/Src/sample_scheduler.c` — wrap-safe 200 Hz scheduling and timestamp validation.
- Create: `test/Core/Inc/time_us.h`, `test/Core/Src/time_us.c` — DWT microsecond clock.
- Create: `test/Core/Inc/vofa.h`, `test/Core/Src/vofa.c` — generic HAL UART JustFloat sender.
- Create: `test/Core/Inc/dual_imu_telemetry.h`, `test/Core/Src/dual_imu_telemetry.c` — fixed 51-float frame packing.
- Create: `test/Core/Inc/dual_imu_app.h`, `test/Core/Src/dual_imu_app.c` — two pipelines, shared start gate, independent attitude state.

### Tests and tools

- Create: `test/tests/test_project_contract.py` — `.ioc`, HAL, Keil, and exact-algorithm contract.
- Create: `test/tests/host/fake_hal/stm32f4xx_hal.h` and `main.h` — link-time HAL fakes.
- Create: `test/tests/host/test_axis_map.c`.
- Create: `test/tests/host/test_sample_scheduler.c`.
- Create: `test/tests/host/test_dual_attitude.c`.
- Create: `test/tests/host/test_icm45686.c`.
- Create: `test/tests/host/test_dual_imu_app.c`.
- Create: `test/tests/host/test_dual_imu_telemetry.c`.
- Create: `test/tests/run_host_tests.ps1` — builds/runs all current algorithm and new C tests.
- Create: `test/tools/dual_imu_schema.py` — authoritative column names.
- Create: `test/tools/capture_dual_imu.py` — serial capture to immutable CSV.
- Create: `test/tools/analyze_dual_imu.py` — timing, fault, quaternion, and installation analysis.
- Create: `test/tests/test_dual_imu_tools.py`.
- Create: `test/VOFA_COLUMNS.md` — user-visible 51-column contract and labeled motion procedure.

## Task 1: Freeze the regenerated CubeMX/HAL contract

**Files:**

- Create: `test/tests/test_project_contract.py`
- Modify: `test/test.ioc`
- Modify: `test/Core/Inc/main.h`
- Modify: `test/Core/Inc/stm32f4xx_it.h`
- Modify: `test/Core/Src/gpio.c`
- Modify: `test/Core/Src/spi.c`
- Modify: `test/Core/Src/usart.c`
- Create: `test/Core/Inc/dma.h`
- Create: `test/Core/Src/dma.c`
- Modify: `test/Core/Src/stm32f4xx_it.c`

- [ ] **Step 1: Use file-operation-backups before the multi-file generated-code edit**

Read and follow `file-operation-backups`. Back up only the target files listed above under `.codex_backups/<timestamp>-test-cubemx/`, then verify file count and SHA-256 hashes. Do not back up or modify CAN files.

- [ ] **Step 2: Write the failing project-contract test**

The test must assert these exact facts:

```python
IOC_REQUIRED = {
    "PA4.Signal=GPIO_Output",
    "PA4.GPIO_Label=ICM45686_CS",
    "PA5.Signal=SPI1_SCK",
    "PA6.Signal=SPI1_MISO",
    "PA7.Signal=SPI1_MOSI",
    "PA9.Signal=USART1_TX",
    "PA10.Signal=USART1_RX",
    "PC10.Signal=USART3_TX",
    "PB11.Signal=USART3_RX",
    "SPI1.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_8",
    "USART1.BaudRate=460800",
    "USART3.BaudRate=921600",
    "Dma.USART1_RX.0.Instance=DMA2_Stream2",
}

def test_ioc_contains_dual_imu_hal_contract(self):
    ioc = (ROOT / "test.ioc").read_text(encoding="utf-8")
    for item in IOC_REQUIRED:
        self.assertIn(item, ioc)
    self.assertIn("Mcu.IP0=CAN1", ioc)
```

Also assert `SPI_POLARITY_LOW`, `SPI_PHASE_1EDGE`, prescaler 8, USART1/3 instances, DMA2 Stream2 Channel4, HAL IRQ forwarding, and PA4 high-before-init in the generated C files.

- [ ] **Step 3: Run the test and verify RED**

Run:

```powershell
python -m unittest discover -s test\tests -p "test_project_contract.py" -v
```

Expected: FAIL for missing PA4, USART3, USART1 DMA, and incorrect SPI/USART settings.

- [ ] **Step 4: Update `test.ioc` and the generated HAL files**

Keep CAN1. Add PA4, PC10, PB11, DMA2 Stream2 Channel4, USART1/DMA IRQs, and the DMA IP. Set SPI1 mode 0/prescaler 8, USART1 460800, USART3 921600. The generated C contract is:

```c
hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;

huart1.Init.BaudRate = 460800;
huart3.Init.BaudRate = 921600;

hdma_usart1_rx.Instance = DMA2_Stream2;
hdma_usart1_rx.Init.Channel = DMA_CHANNEL_4;
hdma_usart1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
hdma_usart1_rx.Init.Mode = DMA_NORMAL;
```

`MX_GPIO_Init()` must set CS high before configuring it output-push-pull with pull-up. `DMA2_Stream2_IRQHandler()` calls `HAL_DMA_IRQHandler(&hdma_usart1_rx)`, and `USART1_IRQHandler()` calls `HAL_UART_IRQHandler(&huart1)`.

- [ ] **Step 5: Verify GREEN and commit**

Run the unittest, `git diff --check`, and a case-insensitive search confirming CAN files are unchanged. Commit only the Task 1 files:

```powershell
git commit -m "feat: configure f405 dual imu peripherals"
```

## Task 2: Import the one approved attitude implementation

**Files:**

- Create: `test/Core/Inc/imu_attitude.h`
- Create: `test/Core/Src/imu_attitude.c`
- Create: `test/tests/host/test_dual_attitude.c`
- Create: `test/tests/run_host_tests.ps1`
- Modify: `test/tests/test_project_contract.py`

- [ ] **Step 1: Add a failing exact-source contract**

Calculate normalized LF SHA-256 for the approved source and target, and assert equality:

```python
def normalized_sha(path):
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()

def test_attitude_source_is_exact_approved_algorithm(self):
    self.assertEqual(normalized_sha(APPROVED / "imu_attitude.c"),
                     normalized_sha(TARGET_SRC / "imu_attitude.c"))
    self.assertEqual(normalized_sha(APPROVED / "imu_attitude.h"),
                     normalized_sha(TARGET_INC / "imu_attitude.h"))
```

- [ ] **Step 2: Verify RED**

Run the project-contract test. Expected: FAIL because target files do not exist.

- [ ] **Step 3: Import the exact approved files without editing algorithm code**

Source paths:

```text
YIS/YIS106+stm32f405_imu/MDK-ARM/imu_attitude.c
YIS/YIS106+stm32f405_imu/MDK-ARM/imu_attitude.h
```

Use `apply_patch` to create the targets, then verify normalized hashes. Do not alter constants, debug globals, gyro-yaw behavior, or saturation recovery.

- [ ] **Step 4: Add and run the dual-instance C test**

The test feeds the same stationary/startup and known rotation sequence to two instances and requires quaternion components to match within `1e-6f`. It then feeds only instance A and asserts instance B is byte-for-byte unchanged:

```c
IMU_Attitude_Init(&a, 0);
IMU_Attitude_Init(&b, 0);
feed_identical_sequence(&a, &b);
assert(fabsf(a.output_q0 - b.output_q0) < 1e-6f);
before = b;
feed_one_sample(&a, 2000000U);
assert(memcmp(&before, &b, sizeof(b)) == 0);
```

`run_host_tests.ps1` compiles this test and all `YIS/tests/imu_attitude/test_*.c` against the target `imu_attitude.c` using `gcc -std=c99 -O2 -Wall -Wextra -Werror ... -lm`.

- [ ] **Step 5: Verify and commit**

Expected: every existing algorithm regression and the dual-instance test passes. Commit:

```powershell
git commit -m "feat: use one attitude algorithm for both sensors"
```

## Task 3: Add tested coordinate and timing primitives

**Files:**

- Create: `test/Core/Inc/axis_map.h`
- Create: `test/Core/Src/axis_map.c`
- Create: `test/Core/Inc/sample_scheduler.h`
- Create: `test/Core/Src/sample_scheduler.c`
- Create: `test/Core/Inc/time_us.h`
- Create: `test/Core/Src/time_us.c`
- Create: `test/tests/host/test_axis_map.c`
- Create: `test/tests/host/test_sample_scheduler.c`
- Modify: `test/tests/run_host_tests.ps1`

- [ ] **Step 1: Write failing pure-C tests**

Required API:

```c
typedef struct { float m[3][3]; } AxisMap_t;
extern const AxisMap_t AXIS_MAP_IDENTITY;
void AxisMap_Apply(const AxisMap_t *map, const float in[3], float out[3]);

typedef struct { uint32_t next_due_us; uint32_t period_us; } SampleScheduler_t;
void SampleScheduler_Init(SampleScheduler_t *s, uint32_t now, uint32_t period);
bool SampleScheduler_TakeDue(SampleScheduler_t *s, uint32_t now);
bool SampleTimestamp_IsPlausible(uint32_t previous, uint32_t current,
                                 uint32_t min_dt_us, uint32_t max_dt_us);
```

Test identity, known +90-degree Z mapping, 5000 us cadence, missed-period catch-up without bursts, and `UINT32_MAX` wrap.

- [ ] **Step 2: Verify RED**

Run `test/tests/run_host_tests.ps1`. Expected: compilation fails for missing headers/functions.

- [ ] **Step 3: Implement minimal pure functions and DWT clock**

Use signed subtraction for due checks:

```c
if ((int32_t)(now - s->next_due_us) < 0) return false;
do { s->next_due_us += s->period_us; }
while ((int32_t)(now - s->next_due_us) >= 0);
return true;
```

`time_us.c` may access only `CoreDebug`, `DWT`, and `SystemCoreClock`; all board peripherals remain HAL-controlled.

- [ ] **Step 4: Verify GREEN**

Run all host tests with `-Werror`; expected PASS and no compiler warnings.

- [ ] **Step 5: Commit**

```powershell
git commit -m "feat: add imu axis and timing primitives"
```

## Task 4: Implement ICM45686 HAL driver and intermittent-data diagnostics

**Files:**

- Create: `test/Core/Inc/icm45686.h`
- Create: `test/Core/Src/icm45686.c`
- Create: `test/tests/host/fake_hal/stm32f4xx_hal.h`
- Create: `test/tests/host/fake_hal/main.h`
- Create: `test/tests/host/test_icm45686.c`
- Modify: `test/tests/run_host_tests.ps1`

- [ ] **Step 1: Write failing link-time HAL tests**

Expose diagnostics and a result enum that distinguishes every required case:

```c
typedef enum {
  ICM45686_SAMPLE_OK = 0,
  ICM45686_SAMPLE_NOT_READY,
  ICM45686_SAMPLE_SPI_ERROR,
  ICM45686_SAMPLE_ALL_ZERO,
  ICM45686_SAMPLE_ALL_FF,
  ICM45686_SAMPLE_SAME_FRAME
} ICM45686_SampleResult_t;

typedef struct {
  uint32_t sample_count, not_ready_count, spi_error_count;
  uint32_t all_zero_count, all_ff_count, same_frame_count, retry_count;
  uint32_t hal_error_code;
  uint8_t whoami_before_reset, whoami_after_reset;
  uint8_t failed_reg, expected_value, actual_value;
} ICM45686_Diagnostics_t;
```

Fake HAL transactions must drive: correct `0xE9`, bad ID, configuration readback mismatch, DRDY clear, normal 14-byte frame, all-zero, all-FF, repeated frame, and HAL timeout.

- [ ] **Step 2: Verify RED**

Run the driver test. Expected: compile/link failure because the new API is absent.

- [ ] **Step 3: Implement the driver with HAL only**

Port the proven register setup from `ICM/ICM45686/STM32F407VET6/Core/Src/icm45686.c`, then add the datasheet-defined DRDY status read and classification. CS always returns high on every exit path. A repeated raw frame increments `same_frame_count` but remains a usable sample unless DRDY/communication evidence also marks it invalid.

Keep the conversion contract: 4096 LSB/g, 16.384 LSB/(deg/s), 9.80665 m/s2 per g, big-endian burst data.

- [ ] **Step 4: Verify GREEN**

Run the fake-HAL driver test and all prior host tests. Expected PASS with zero warnings.

- [ ] **Step 5: Commit**

```powershell
git commit -m "feat: diagnose icm45686 spi sample failures"
```

## Task 5: Port YIS106 Receive-to-Idle DMA with diagnostics

**Files:**

- Create: `test/Core/Inc/YIS106.h`
- Create: `test/Core/Src/YIS106.c`
- Create: `test/tests/test_yis106_contract.py`

- [ ] **Step 1: Write the failing parser/DMA contract test**

Assert the target owns USART1, calls `HAL_UARTEx_ReceiveToIdle_DMA`, ignores half-transfer callbacks, restarts receive after idle/full events, and exposes counters:

```c
typedef struct {
    uint32_t valid_sample_count;
    uint32_t crc_error_count;
    uint32_t length_error_count;
    uint32_t queue_overflow_count;
    uint32_t rx_restart_error_count;
} YIS106_Diagnostics_t;
```

- [ ] **Step 2: Verify RED**

Run `python -m unittest discover -s test\tests -p "test_yis106_contract.py" -v`; expected missing-file/API failures.

- [ ] **Step 3: Port the current parser and add counters without changing units**

Use the current source at `YIS/YIS106+stm32f405_imu/MDK-ARM/YIS106.c/.h`. Preserve accel `m/s2`, angle `deg/s`, quaternion `q0..q3`, timestamp parsing, queue semantics, and non-blocking retry. Bind `YIS106_Begin(..., &huart1)`.

- [ ] **Step 4: Verify the parser and DMA API GREEN**

Run parser contract, project contract, and host tests. ISR ownership is added with the application instance in Task 6 so there is only one YIS handle.

- [ ] **Step 5: Commit**

```powershell
git commit -m "feat: receive yis106 samples on usart1 dma"
```

## Task 6: Build the dual-pipeline application state machine

**Files:**

- Create: `test/Core/Inc/dual_imu_app.h`
- Create: `test/Core/Src/dual_imu_app.c`
- Create: `test/tests/host/test_dual_imu_app.c`
- Modify: `test/tests/run_host_tests.ps1`

- [ ] **Step 1: Write failing state-machine tests**

Required state ownership:

```c
typedef struct {
  IMU_Attitude_t icm_attitude;
  IMU_Attitude_t yis_attitude;
  YIS106_HandleTypeDef yis106;
  ICM45686_Data_t icm_data;
  YIS106_Data_t yis_data;
  SampleScheduler_t icm_scheduler;
  uint32_t icm_sample_count, yis_sample_count;
  uint32_t yis_timestamp_fallback_count, yis_duplicate_count;
  uint8_t both_streams_valid, initialized;
} DualImuApp_t;
```

Test: no update before valid samples, 1-second dual static gate, each instance initialized from its own average accel, exactly one update per new sample, invalid ICM does not stop YIS, invalid YIS does not stop ICM, and no AlignPitch/AlignYaw call.

- [ ] **Step 2: Verify RED**

Run the application host test. Expected missing API failure.

- [ ] **Step 3: Implement the minimum non-blocking orchestrator**

Public API:

```c
void DualImuApp_Init(DualImuApp_t *app, SPI_HandleTypeDef *spi,
                     UART_HandleTypeDef *yis_uart, uint32_t now_us);
void DualImuApp_Task(DualImuApp_t *app, uint32_t now_us);
void DualImuApp_OnYisRxEvent(DualImuApp_t *app,
                             UART_HandleTypeDef *uart, uint16_t size);
void DualImuApp_OnYisSample(DualImuApp_t *app,
                            const YIS106_Data_t *sample,
                            uint32_t receive_time_us);
```

ICM reads are due every 5000 us. YIS uses a plausible sensor timestamp and otherwise receive time. Apply each sensor's explicit axis matrix before calling the same `IMU_Attitude_Update()`.

`DualImuApp_Task()` calls `YIS106_Task(&app->yis106)` and drains its queue. The HAL Receive-to-Idle callback owns no second handle:

```c
if (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT) {
    DualImuApp_OnYisRxEvent(&dual_imu_app, huart, Size);
}
```

- [ ] **Step 4: Verify GREEN**

Run all C and Python tests. Confirm the exact-algorithm hash test still passes.

- [ ] **Step 5: Commit**

```powershell
git commit -m "feat: run two independent six axis pipelines"
```

## Task 7: Define and emit the fixed 51-float telemetry frame

**Files:**

- Create: `test/Core/Inc/vofa.h`
- Create: `test/Core/Src/vofa.c`
- Create: `test/Core/Inc/dual_imu_telemetry.h`
- Create: `test/Core/Src/dual_imu_telemetry.c`
- Create: `test/tests/host/test_dual_imu_telemetry.c`
- Create: `test/VOFA_COLUMNS.md`
- Modify: `test/tests/run_host_tests.ps1`

- [ ] **Step 1: Write the failing telemetry packing test**

Define an enum from index 0 through 50 and `DUAL_IMU_TELEMETRY_COUNT = 51`. Required order:

```text
0..2   MCU, ICM, YIS time
3..8   ICM accel/gyro
9..14  YIS accel/gyro
15..18 YIS reference quaternion
19..22 ICM algorithm output quaternion
23..26 YIS algorithm output quaternion
27..32 ICM and YIS gyro bias
33..38 acc_trust, dt, and rate for both algorithms
39     packed status bits
40..41 valid sample counts
42..47 ICM not-ready/SPI/zero/FF/same/retry counters
48..50 YIS invalid/timestamp-fallback/duplicate counters
```

Populate every input with its index and assert each packed output lands at the documented index.

- [ ] **Step 2: Verify RED**

Run host tests; expected missing telemetry API failure.

- [ ] **Step 3: Implement generic JustFloat send and pure frame pack**

`DualImuTelemetry_Pack()` has no HAL dependency. `VOFA_TaskFloats()` transmits 51 little-endian floats plus `{0x00,0x00,0x80,0x7F}` on `huart3` no faster than every 10000 us.

- [ ] **Step 4: Verify GREEN and document columns**

Run tests. `VOFA_COLUMNS.md` must reproduce the enum names, units, status-bit meanings, and the exact static/X/Y/Z/static labeled capture procedure.

- [ ] **Step 5: Commit**

```powershell
git commit -m "feat: emit dual imu diagnostic telemetry"
```

## Task 8: Integrate `main`, Keil project, and all HAL sources

**Files:**

- Modify: `test/Core/Src/main.c`
- Modify: `test/MDK-ARM/test.uvprojx`
- Modify: `test/tests/test_project_contract.py`

- [ ] **Step 1: Extend the failing project test**

Assert exactly one `imu_attitude.c` project entry, every new source entry, `dma.c`, `stm32f4xx_hal_dma.c`, `stm32f4xx_hal_spi.c`, and `stm32f4xx_hal_uart.c`. Assert main contains only initialization/orchestration, not sensor register logic.

- [ ] **Step 2: Verify RED**

Run the project contract. Expected missing source entries and main wiring.

- [ ] **Step 3: Integrate minimal main loop**

Use this ordering:

```c
HAL_Init();
SystemClock_Config();
TimeUs_Init();
MX_GPIO_Init();
MX_DMA_Init();
MX_CAN1_Init();
MX_SPI1_Init();
MX_USART1_UART_Init();
MX_USART3_UART_Init();
DualImuApp_Init(&dual_imu_app, &hspi1, &huart1, TimeUs_Get());
VOFA_Init(&vofa, &huart3, 10000U);
DualImuTelemetry_Init(&telemetry, &dual_imu_app, &vofa);

while (1) {
    uint32_t now_us = TimeUs_Get();
    DualImuApp_Task(&dual_imu_app, now_us);
    DualImuTelemetry_Task(&telemetry, now_us);
}
```

Keep all sensor and protocol details outside `main.c`.

- [ ] **Step 4: Run fresh software/build verification**

Run all host tests and `git diff --check`. Search for Keil in PATH and common paths. If found, run:

```powershell
& $uv4 -b 'test\MDK-ARM\test.uvprojx' -j0
```

Expected: zero errors and zero warnings. If Keil remains unavailable, do not claim firmware compilation; record the missing tool and provide the exact GUI action: open `test.uvprojx`, select target `test`, and choose Project > Build Target.

- [ ] **Step 5: Commit**

```powershell
git commit -m "feat: integrate f405 dual imu firmware"
```

## Task 9: Add capture and offline analysis tools

**Files:**

- Create: `test/tools/dual_imu_schema.py`
- Create: `test/tools/capture_dual_imu.py`
- Create: `test/tools/analyze_dual_imu.py`
- Create: `test/tools/requirements.txt`
- Create: `test/tests/test_dual_imu_tools.py`

- [ ] **Step 1: Write failing protocol/analysis tests**

Use synthetic JustFloat frames and synthetic quaternions. Test 51-column decode, immutable CSV header/order, time-gap counts, status counter deltas, quaternion error identity/known 10-degree yaw, and recovery of a known +5-degree installation rotation from paired gyro vectors.

- [ ] **Step 2: Verify RED**

Run:

```powershell
python -m unittest discover -s test\tests -p "test_dual_imu_tools.py" -v
```

Expected missing module failure.

- [ ] **Step 3: Implement capture and analysis**

Dependencies are exactly:

```text
numpy>=1.24
pyserial>=3.5
```

Capture command:

```powershell
python test\tools\capture_dual_imu.py --port COM5 --baud 921600 --output test\captures\raw\capture.csv
```

The tool refuses to overwrite an existing raw CSV. Analysis writes only to a sibling derived directory and reports the three comparison pairs, quaternion/roll/pitch/yaw p50/p95/max, static drift, sample timing, fault counters, saturation intervals, and best-fit installation rotation.

- [ ] **Step 4: Verify GREEN with synthetic data**

Run tool tests and a generated synthetic CSV through the analysis CLI. Expected metrics must match the known rotations within test tolerances.

- [ ] **Step 5: Commit**

```powershell
git commit -m "feat: capture and analyze dual imu telemetry"
```

## Task 10: Final verification and physical capture handoff

**Files:**

- Modify only if evidence requires: `test/VOFA_COLUMNS.md`
- Create after hardware is available: `test/captures/derived/<capture-name>/metrics.json`
- Create after hardware is available: `test/captures/derived/<capture-name>/report.md`

- [ ] **Step 1: Run the complete fresh verification suite**

Run project contracts, all host C tests, all existing attitude regressions, tool tests, `git diff --check`, exact algorithm hashes, and Keil build if available. Read complete output and record pass/fail counts.

- [ ] **Step 2: Perform a static bring-up capture**

Verify WHO_AM_I `0xE9`, config readbacks, ICM valid rate near 200 Hz, monotonic YIS timestamps, gravity magnitude, gyro noise, and every ICM fault counter. Do not proceed to motion if SPI/all-zero/all-FF errors are increasing.

- [ ] **Step 3: Perform the labeled calibration capture**

Record: static 10 s, positive X rotation and return, positive Y and return, positive Z and return, static 10 s. Preserve the raw file unchanged and record firmware commit/config identity.

- [ ] **Step 4: Decide the installation mapping**

If the fitted transform is materially non-identity and repeats across labeled axes, add it only in `axis_map.c` through a new RED/GREEN test. Otherwise retain identity. Do not tune attitude gains from this capture.

- [ ] **Step 5: Take an independent validation capture and report the verdict**

Report three comparison tables and one explicit result: `usable`, `hardware/communication correction required`, `installation calibration required`, or `more data required`. Do not claim absolute six-axis yaw accuracy and do not set acceptance thresholds after seeing results.
