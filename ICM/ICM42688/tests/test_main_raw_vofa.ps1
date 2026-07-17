$ErrorActionPreference = 'Stop'

$mainPath = Join-Path $PSScriptRoot '..\STM32G431KBU\Core\Src\main.c'
$source = Get-Content -Raw -LiteralPath $mainPath

$required = @(
    '#define VOFA_EULER_PERIOD_US 5000U',
    'VOFA_Init(&huart1, 460800U)',
    'VOFA_Data(9U,',
    '(float)sample_sequence',
    '(float)(sample_timestamp_us & 0xFFFFU)',
    '(float)(sample_timestamp_us >> 16)',
    'imu_data.ax * STANDARD_GRAVITY_M_S2',
    'imu_data.gx * RAD2DEG'
)

foreach ($text in $required) {
    if (-not $source.Contains($text)) {
        throw "Missing required timestamped physical VOFA contract: $text"
    }
}

if ($source.Contains('VOFA_Data(3U')) {
    throw 'Euler-only output cannot feed the common comparison algorithm'
}

Write-Output 'PASS: main sends timestamped ICM42688 physical data at 200 Hz'
