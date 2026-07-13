$ErrorActionPreference = 'Stop'

$mainPath = Join-Path $PSScriptRoot '..\STM32G431KBU\Core\Src\main.c'
$source = Get-Content -Raw -LiteralPath $mainPath

$required = @(
    '#define VOFA_RAW_PERIOD_US 5000U',
    'ICM42688_CopyRawData(&icm_raw)',
    'VOFA_Init(&huart1, VOFA_UART_BAUD)',
    'VOFA_SendRaw6(icm_raw.accel_x'
)

foreach ($text in $required) {
    if (-not $source.Contains($text)) {
        throw "Missing required raw VOFA contract: $text"
    }
}

if ($source.Contains('VOFA_SendEuler')) {
    throw 'Euler output must not be mixed with the six-axis raw VOFA stream'
}

Write-Output 'PASS: main sends ICM42688 raw six-axis data at 200 Hz'
