$ErrorActionPreference = 'Stop'

$workspace = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$project = Join-Path $workspace 'ICM\ICM45686\STM32G431KBU'
$header = Get-Content -Raw -LiteralPath (Join-Path $project 'MDK-ARM\icm45686.h')
$driver = Get-Content -Raw -LiteralPath (Join-Path $project 'MDK-ARM\icm45686.c')
$main = Get-Content -Raw -LiteralPath (Join-Path $project 'Core\Src\main.c')
$interrupts = Get-Content -Raw -LiteralPath (Join-Path $project 'Core\Src\stm32g4xx_it.c')

$required = @(
    'ICM45686_StartReadDMA',
    'ICM45686_TakeSample',
    'ICM45686_SPICompleteCallback',
    'ICM45686_SPIErrorCallback'
)

foreach ($symbol in $required) {
    if ($header -notmatch [regex]::Escape($symbol)) {
        throw "Missing public DMA contract: $symbol"
    }
    if ($driver -notmatch [regex]::Escape($symbol)) {
        throw "Missing DMA implementation: $symbol"
    }
}

if ($header -notmatch 'stm32g4xx_hal\.h') {
    throw 'ICM45686 header must use the STM32G4 HAL'
}
if ($driver -notmatch 'HAL_SPI_TransmitReceive_DMA') {
    throw 'ICM45686 sampling must use SPI transmit/receive DMA'
}
if ($driver -notmatch 'GPIO_PIN_SET') {
    throw 'DMA completion/error paths must release chip select'
}
if (($main + $interrupts) -match '(?i)icm[_-]?42688') {
    throw 'Active application sources still reference ICM42688'
}

$projectFile = Join-Path $project 'MDK-ARM\icm45686.uvprojx'
$iocFile = Join-Path $project 'icm45686.ioc'
if (-not (Test-Path -LiteralPath $projectFile) -or -not (Test-Path -LiteralPath $iocFile)) {
    throw 'Renamed Keil/CubeMX project files are missing'
}

[xml]$uvprojx = Get-Content -Raw -LiteralPath $projectFile
$mdk = Join-Path $project 'MDK-ARM'
foreach ($node in $uvprojx.SelectNodes('//FilePath')) {
    $fullPath = [IO.Path]::GetFullPath((Join-Path $mdk $node.InnerText))
    if (-not (Test-Path -LiteralPath $fullPath)) {
        throw "Keil source reference is missing: $($node.InnerText)"
    }
}

$oldNames = @(Get-ChildItem -LiteralPath $project -Recurse -Force |
    Where-Object { $_.Name -match '(?i)icm[_-]?42688' })
if ($oldNames.Count -ne 0) {
    throw "Old ICM42688 path remains: $($oldNames[0].FullName)"
}

Write-Output 'G431 ICM45686 DMA contract: PASS'
