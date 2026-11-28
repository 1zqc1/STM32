[CmdletBinding()]
param(
    [Parameter(Mandatory)]
    [string]$FirmwarePath,

    [Parameter(Mandatory)]
    [ValidatePattern('^[0-9A-Fa-f]{24}$')]
    [string]$ProbeSerialNumber,

    [Parameter(Mandatory)]
    [string]$ProgrammerPath
)

$ErrorActionPreference = 'Stop'

$firmware = Get-Item -LiteralPath $FirmwarePath
if ($firmware.PSIsContainer -or $firmware.Extension -ne '.elf') {
    throw 'Select the STM32C532 ELF produced by the project build.'
}

$programmer = Get-Item -LiteralPath $ProgrammerPath
if ($programmer.PSIsContainer) {
    throw 'Select the STM32CubeProgrammer CLI executable.'
}

function Invoke-Programmer {
    param([string[]]$Arguments, [string]$FailureMessage)

    $lines = & $programmer.FullName @Arguments
    $exitCode = $LASTEXITCODE
    foreach ($line in $lines) {
        Write-Host $line
    }
    if ($exitCode -ne 0) {
        throw "$FailureMessage (exit $exitCode)"
    }
    $lines -join [Environment]::NewLine
}

$connection = @('-c', 'port=SWD', "sn=$ProbeSerialNumber", 'freq=4000')
$target = Invoke-Programmer ($connection + 'mode=HOTPLUG') 'Could not connect over ST-LINK.'
if ($target -notmatch 'Device ID\s*:\s*0x44F\b' -or
    $target -notmatch 'NVM size\s*:\s*256 KBytes\b' -or
    $target -notmatch "ST-LINK SN\s*:\s*$ProbeSerialNumber\b") {
    throw 'Expected the configured STM32C532 ST-LINK and 256 KB target.'
}

$download = Invoke-Programmer (
    $connection + @('mode=NORMAL', '-d', $firmware.FullName, '-v')
) 'Flash write or verification failed.'
if ($download -notmatch 'Download verified successfully') {
    throw 'STM32CubeProgrammer did not confirm Flash verification.'
}

$reset = Invoke-Programmer ($connection + @('mode=HOTPLUG', '-rst')) 'Could not reset the MCU.'
if ($reset -notmatch 'Software reset is performed') {
    throw 'STM32CubeProgrammer did not confirm the MCU reset.'
}
