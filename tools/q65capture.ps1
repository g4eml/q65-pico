# SPDX-License-Identifier: GPL-3.0-or-later
<#
.SYNOPSIS
  Record Q65 periods from the Pico 2 capture firmware as 8 kHz 16-bit WAV files.

.DESCRIPTION
  At each UTC period boundary (:00, :30, ... for 30 s) asks the Pico for -Seconds of audio and saves it
  as captures\YYYYMMDD_HHMMSS.wav (the UTC start time).  The PC clock sets the timing, so it should be
  synchronised (Windows time service or NTP).  Close any terminal that has the port open first.

  Run it with:
    powershell -ExecutionPolicy Bypass -File q65capture.ps1 -Port COM23 -Period 30 -Count 10

.PARAMETER Port      The Pico's COM port.
.PARAMETER Adc       ADC input: 0 = GPIO26 (pin 31), 1 = GPIO27 (pin 32), 2 = GPIO28 (pin 34).
.PARAMETER Period    T/R period in seconds: 15, 30 or 60.
.PARAMETER Count     How many periods to record.
.PARAMETER Seconds   Audio per period (default: Period - 2, as the radio app captures 28 s of 30).
.PARAMETER OutDir    Where the WAV files go (default: a "captures" folder next to this script).
#>
param(
    [Parameter(Mandatory = $true)][string]$Port,
    [ValidateRange(0, 2)][int]$Adc = 0,
    [ValidateSet(15, 30, 60)][int]$Period = 30,
    [int]$Count = 10,
    [int]$Seconds = 0,
    [string]$OutDir = ""
)
$ErrorActionPreference = "Stop"
if ($Seconds -le 0) { $Seconds = $Period - 2 }
if ($Seconds -ge $Period) { throw "-Seconds must be less than -Period" }
if ($OutDir -eq "") { $OutDir = Join-Path $PSScriptRoot "captures" }
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

function Write-Wav([string]$Path, [byte[]]$Data) {
    $fs = [System.IO.File]::Create($Path)
    $w = New-Object System.IO.BinaryWriter $fs
    $w.Write([Text.Encoding]::ASCII.GetBytes("RIFF")); $w.Write([int](36 + $Data.Length))
    $w.Write([Text.Encoding]::ASCII.GetBytes("WAVEfmt ")); $w.Write([int]16)
    $w.Write([int16]1); $w.Write([int16]1)            # PCM, mono
    $w.Write([int]8000); $w.Write([int]16000)          # rate, bytes/s
    $w.Write([int16]2); $w.Write([int16]16)            # block align, bits
    $w.Write([Text.Encoding]::ASCII.GetBytes("data")); $w.Write([int]$Data.Length)
    $w.Write($Data)
    $w.Close()
}

$sp = New-Object System.IO.Ports.SerialPort $Port, 115200
$sp.DtrEnable = $true
$sp.RtsEnable = $true
$sp.NewLine = "`n"
$sp.ReadTimeout = 5000
$sp.Open()
try {
    Start-Sleep -Milliseconds 500
    $sp.DiscardInBuffer()
    $sp.Write("a$Adc`r")
    Start-Sleep -Milliseconds 300
    $sp.DiscardInBuffer()

    Write-Host ("Recording {0} x {1} s of Q65-{2} periods from {3} into {4}" -f $Count, $Seconds, $Period, $Port, $OutDir)
    for ($i = 1; $i -le $Count; $i++) {
        # the next UTC period boundary
        $now = [DateTime]::UtcNow
        $next = ([Math]::Floor($now.TimeOfDay.TotalSeconds / $Period) + 1) * $Period
        $start = $now.Date.AddSeconds($next)
        $wait = ($start - [DateTime]::UtcNow).TotalMilliseconds - 200
        if ($wait -gt 0) { Start-Sleep -Milliseconds ([int]$wait) }
        while ([DateTime]::UtcNow -lt $start) { }

        $sp.DiscardInBuffer()
        $sp.Write("c$Seconds`r")
        do { $line = $sp.ReadLine().TrimEnd("`r") } until ($line.StartsWith("DATA "))
        $n = [int]$line.Substring(5)
        $buf = New-Object byte[] $n
        $got = 0
        while ($got -lt $n) { $got += $sp.Read($buf, $got, $n - $got) }
        do { $line = $sp.ReadLine().TrimEnd("`r") } until ($line.StartsWith("END"))

        $name = $start.ToString("yyyyMMdd_HHmmss") + ".wav"
        Write-Wav (Join-Path $OutDir $name) $buf
        Write-Host ("{0}/{1}  {2}  {3}" -f $i, $Count, $name, $line)
    }
}
finally {
    $sp.Close()
}
