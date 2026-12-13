# SPDX-License-Identifier: GPL-3.0-or-later
<#
.SYNOPSIS
  Record Q65 periods from the Pico 2 capture firmware as 8 kHz 16-bit WAV files, timed by the Pico.

.DESCRIPTION
  Sets the Pico's clock from the PC's over the serial port, then puts it in periodic mode: at each
  UTC period boundary (:00, :30, ... for 30 s) the Pico itself starts -Period - 2 s of audio, which is
  saved as captures\YYYYMMDD_HHMMSS.wav (the UTC start time, from the Pico).  In the 2 s gap after
  each period the script measures how far the Pico's clock has drifted from the PC's and resyncs it
  (the first resync a minute or more after the start also measures the Pico's crystal error, so it
  then drifts much less); -NoResync only measures, to see how well the Pico keeps time on its own.
  The PC clock should be synchronised (Windows time service or NTP).  Close any terminal that has the
  port open first.

  Run it with:
    powershell -ExecutionPolicy Bypass -File q65capture.ps1 -Port COM23 -Period 30 -Count 10

.PARAMETER Port      The Pico's COM port.
.PARAMETER Adc       ADC input: 0 = GPIO26 (pin 31), 1 = GPIO27 (pin 32), 2 = GPIO28 (pin 34).
.PARAMETER Period    T/R period in seconds: 15, 30 or 60.
.PARAMETER Count     How many periods to record.
.PARAMETER NoResync  Sync the Pico only at the start.
.PARAMETER OutDir    Where the WAV files go (default: a "captures" folder next to this script).
#>
param(
    [Parameter(Mandatory = $true)][string]$Port,
    [ValidateRange(0, 2)][int]$Adc = 0,
    [ValidateSet(15, 30, 60)][int]$Period = 30,
    [int]$Count = 10,
    [switch]$NoResync,
    [string]$OutDir = ""
)
$ErrorActionPreference = "Stop"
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

# --- Pico clock sync over the serial port (the same code is in q65capture.ps1, q65time.ps1 and q65rx.ps1) ---
Add-Type -Namespace Q65 -Name Win -MemberDefinition '[DllImport("kernel32.dll")] public static extern void GetSystemTimePreciseAsFileTime(out long t);'
function Get-UtcUs {
    $t = 0L
    [Q65.Win]::GetSystemTimePreciseAsFileTime([ref]$t)
    return [long][Math]::Floor(($t - 116444736000000000L) / 10)   # 100 ns since 1601 -> us since 1970
}
# Ask the Pico for its timer a few times and keep the fastest round trip: the Pico read its timer at
# about the middle of it.  Returns mid (PC UTC us), timer (Pico us), offset (Pico clock - PC, us, or
# $null if the Pico is not synced) and rtt (us).
function Measure-Pico($sp, [int]$Tries = 8) {
    $best = $null
    for ($k = 0; $k -lt $Tries; $k++) {
        $sp.DiscardInBuffer()
        $t1 = Get-UtcUs
        $sp.Write("s`r")
        do { $line = $sp.ReadLine().TrimEnd("`r") } until ($line.StartsWith("TICK "))
        $t2 = Get-UtcUs
        $f = $line.Split(" ")
        $m = [pscustomobject]@{ rtt = $t2 - $t1; mid = $t1 + [long](($t2 - $t1) / 2); timer = [long]$f[1]; offset = $null }
        if ($f[2] -ne "-") { $m.offset = [long]$f[2] - $m.mid }
        if ($best -eq $null -or $m.rtt -lt $best.rtt) { $best = $m }
    }
    return $best
}
# Measure, then set the Pico's clock to the PC's.  Returns the measurement and the Pico's SYNC line.
function Sync-Pico($sp) {
    $m = Measure-Pico $sp
    $sp.Write("t$($m.mid) $($m.timer)`r")
    do { $line = $sp.ReadLine().TrimEnd("`r") } until ($line.StartsWith("SYNC ") -or $line.StartsWith("??"))
    return [pscustomobject]@{ m = $m; reply = $line }
}
function Format-Offset($m) {
    if ($m.offset -eq $null) { return "Pico not synced (round trip {0:F1} ms)" -f ($m.rtt / 1000.0) }
    return "Pico clock {0:+0.000;-0.000} ms vs PC (round trip {1:F1} ms)" -f ($m.offset / 1000.0), ($m.rtt / 1000.0)
}
# --- end of clock sync ---

$sp = New-Object System.IO.Ports.SerialPort $Port, 115200
$sp.DtrEnable = $true
$sp.RtsEnable = $true
$sp.NewLine = "`n"
$sp.ReadTimeout = 5000
$sp.Open()
try {
    Start-Sleep -Milliseconds 500
    $sp.Write("`r")                    # stops a periodic capture left running
    Start-Sleep -Milliseconds 300
    $sp.DiscardInBuffer()
    $sp.Write("a$Adc`r")
    Start-Sleep -Milliseconds 300
    $sp.DiscardInBuffer()

    $s = Sync-Pico $sp
    Write-Host ("Sync: {0}; {1}" -f (Format-Offset $s.m), $s.reply)
    $sp.Write("p$Period`r")
    do { $line = $sp.ReadLine().TrimEnd("`r") } until ($line.StartsWith("-- capturing") -or $line.StartsWith("??"))
    if ($line.StartsWith("??")) { throw "Pico: $line" }

    Write-Host ("Recording {0} x {1} s of Q65-{2} periods from {3} into {4}" -f $Count, ($Period - 2), $Period, $Port, $OutDir)
    $sp.ReadTimeout = ($Period + 10) * 1000
    for ($i = 1; $i -le $Count; $i++) {
        do { $line = $sp.ReadLine().TrimEnd("`r") } until ($line.StartsWith("DATA "))
        $f = $line.Split(" ")
        $n = [int]$f[1]
        $start = [DateTimeOffset]::FromUnixTimeSeconds([long]$f[2]).UtcDateTime
        $buf = New-Object byte[] $n
        $got = 0
        while ($got -lt $n) { $got += $sp.Read($buf, $got, $n - $got) }
        do { $line = $sp.ReadLine().TrimEnd("`r") } until ($line.StartsWith("END"))

        $name = $start.ToString("yyyyMMdd_HHmmss") + ".wav"
        Write-Wav (Join-Path $OutDir $name) $buf
        if ($NoResync) {
            $clk = Format-Offset (Measure-Pico $sp)
        } else {
            $s = Sync-Pico $sp
            $clk = "{0}; {1}" -f (Format-Offset $s.m), $s.reply.Substring(5)
        }
        Write-Host ("{0}/{1}  {2}  {3}" -f $i, $Count, $name, $line.Substring(4))
        Write-Host ("      {0}" -f $clk)
    }
}
finally {
    try { $sp.Write("`r") } catch { }   # stop the periodic capture
    $sp.Close()
}
