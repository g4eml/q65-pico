# SPDX-License-Identifier: GPL-3.0-or-later
<#
.SYNOPSIS
  Run the Pico 2 Q65 receiver (q65rx.uf2): set its clock from the PC, configure it, start it and
  show (and log) its decodes.

.DESCRIPTION
  The Pico captures and decodes every period itself; this script only gives it the time (until a GPS
  does) and its settings, then prints each RX line with the Pico clock's offset from the PC.  After
  each decode it resyncs the Pico's clock (-NoResync only measures).  The Pico keeps the settings in
  flash and, after this script's "g", starts by itself at every power-up once it has the time; the
  script leaves it running when it ends (Ctrl+C or -Count) unless -Halt is given.  Close any terminal
  that has the port open first.

    powershell -ExecutionPolicy Bypass -File q65rx.ps1 -Port COM25 -Adc 2 -Mode 30B -Expect "CQ GB3MHZ JO02"

.PARAMETER Port      The Pico's COM port.
.PARAMETER Adc       ADC input: 0 = GPIO26 (pin 31), 1 = GPIO27 (pin 32), 2 = GPIO28 (pin 34, the default).
.PARAMETER Mode      Q65 period and submode, e.g. 30B, 60D, 15C; or JT4A..JT4G, JT65A..JT65C, PI4.
.PARAMETER FMin      Lowest frequency searched, Hz.
.PARAMETER FMax      Highest frequency searched, Hz.
.PARAMETER Expect    Up to three AP (a priori) messages (tried when the blind decode fails).
.PARAMETER Count     Stop after this many periods (0 = until Ctrl+C).
.PARAMETER NoResync  Set the Pico's clock only at the start.
.PARAMETER Log       Also append the RX lines to this file (default: q65rx.log next to this script).
.PARAMETER Halt      Stop the receiver (and its auto start) when the script ends.
#>
param(
    [Parameter(Mandatory = $true)][string]$Port,
    [ValidateRange(0, 2)][int]$Adc = 2,
    [ValidatePattern('^((15|30|60)[A-Ea-e]|[Jj][Tt]4[A-Ga-g]|[Jj][Tt]65[A-Ca-c]|[Pp][Ii]4)$')][string]$Mode = "30B",
    [int]$FMin = 600,
    [int]$FMax = 1800,
    [Alias("Ap")][string[]]$Expect = @(),
    [int]$Count = 0,
    [switch]$NoResync,
    [string]$Log = "",
    [switch]$Halt
)
$ErrorActionPreference = "Stop"
if ($Log -eq "") { $Log = Join-Path $PSScriptRoot "q65rx.log" }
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
function Send-Cmd($sp, [string]$cmd, [string]$want) {
    $sp.Write("$cmd`r")
    do { $line = $sp.ReadLine().TrimEnd("`r") } until ($line.StartsWith($want) -or $line.StartsWith("??") -or $line.StartsWith("!!"))
    if (-not $line.StartsWith($want)) { throw "Pico: $cmd -> $line" }
    Write-Host $line
}

$sp = New-Object System.IO.Ports.SerialPort $Port, 115200
$sp.DtrEnable = $true
$sp.RtsEnable = $true
$sp.NewLine = "`n"
$sp.ReadTimeout = 5000
$sp.Open()
try {
    Start-Sleep -Milliseconds 500
    $sp.Write("`r")                    # ends a half-typed line
    Start-Sleep -Milliseconds 300
    $sp.DiscardInBuffer()

    $s = Sync-Pico $sp
    Write-Host ("Sync: {0}; {1}" -f (Format-Offset $s.m), $s.reply)
    Send-Cmd $sp "a$Adc" "-- input"
    Send-Cmd $sp "m$Mode" "-- mode"
    Send-Cmd $sp "f$FMin $FMax" "-- search"
    Send-Cmd $sp "x" "-- no AP"
    foreach ($e in $Expect) { Send-Cmd $sp "x$e" "-- AP" }
    Send-Cmd $sp "g" "-- decoding"

    $period = if ($Mode -match '^\d') { [int]$Mode.Substring(0, 2) } else { 60 }
    $sp.ReadTimeout = ($period * 2 + 30) * 1000   # capture, then the decode
    $n = 0
    while ($Count -eq 0 -or $n -lt $Count) {
        $line = $sp.ReadLine().TrimEnd("`r")
        if (-not $line.StartsWith("RX ")) { if ($line -ne "") { Write-Host $line }; continue }
        $n++
        # the decode is done: the Pico is idle until the next one, so a sync is quick and fair
        $m = Measure-Pico $sp
        $clk = Format-Offset $m
        if (-not $NoResync -and $m.rtt -lt 5000) {
            $sp.Write("t$($m.mid) $($m.timer)`r")
            do { $r = $sp.ReadLine().TrimEnd("`r") } until ($r.StartsWith("SYNC ") -or $r.StartsWith("??"))
            if ($r -match "rate measured") { $clk += ", rate measured" }
        }
        $stamp = [DateTime]::UtcNow.ToString("yyyy-MM-dd")
        Write-Host ("{0}    ({1})" -f $line, $clk)
        Add-Content -Path $Log -Value ("{0} {1}" -f $stamp, $line.Substring(3))
    }
}
finally {
    if ($Halt) { try { $sp.Write("h`r"); Start-Sleep -Milliseconds 300 } catch { } }
    $sp.Close()
}
