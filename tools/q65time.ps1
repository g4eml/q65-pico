# SPDX-License-Identifier: GPL-3.0-or-later
<#
.SYNOPSIS
  Compare the Pico 2 capture firmware's clock with the PC's, and optionally set it.

.DESCRIPTION
  Measures the Pico clock's offset from the PC clock over the serial port (from the fastest of a few
  round trips).  -Sync sets the Pico's clock to the PC's; -Every N repeats every N seconds (syncing
  each time with -Sync) until Ctrl+C, to watch the drift.  Close any terminal that has the port open.

    powershell -ExecutionPolicy Bypass -File q65time.ps1 -Port COM23 -Sync
    powershell -ExecutionPolicy Bypass -File q65time.ps1 -Port COM23 -Every 60
#>
param(
    [Parameter(Mandatory = $true)][string]$Port,
    [switch]$Sync,
    [int]$Every = 0
)
$ErrorActionPreference = "Stop"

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
    $sp.DiscardInBuffer()
    do {
        $stamp = [DateTime]::UtcNow.ToString("HH:mm:ss")
        if ($Sync) {
            $s = Sync-Pico $sp
            Write-Host ("{0}  {1}; {2}" -f $stamp, (Format-Offset $s.m), $s.reply)
        } else {
            Write-Host ("{0}  {1}" -f $stamp, (Format-Offset (Measure-Pico $sp)))
        }
        $sp.Write("t`r")
        do { $line = $sp.ReadLine().TrimEnd("`r") } until ($line.StartsWith("TIME "))
        Write-Host ("          {0}" -f $line)
        if ($Every -gt 0) { Start-Sleep -Seconds $Every }
    } while ($Every -gt 0)
}
finally {
    $sp.Close()
}
