# SPDX-License-Identifier: GPL-3.0-or-later
<#
.SYNOPSIS
  Print a few seconds of the Pico 2 receiver's level meter.

.DESCRIPTION
  Opens the port, starts the level meter (one line a second), prints -Lines lines and stops it.
  Close any terminal that has the port open first.

    powershell -ExecutionPolicy Bypass -File q65level.ps1 -Port COM25 -Lines 10

  -Adc: also select the input (kept in flash): 0 = GPIO26 (pin 31), 1 = GPIO27 (pin 32),
  2 = GPIO28 (pin 34); without it the receiver's input is left as it is.
#>
param(
    [Parameter(Mandatory = $true)][string]$Port,
    [ValidateRange(-1, 2)][int]$Adc = -1,
    [int]$Lines = 6
)
$ErrorActionPreference = "Stop"
$sp = New-Object System.IO.Ports.SerialPort $Port, 115200
$sp.DtrEnable = $true
$sp.RtsEnable = $true
$sp.NewLine = "`n"
$sp.ReadTimeout = 4000
$sp.Open()
try {
    Start-Sleep -Milliseconds 500
    $sp.DiscardInBuffer()
    if ($Adc -ge 0) {
        $sp.Write("a$Adc`r")
        Start-Sleep -Milliseconds 300
    }
    $sp.DiscardInBuffer()
    $sp.Write("l`r")
    $k = 0
    while ($k -lt $Lines) {
        $l = $sp.ReadLine().TrimEnd("`r")
        if ($l.StartsWith("dc ") -or $l.StartsWith("!!")) { Write-Host $l; $k++ }
    }
    $sp.Write("`r")
    Start-Sleep -Milliseconds 300
}
finally {
    $sp.Close()
}
