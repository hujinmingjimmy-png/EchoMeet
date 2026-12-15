param(
    [string]$PortName = "COM6",
    [int]$Seconds = 50,
    [string]$Out = "D:\liuchao\esp_project\_cap.csv"
)
# Capture DOA status lines from the ESP32 serial port into a CSV file.
# ASCII-only on purpose (Windows PowerShell 5.1 reads BOM-less scripts as ANSI).
$port = New-Object System.IO.Ports.SerialPort $PortName, 115200, "None", 8, "One"
$port.ReadTimeout = 100
$port.Encoding = [System.Text.Encoding]::UTF8
$port.Open()
Start-Sleep -Milliseconds 250
$port.DiscardInBuffer()
$port.DtrEnable = $false
$port.RtsEnable = $true
Start-Sleep -Milliseconds 150
$port.RtsEnable = $false
$sw = [Diagnostics.Stopwatch]::StartNew()
$buf = New-Object System.Text.StringBuilder
while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
    try { $s = $port.ReadExisting(); if ($s) { [void]$buf.Append($s) } } catch {}
    Start-Sleep -Milliseconds 15
}
$port.Close()
$raw = $buf.ToString()
Set-Content -Path ($Out -replace '\.csv$', '.raw.txt') -Value $raw -Encoding UTF8
$lines = $raw -split "`r`n"
$rows = New-Object System.Collections.Generic.List[string]
$rows.Add("ms,az,el,conf,res,pairs,rms,tdoa")
$sound = New-Object System.Collections.Generic.List[string]
$t0 = $null
$lastMs = 0
foreach ($l in $lines) {
    # ASCII-only regex: the status line now has an optional human-readable
    # direction field before az (e.g. "ms | 方位 ... | az +12 el -5 |").
    if ($l -match '^\s*(\d+) ms \| (?:[^|]*\| )?az\s+([+-]?\d+) el\s+([+-]?\d+) \| conf\s+(\d+)% res\s+(\d+) mm \| (.*?) \| rms ([^|]+) \|') {
        $ms = [int]$Matches[1]
        if ($null -eq $t0) { $t0 = $ms }
        $lastMs = $ms
        $azv = $Matches[2]; $elv = $Matches[3]; $confv = $Matches[4]; $resv = $Matches[5]
        $pairs = $Matches[6].Trim().Replace(',', ';')
        $rmsv = $Matches[7].Trim().Replace(' ', ';')
        $tdoa = ""
        if ($l -match '\| TDOA (.*)$') { $tdoa = $Matches[1].Trim() }
        $rows.Add("$ms,$azv,$elv,$confv,$resv,$pairs,$rmsv,$tdoa")
    } elseif ($l -match '^\[SOUND\]') {
        $rel = if ($null -ne $t0) { [math]::Round(($lastMs - $t0) / 1000.0, 2) } else { 0 }
        $sound.Add("${rel}s $l")
    }
}
$rows | Set-Content -Path $Out -Encoding UTF8
"rows=$($rows.Count - 1) span=$([math]::Round(($sw.Elapsed.TotalSeconds), 1))s out=$Out"
"sound=$($sound.Count)"
$sound | Select-Object -First 20
