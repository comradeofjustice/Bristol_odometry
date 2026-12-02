# Wi-Fi logger for Path_Reproduction_Robot2 (Windows PowerShell, no Python needed).
# Same behaviour as the teammate's wifi_logger.py:
#   - connects to the robot (192.168.4.1:80), asks it to resend a finished run ("R")
#   - every run is saved as its own CSV in the "logs" folder next to this script:
#       logs\path_robot2_t<trial>_<date>_<time>.csv
#   - '#' status lines go to logs\session_<date>_<time>_events.txt
#   - a run already saved completely is not saved twice
#   - keeps retrying, so it can stay open for all trials (close the window to stop)
param(
    [string]$RobotHost = "192.168.4.1",
    [int]$Port = 80,
    [string]$Prefix = "path_robot2"
)

$Header = "run,time_ms,segment,left_pwm,right_pwm,left_counts,right_counts,x_mm,y_mm,theta_rad"
$NFields = 10
$enc = New-Object System.Text.UTF8Encoding($false)

$logsDir = Join-Path $PSScriptRoot "logs"
if (-not (Test-Path $logsDir)) { New-Item -ItemType Directory -Path $logsDir | Out-Null }
$eventsPath = Join-Path $logsDir ("session_" + (Get-Date -Format "yyyyMMdd_HHmmss") + "_events.txt")
$ev = New-Object System.IO.StreamWriter($eventsPath, $true, $enc)
$ev.AutoFlush = $true
$ev.WriteLine("# logger start " + (Get-Date -Format "yyyy-MM-dd HH:mm:ss") + " ${RobotHost}:${Port}")

Write-Host "CSV files -> $logsDir\${Prefix}_t<trial>_<date>_<time>.csv (one per run)"
Write-Host "Leave this window open for all trials. Close it when you have finished."
Write-Host ""

$completed = @{}
$script:csv = $null; $script:csvPath = $null; $script:rows = 0; $script:key = $null; $script:last = $null
$skipping = $false
$saved = New-Object System.Collections.ArrayList

function Close-Incomplete($reason) {
    if ($script:csv) {
        $script:csv.Close()
        $newPath = $script:csvPath.Substring(0, $script:csvPath.Length - 4) + "_INCOMPLETE.csv"
        Move-Item -Force $script:csvPath $newPath
        $msg = "INCOMPLETE ($reason): " + (Split-Path $newPath -Leaf) + " - the robot will resend the full run when you reconnect"
        Write-Host ""; Write-Host $msg -ForegroundColor Yellow
        $ev.WriteLine("# $msg")
    }
    $script:csv = $null; $script:csvPath = $null; $script:rows = 0; $script:key = $null; $script:last = $null
}

function Close-Current {
    if ($script:csv) {
        $script:csv.Close()
        if ($script:key) { $completed[$script:key] = $true }
        $msg = "saved $($script:rows) rows -> " + (Split-Path $script:csvPath -Leaf)
        if ($script:last) { $msg += " | final odometry x $($script:last[7]) mm, y $($script:last[8]) mm" }
        Write-Host ""; Write-Host $msg -ForegroundColor Green
        $ev.WriteLine("# $msg")
        [void]$saved.Add($script:csvPath)
    }
    $script:csv = $null; $script:csvPath = $null; $script:rows = 0; $script:key = $null; $script:last = $null
}

function Open-New($key, $startLine) {
    if ($script:csv) { Close-Incomplete "a new START arrived" }
    $name = $Prefix
    if ($startLine -match "trial=(\d+)") { $name = "${Prefix}_t$($Matches[1])" }
    $stamp = Get-Date -Format "yyyyMMdd_HHmmss"
    $path = Join-Path $logsDir "${name}_${stamp}.csv"
    $n = 2
    while (Test-Path $path) { $path = Join-Path $logsDir "${name}_${stamp}_$n.csv"; $n++ }
    $script:csv = New-Object System.IO.StreamWriter($path, $false, $enc)
    $script:csv.AutoFlush = $true
    $script:csv.WriteLine($Header)
    $script:csvPath = $path; $script:key = $key
    Write-Host ""; Write-Host "new trial -> $path" -ForegroundColor Cyan
}

while ($true) {
    $client = $null
    try {
        $client = New-Object System.Net.Sockets.TcpClient
        $ar = $client.BeginConnect($RobotHost, $Port, $null, $null)
        if (-not $ar.AsyncWaitHandle.WaitOne(5000)) { throw "connect timeout" }
        $client.EndConnect($ar)
        $stream = $client.GetStream()
        $reader = New-Object System.IO.StreamReader($stream, $enc)
        $writer = New-Object System.IO.StreamWriter($stream, $enc)
        $writer.NewLine = "`n"; $writer.AutoFlush = $true
        Write-Host ""; Write-Host "connected to ${RobotHost}:${Port} - waiting for the robot (a finished run is resent automatically)" -ForegroundColor Green
        $ev.WriteLine((Get-Date -Format "HH:mm:ss") + " # connected")
        $writer.WriteLine("R")
        while ($true) {
            $line = $reader.ReadLine()
            if ($line -eq $null) { throw "closed by robot" }
            $line = $line.Trim()
            if ($line -eq "" -or $line.StartsWith("run,")) { continue }
            if ($line.StartsWith("#")) {
                $ev.WriteLine((Get-Date -Format "HH:mm:ss") + " " + $line)
                if ($line.StartsWith("# START")) {
                    $key = $null
                    if ($line -match "boot=(\w+)\s+run=(\d+)") { $key = "$($Matches[1])_$($Matches[2])" }
                    if ($key -and $completed.ContainsKey($key)) {
                        $skipping = $true
                        Write-Host ""; Write-Host "(resend of a run already saved - ignored)"
                        continue
                    }
                    $skipping = $false
                    Open-New $key $line
                }
                if ($skipping) { if ($line.StartsWith("# STOP")) { $skipping = $false }; continue }
                Write-Host ""; Write-Host $line
                if ($line.StartsWith("# STOP")) { Close-Current }
                continue
            }
            $parts = $line.Split(",")
            if ($parts.Length -ne $NFields) { $ev.WriteLine("# malformed line skipped: $line"); continue }
            if ($skipping) { continue }
            if (-not $script:csv) { $ev.WriteLine("# row before START (not saved): $line"); continue }
            $script:csv.WriteLine($line)
            $script:rows++
            $script:last = $parts
            if ($script:rows % 25 -eq 0) {
                Write-Host -NoNewline ("`rreceiving t={0:N2}s  segment {1}  odometry x {2} y {3} mm      " -f ([int]$parts[1] / 1000.0), $parts[2], $parts[7], $parts[8])
            }
        }
    } catch {
        $skipping = $false
        if ($script:csv) { Close-Incomplete "link lost: $_" }
        $ev.WriteLine("# not connected ($_) at " + (Get-Date -Format "HH:mm:ss"))
        Write-Host -NoNewline "`rnot connected - is the laptop on the robot's Wi-Fi (Robot2ya)? retrying...          "
        Start-Sleep -Seconds 1
    } finally {
        if ($client) { $client.Close() }
    }
}
