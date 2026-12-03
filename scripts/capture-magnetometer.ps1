param(
    [string]$Port = 'COM4',
    [int]$Seconds = 60,
    [string]$OutputPath = 'build/magnetometer-calibration.csv',
    [string]$Instructions = 'Slowly rotate through ALL orientations now.'
)

$ErrorActionPreference = 'Stop'
$outputFile = [System.IO.Path]::GetFullPath($OutputPath)
[void][System.IO.Directory]::CreateDirectory([System.IO.Path]::GetDirectoryName($outputFile))
$connection = [System.IO.Ports.SerialPort]::new(
    $Port, 115200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$connection.ReadTimeout = 500
$writer = $null
$sampleCount = 0
try {
    $connection.Open()
    $connection.DiscardInBuffer()
    $writer = [System.IO.StreamWriter]::new($outputFile, $false)
    $writer.WriteLine('time_ms,x_nt,y_nt,z_nt')
    $captureClock = [System.Diagnostics.Stopwatch]::StartNew()
    Write-Output "Recording $Seconds seconds. $Instructions"
    while ($captureClock.Elapsed.TotalSeconds -lt $Seconds) {
        try { $line = $connection.ReadLine() }
        catch [System.TimeoutException] { continue }
        if ($line -match 'LIS2MDL X=(-?\d+) Y=(-?\d+) Z=(-?\d+) nT') {
            $writer.WriteLine(('{0},{1},{2},{3}' -f $captureClock.ElapsedMilliseconds,
                $Matches[1], $Matches[2], $Matches[3]))
            $sampleCount++
        }
    }
    Write-Output "Saved $sampleCount raw samples to $outputFile"
    if ($sampleCount -lt 300) { throw 'Not enough samples for calibration.' }
}
finally {
    if ($null -ne $writer) { $writer.Dispose() }
    if ($connection.IsOpen) { $connection.Close() }
    $connection.Dispose()
}
