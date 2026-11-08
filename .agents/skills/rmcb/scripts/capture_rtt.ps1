# Own the OpenOCD child and raw byte transport in one cleanup scope.
$ErrorActionPreference = 'Stop'
$options = @{
    config = 'openocd.cfg'; output = 'log/rtt.txt'; channel = '0'; port = ''
    duration = '10'; 'rtt-address' = '0x20000000'; 'rtt-size' = '0x20000'
    'polling-ms' = '10'; 'connect-timeout' = '15'; openocd = 'openocd'
}
if ($env:OPENOCD) { $options.openocd = $env:OPENOCD }
$append = $false
$continuous = $false
$durationSpecified = $false
$child = $null
$client = $null
$file = $null
$logOut = $null
$logErr = $null
$status = 1
try {
    for ($i = 0; $i -lt $args.Count; $i++) {
        $arg = $args[$i]
        if ($arg -in @('-h', '--help', '/?')) {
            [Console]::WriteLine('Usage: powershell.exe -NoProfile -ExecutionPolicy Bypass -File capture_rtt.ps1 [--config PATH] [--output PATH] [--append] [--channel N] [--port N] [--duration SECONDS | --continuous] [--rtt-address ADDRESS] [--rtt-size SIZE] [--polling-ms N] [--connect-timeout N] [--openocd PATH]')
            [Console]::WriteLine('Defaults: openocd.cfg, log/rtt.txt, channel 0, free port, duration 10 seconds, SRAM 0x20000000/0x20000, polling 10 ms, connect timeout 15 seconds. Executable: OPENOCD environment or PATH.')
            exit 0
        }
        if ($arg -eq '--append') { $append = $true; continue }
        if ($arg -eq '--continuous') { $continuous = $true; continue }
        if (-not $arg.StartsWith('--') -or -not $options.ContainsKey($arg.Substring(2))) { throw "Unknown option: $arg" }
        $key = $arg.Substring(2)
        if ($i + 1 -ge $args.Count -or $args[$i + 1].StartsWith('--')) { throw "$arg requires a value" }
        $options[$key] = $args[++$i]
        if ($key -eq 'duration') { $durationSpecified = $true }
    }
    if ($continuous -and $durationSpecified) { throw '--continuous and --duration are mutually exclusive' }
    foreach ($key in @('channel', 'polling-ms', 'connect-timeout', 'port')) {
        if ($key -eq 'port' -and $options[$key] -eq '') { continue }
        $number = 0
        if ($options[$key] -notmatch '^[0-9]+$' -or -not [int]::TryParse($options[$key], [ref]$number)) { throw "--$key must be an integer" }
        if (($key -ne 'channel' -and $number -le 0) -or ($key -eq 'port' -and $number -gt 65535)) { throw "--$key is out of range" }
        $options[$key] = [string]$number
    }
    foreach ($key in @('rtt-address', 'rtt-size')) {
        $value = $options[$key]
        if ($value -notmatch '^(0[xX][0-9a-fA-F]+|[0-9]+)$') { throw "--$key must be an integer" }
        $number = if ($value -match '^0[xX]') { [Convert]::ToUInt32($value.Substring(2), 16) } else { [Convert]::ToUInt32($value, 10) }
        if ($key -eq 'rtt-size' -and $number -eq 0) { throw '--rtt-size must be positive' }
        $options[$key] = '0x{0:X}' -f $number
    }
    $duration = 0.0
    if ($options.duration -notmatch '^[0-9]+([.][0-9]+)?$' -or
        -not [double]::TryParse($options.duration, [Globalization.NumberStyles]::AllowDecimalPoint, [Globalization.CultureInfo]::InvariantCulture, [ref]$duration) -or
        $duration -le 0 -or [double]::IsInfinity($duration)) { throw '--duration must be positive' }
    $config = (Resolve-Path -LiteralPath $options.config).Path
    $output = [IO.Path]::GetFullPath($options.output)
    $executable = (Get-Command $options.openocd -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
    if (-not $options.port) {
        $listener = [Net.Sockets.TcpListener]::new([Net.IPAddress]::Loopback, 0)
        try { $listener.Start(); $options.port = [string]$listener.LocalEndpoint.Port }
        finally { $listener.Stop() }
    }
    $logOut = [IO.Path]::GetTempFileName()
    $logErr = [IO.Path]::GetTempFileName()
    $command = "init; rtt setup $($options['rtt-address']) $($options['rtt-size']); rtt polling_interval $($options['polling-ms']); rtt start; rtt server start $($options.port) $($options.channel)"
    $arguments = '-f "' + $config + '" -c "gdb port disabled; telnet port disabled; tcl port disabled" -c "' + $command + '"'
    $child = Start-Process -FilePath $executable -ArgumentList $arguments -PassThru -WindowStyle Hidden -RedirectStandardOutput $logOut -RedirectStandardError $logErr
    $watch = [Diagnostics.Stopwatch]::StartNew()
    while ($watch.Elapsed.TotalSeconds -lt [int]$options['connect-timeout']) {
        if ($child.HasExited) { throw 'OpenOCD exited before the RTT server became ready' }
        $candidate = [Net.Sockets.TcpClient]::new()
        try { $candidate.Connect('127.0.0.1', [int]$options.port); $client = $candidate; break }
        catch { $candidate.Dispose(); Start-Sleep -Milliseconds 100 }
    }
    if (-not $client) { throw 'Timed out connecting to OpenOCD RTT server' }
    Start-Sleep -Milliseconds 100
    if ($child.HasExited) { throw 'OpenOCD exited during RTT server startup' }
    $mode = if ($append) { [IO.FileMode]::Append } else { [IO.FileMode]::Create }
    [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($output)) | Out-Null
    $file = [IO.File]::Open($output, $mode, [IO.FileAccess]::Write, [IO.FileShare]::ReadWrite)
    $stream = $client.GetStream()
    $stdout = [Console]::OpenStandardOutput()
    $buffer = New-Object byte[] 4096
    [Console]::Error.WriteLine("Capturing RTT channel $($options.channel) -> $output (Ctrl+C to stop)")
    $watch.Restart()
    while ($continuous -or $watch.Elapsed.TotalSeconds -lt $duration) {
        if ($child.HasExited) { throw 'OpenOCD exited during capture' }
        if (-not $client.Client.Poll(50000, [Net.Sockets.SelectMode]::SelectRead)) { continue }
        $count = $stream.Read($buffer, 0, $buffer.Length)
        if ($count -eq 0) { throw 'RTT connection closed during capture' }
        $file.Write($buffer, 0, $count)
        $file.Flush()
        $stdout.Write($buffer, 0, $count)
        $stdout.Flush()
    }
    if ($child.HasExited) { throw 'OpenOCD exited during capture' }
    [Console]::Error.WriteLine("`nCapture stopped; saved raw RTT data to $output")
    $status = 0
}
catch { [Console]::Error.WriteLine("error: $($_.Exception.Message)") }
finally {
    if ($file) { $file.Dispose() }
    if ($client) { $client.Dispose() }
    if ($child) {
        if (-not $child.HasExited) { $child.Kill(); $child.WaitForExit() }
        $child.Dispose()
    }
    foreach ($log in @($logOut, $logErr)) {
        if ($log -and [IO.File]::Exists($log)) {
            if ($status -ne 0) { [Console]::Error.Write([IO.File]::ReadAllText($log)) }
            [IO.File]::Delete($log)
        }
    }
}
exit $status
