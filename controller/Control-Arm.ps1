param(
    [string]$Port = 'COM3',
    [string]$Command
)

$ErrorActionPreference = 'Stop'
$limits = @{
    B = @(0, 180)
    A = @(20, 150)
    S = @(0, 180)
    C = @(10, 120)
}

$serial = New-Object -TypeName System.IO.Ports.SerialPort -ArgumentList $Port, 9600, 'None', 8, 'One'
$serial.ReadTimeout = 1200
$serial.WriteTimeout = 1200
$serial.NewLine = "`n"
try {
    Write-Host 'Enter one or more commands, for example b90 a90 s150 c20. R reconnects, Q exits.'
    Write-Host "Using $Port. Close PuTTY before running this tool."
    Write-Host '? = check both boards. B90 = base, A50 = large arm, S150 = small arm, C10 = claw.'
    $singleCommand = $PSBoundParameters.ContainsKey('Command')
    do {
        $inputLine = if ($singleCommand) { $Command } else { Read-Host 'Command (Q to exit)' }
        if ($null -eq $inputLine) { break }
        $inputLine = $inputLine.Trim().ToUpperInvariant()
        if ($inputLine -eq 'Q') { break }
        if ($inputLine -eq 'R') {
            $serial.Close()
            try {
                $serial.Open()
                Write-Host "Reconnected to $Port. Enter ? to check both boards."
            } catch {
                Write-Host "Connection failed: $($_.Exception.GetBaseException().Message)"
            }
            continue
        }
        $commands = @($inputLine -split '\s+' | Where-Object { $_ })
        $validationError = $null
        if (!$commands.Count) { continue }
        foreach ($item in $commands) {
            if ($item -eq '?' -and $commands.Count -eq 1) { continue }
            if ($item -notmatch '^([BASC])([0-9]{1,3})$') {
                $validationError = "Invalid command: $item. Use a space between commands."
                break
            }
            $channel = $Matches[1]
            $range = $limits[$channel]
            $angle = [int]$Matches[2]
            if ($angle -lt $range[0] -or $angle -gt $range[1]) {
                $validationError = "$item is out of range. $channel must be $($range[0])-$($range[1])."
                break
            }
        }
        if ($validationError) {
            if ($singleCommand) { throw $validationError }
            Write-Host "$validationError No commands from this line were sent."
            continue
        }
        try {
            if (!$serial.IsOpen) { $serial.Open() }
            $serial.DiscardInBuffer()
            foreach ($item in $commands) {
                $serial.WriteLine($item)
                $responseCount = if ($item -eq '?') { 2 } else { 1 }
                for ($i = 0; $i -lt $responseCount; $i++) {
                    $reply = $serial.ReadLine().Trim()
                    Write-Output $reply
                    if ($reply -match '^ERR(?: |$)| (?:LIMIT|OFFLINE)$') {
                        throw "Stopped at $item ($reply)."
                    }
                }
            }
        } catch {
            $serial.Close()
            if ($singleCommand) { throw }
            Write-Host "Sending stopped: $($_.Exception.GetBaseException().Message)"
            Write-Host 'Earlier commands may have started moving. Check power and Bluetooth, then enter R to reconnect.'
        }
    } while (!$singleCommand)
} finally {
    $serial.Dispose()
}
