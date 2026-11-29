#requires -Version 5.1
$ErrorActionPreference = 'Stop'
$controller = Join-Path (Split-Path $PSScriptRoot -Parent) 'Control-Arm.ps1'

class TestSerial {
    [int]$ReadTimeout
    [int]$WriteTimeout
    [string]$NewLine
    [bool]$IsOpen
    [System.Collections.Generic.List[string]]$Writes = [System.Collections.Generic.List[string]]::new()
    [System.Collections.Generic.Queue[string]]$Replies = [System.Collections.Generic.Queue[string]]::new()
    [void] Open() { $this.IsOpen = $true }
    [void] Close() { $this.IsOpen = $false }
    [void] Dispose() { $this.Close() }
    [void] DiscardInBuffer() {}
    [void] WriteLine([string]$line) {
        if (!$this.IsOpen -or $this.NewLine -ne "`n") { throw 'Incorrect port setup' }
        $this.Writes.Add($line)
    }
    [string] ReadLine() {
        if (!$this.Replies.Count) { throw [TimeoutException]::new('No reply') }
        return $this.Replies.Dequeue()
    }
}

# Script scope makes this test double visible to the controller it invokes.
function New-Object($TypeName, $ArgumentList) {
    if ($TypeName -ne 'System.IO.Ports.SerialPort' -or
        ($ArgumentList -join ',') -ne 'COM999,9600,None,8,One') {
        throw "Unexpected constructor: $TypeName $ArgumentList"
    }
    return $serialFixture
}

function Test-Exchange($Line, [string[]]$Replies, [string[]]$Writes, [string]$ExpectedError) {
    $serialFixture = [TestSerial]::new()
    foreach ($reply in $Replies) { $serialFixture.Replies.Enqueue($reply) }
    $errorText = ''
    $output = [System.Collections.Generic.List[string]]::new()
    try {
        & $controller -Port 'COM999' -Command $Line 6>$null |
            ForEach-Object { $output.Add($_) }
    } catch { $errorText = $_.Exception.GetBaseException().Message }
    if ($errorText -notmatch $ExpectedError -or ($serialFixture.Writes -join ',') -cne ($Writes -join ',')) {
        throw "Unexpected result for '$Line': error '$errorText', writes '$($serialFixture.Writes -join ',')'"
    }
    if ($serialFixture.IsOpen -or ($output -join ',') -cne ($Replies -join ',')) {
        throw "Unexpected reply or unclosed port for '$Line'"
    }
}

Test-Exchange '?' @('MAIN OK','SMALL OK') @('?') '^$'
Test-Exchange 'b0 a20 s180 c120' @('BASE OK','ARM OK','SMALL OK','CLAW OK') @('B0','A20','S180','C120') '^$'
Test-Exchange 'B180 A150 S0 C10' @('BASE OK','ARM OK','SMALL OK','CLAW OK') @('B180','A150','S0','C10') '^$'
Test-Exchange 'B90 A151' @() @() 'out of range'
Test-Exchange 'B90 ?' @() @() 'Invalid command'
Test-Exchange 'A140 B45' @('ARM LIMIT') @('A140') 'Stopped at A140'
Test-Exchange 'S0 B45' @('SMALL LIMIT') @('S0') 'Stopped at S0'
Test-Exchange 'S120 C10' @('SMALL OFFLINE') @('S120') 'Stopped at S120'
Test-Exchange 'A135 C10' @('ERR small link') @('A135') 'Stopped at A135'
Test-Exchange 'S150 C10' @() @('S150') 'No reply'
Write-Output 'PASS: 10 controller exchanges with simulated serial I/O.'
