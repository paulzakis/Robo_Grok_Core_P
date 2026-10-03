# Scan axis C (J6) from -135 deg to +135 deg in 5 seconds.
# -135 = 500 us, 0 = 1500 us, +135 = 2500 us.
# The 407 prints >PW: on its own USB COM. That line is the measurement.
# Pass: every sample is within 80 us of the width the 743 was commanded to make.
param(
	[int]$ToleranceUs = 80
)

$ErrorActionPreference = "Stop"

function Get-RobotPort([string]$token) {
	$items = @(Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match "\(COM\d+\)" })
	foreach ($item in $items) {
		if ($item.Name -like "*$token*") {
			$match = [regex]::Match($item.Name, "\((COM\d+)\)")
			if ($match.Success) { return $match.Groups[1].Value }
		}
	}
	return $null
}

function Open-RobotPort([string]$portName) {
	$port = New-Object System.IO.Ports.SerialPort $portName, 115200
	$port.NewLine = "`n"
	$port.DtrEnable = $true
	$port.RtsEnable = $true
	$port.ReadTimeout = 200
	$port.WriteTimeout = 500
	$port.Open()
	return $port
}

function Take-Lines([System.IO.Ports.SerialPort]$port, [ref]$carry) {
	$chunk = ""
	try { $chunk = $port.ReadExisting() } catch { $chunk = "" }
	if ([string]::IsNullOrEmpty($chunk)) { return @() }
	$text = $carry.Value + $chunk
	$parts = $text -split "`n", -1
	$carry.Value = $parts[$parts.Length - 1]
	if ($parts.Length -le 1) { return @() }
	return @($parts[0..($parts.Length - 2)])
}

function Width-ForDeg([double]$deg) {
	$pulse = 1500.0 + ($deg * (1000.0 / 135.0))
	if ($pulse -lt 500.0) { $pulse = 500.0 }
	if ($pulse -gt 2500.0) { $pulse = 2500.0 }
	return [int][Math]::Round($pulse)
}

$port743 = Get-RobotPort "Robot743"
$port407 = Get-RobotPort "Robot407"
if (-not $port743 -or -not $port407) {
	Write-Output "FAIL ports 743=$port743 407=$port407"
	exit 2
}
Write-Output "743=$port743 407=$port407"

$link743 = $null
$link407 = $null
$carry743 = ""
$carry407 = ""
$failCount = 0
$maxAbs = 0
try {
	$link743 = Open-RobotPort $port743
	$link407 = Open-RobotPort $port407
	Start-Sleep -Milliseconds 300
	[void](Take-Lines $link743 ([ref]$carry743))
	[void](Take-Lines $link407 ([ref]$carry407))
	$link743.WriteLine("M212 C1")
	$link743.WriteLine("G90")
	$link743.WriteLine("M211 S0")
	$armed = $false
	$armDeadline = [DateTime]::UtcNow.AddMilliseconds(800)
	while ([DateTime]::UtcNow -lt $armDeadline) {
		foreach ($line in @(Take-Lines $link743 ([ref]$carry743))) {
			if ($line -match ">SRV:") {
				Write-Output ("743 " + $line.Trim())
				$armed = $true
			}
		}
		[void](Take-Lines $link407 ([ref]$carry407))
		Start-Sleep -Milliseconds 20
	}
	if (-not $armed) { Write-Output "WARN no >SRV: from 743 before the scan" }

	# The servo arms at 1500 us. Wait until the first G0 is visible on the 407
	# before the timed sweep, or step 0 samples that neutral pulse.
	$link743.WriteLine("G0 C-135.000 F60")
	$settleDeadline = [DateTime]::UtcNow.AddMilliseconds(500)
	$settled = $false
	while ([DateTime]::UtcNow -lt $settleDeadline) {
		foreach ($line in @(Take-Lines $link407 ([ref]$carry407))) {
			if ($line.StartsWith(">PW:") -and ($line -match "C=(\d+)")) {
				$seen = [int]$Matches[1]
				if ([Math]::Abs($seen - 500) -le $ToleranceUs) { $settled = $true }
			}
		}
		[void](Take-Lines $link743 ([ref]$carry743))
		if ($settled) { break }
		Start-Sleep -Milliseconds 10
	}
	if (-not $settled) { Write-Output "WARN axis 6 did not settle at 500 us" }

	$clock = [Diagnostics.Stopwatch]::StartNew()
	$stepCount = 50
	for ($step = 0; $step -le $stepCount; $step++) {
		$dueMs = $step * 100
		while ($clock.ElapsedMilliseconds -lt $dueMs) { Start-Sleep -Milliseconds 5 }
		$deg = -135.0 + (270.0 * $step / $stepCount)
		$expectUs = Width-ForDeg $deg
		$link743.WriteLine(("G0 C{0:0.000} F60" -f $deg))
		$readUntil = $clock.ElapsedMilliseconds + 80
		$measured = -1
		$lineRaw = ""
		while ($clock.ElapsedMilliseconds -lt $readUntil) {
			foreach ($line in @(Take-Lines $link407 ([ref]$carry407))) {
				if ($line.StartsWith(">PW:") -and ($line -match "C=(\d+)")) {
					$measured = [int]$Matches[1]
					$lineRaw = $line
				}
			}
			[void](Take-Lines $link743 ([ref]$carry743))
			Start-Sleep -Milliseconds 10
		}
		$errUs = 0
		$mark = "OK"
		if ($measured -lt 0) {
			$failCount++
			$mark = "NO-READ"
			$errUs = 9999
		}
		else {
			$errUs = $measured - $expectUs
			$absErr = [Math]::Abs($errUs)
			if ($absErr -gt $maxAbs) { $maxAbs = $absErr }
			if ($absErr -gt $ToleranceUs) {
				$failCount++
				$mark = "FAIL"
			}
		}
		$raw = ""
		if ($lineRaw -match "Ch=(\d+)") { $raw = "  rawH=" + $Matches[1] }
		if ($lineRaw -match "Cp=(\d+)") { $raw = $raw + " rawP=" + $Matches[1] }
		Write-Output ("{0,5:0.0} deg  expect {1,4} us  407 {2,4} us  err {3,5}  {4}{5}" -f $deg, $expectUs, $measured, $errUs, $mark, $raw)
	}
}
finally {
	if ($link743 -ne $null) { $link743.Close() }
	if ($link407 -ne $null) { $link407.Close() }
}

if ($failCount -eq 0) {
	Write-Output ("PASS axis6 scan  maxAbs={0} us  tol={1} us" -f $maxAbs, $ToleranceUs)
	exit 0
}
Write-Output ("FAIL axis6 scan  fails={0}  maxAbs={1} us  tol={2} us" -f $failCount, $maxAbs, $ToleranceUs)
exit 1
