# Identify the two ST-Links by SWD core, then program Control + Monitor.
# Both dongles currently report the same USB serial, so adapter serial cannot
# tell them apart. Hold one, program the other, then program the first.
$ErrorActionPreference = 'Stop'
$Ocd = 'C:\Users\karl6\AppData\Local\VisualGDB\EmbeddedDebugPackages\com.sysprogs.arm.openocd\bin\openocd.exe'
$Scripts = 'C:/Users/karl6/AppData/Local/VisualGDB/EmbeddedDebugPackages/com.sysprogs.arm.openocd/share/openocd/scripts'
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$ElfDir = ($Here + '\_buildcheck').Replace('\', '/')
$HoldOut = Join-Path $env:TEMP 'rgc_stlink_hold_out.log'
$HoldErr = Join-Path $env:TEMP 'rgc_stlink_hold_err.log'
$HoldCfg = Join-Path $env:TEMP 'rgc_hold.cfg'
$ProgCfg = Join-Path $env:TEMP 'rgc_prog.cfg'

function Write-OcdCfg([string]$Path, [string]$TargetCfg, [string]$Elf, [int]$GdbPort, [int]$TclPort, [int]$TelnetPort, [bool]$Program) {
	$lines = @(
		'source [find interface/stlink.cfg]',
		'transport select swd',
		("gdb_port " + $GdbPort),
		("tcl_port " + $TclPort),
		("telnet_port " + $TelnetPort),
		('source [find ' + $TargetCfg + ']')
	)
	if ($Program) {
		$lines += ('program ' + $Elf + ' verify reset exit')
	}
	Set-Content -Path $Path -Value $lines -Encoding ASCII
}

function Invoke-OcdCfg([string]$Cfg) {
	& $Ocd -s $Scripts -f $Cfg
	if ($LASTEXITCODE -ne 0) { throw "OpenOCD failed: $LASTEXITCODE" }
}

if (-not (Test-Path $Ocd)) { throw "OpenOCD not found: $Ocd" }
if (-not (Test-Path "$ElfDir/H743.elf")) { throw "Missing $ElfDir/H743.elf - run build.bat" }
if (-not (Test-Path "$ElfDir/F407.elf")) { throw "Missing $ElfDir/F407.elf - run build.bat" }

Write-Host '==== HOLD first ST-Link and read core ===='
Remove-Item $HoldOut, $HoldErr -ErrorAction SilentlyContinue
Write-OcdCfg $HoldCfg 'target/stm32h7x.cfg' '' 3334 6667 4445 $false
$hold = Start-Process -FilePath $Ocd -ArgumentList @('-s', $Scripts, '-f', $HoldCfg) `
	-RedirectStandardOutput $HoldOut -RedirectStandardError $HoldErr -PassThru -NoNewWindow

$core = $null
for ($i = 0; $i -lt 40; $i++) {
	Start-Sleep -Milliseconds 250
	$txt = ''
	if (Test-Path $HoldErr) { $txt += Get-Content $HoldErr -Raw -ErrorAction SilentlyContinue }
	if (Test-Path $HoldOut) { $txt += Get-Content $HoldOut -Raw -ErrorAction SilentlyContinue }
	if ($txt -match 'Cortex-M7') { $core = 'M7'; break }
	if ($txt -match 'Cortex-M4') { $core = 'M4'; break }
	if ($txt -match 'Error:') { break }
	if ($hold.HasExited) { break }
}
if ($core -eq $null) {
	Stop-Process -Id $hold.Id -Force -ErrorAction SilentlyContinue
	Get-Content $HoldErr, $HoldOut -ErrorAction SilentlyContinue
	throw 'Could not identify first ST-Link core'
}

Write-Host "First ST-Link (held) is Cortex-$core"
if ($core -eq 'M7') {
	$heldElf = "$ElfDir/H743.elf"
	$heldCfg = 'target/stm32h7x.cfg'
	$freeElf = "$ElfDir/F407.elf"
	$freeCfg = 'target/stm32f4x.cfg'
	$freeName = 'F407 MONITOR'
	$heldName = 'H743 CONTROL'
} else {
	$heldElf = "$ElfDir/F407.elf"
	$heldCfg = 'target/stm32f4x.cfg'
	$freeElf = "$ElfDir/H743.elf"
	$freeCfg = 'target/stm32h7x.cfg'
	$freeName = 'H743 CONTROL'
	$heldName = 'F407 MONITOR'
}

# Identify used stm32h7x.cfg on both cores. Re-hold the first dongle with
# its real target so OpenOCD does not drop it before the free dongle is programmed.
Stop-Process -Id $hold.Id -Force -ErrorAction SilentlyContinue
Start-Sleep -Milliseconds 400
Remove-Item $HoldOut, $HoldErr -ErrorAction SilentlyContinue
Write-OcdCfg $HoldCfg $heldCfg '' 3334 6667 4445 $false
$hold = Start-Process -FilePath $Ocd -ArgumentList @('-s', $Scripts, '-f', $HoldCfg) `
	-RedirectStandardOutput $HoldOut -RedirectStandardError $HoldErr -PassThru -NoNewWindow
$heldOk = $false
for ($i = 0; $i -lt 40; $i++) {
	Start-Sleep -Milliseconds 250
	$txt = ''
	if (Test-Path $HoldErr) { $txt += Get-Content $HoldErr -Raw -ErrorAction SilentlyContinue }
	if (Test-Path $HoldOut) { $txt += Get-Content $HoldOut -Raw -ErrorAction SilentlyContinue }
	if ($txt -match 'Cortex-M') { $heldOk = $true; break }
	if ($hold.HasExited) { break }
}
if (-not $heldOk) {
	Stop-Process -Id $hold.Id -Force -ErrorAction SilentlyContinue
	Get-Content $HoldErr, $HoldOut -ErrorAction SilentlyContinue
	throw 'Could not re-hold first ST-Link'
}

Write-Host "==== FLASH $freeName (free ST-Link) ===="
Write-OcdCfg $ProgCfg $freeCfg $freeElf 3335 6668 4446 $true
Invoke-OcdCfg $ProgCfg

Write-Host '==== RELEASE first ST-Link ===='
Stop-Process -Id $hold.Id -Force -ErrorAction SilentlyContinue
Start-Sleep -Milliseconds 500

Write-Host "==== FLASH $heldName (first ST-Link) ===="
Write-OcdCfg $ProgCfg $heldCfg $heldElf 3333 6666 4444 $true
Invoke-OcdCfg $ProgCfg

Write-Host 'BOTH FLASHED OK'
exit 0
