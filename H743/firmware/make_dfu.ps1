# Wrap H743.bin / F407.bin as ST DfuSe .dfu.
# Always writes _buildcheck\*.dfu and host\RoboSharpControl\firmware\.
# Writes C:\Users\karl6\Documents\UploadFiles\firmware\HYREL\ only with -PublishToUpload.
# build.bat does not pass -PublishToUpload. That switch is the PUBLISH command.
param(
	[switch]$PublishToUpload
)
$ErrorActionPreference = 'Stop'
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Build = Join-Path $Here '_buildcheck'
$HostFw = Join-Path $Here '..\host\RoboSharpControl\firmware'
$PublishRoot = 'C:\Users\karl6\Documents\UploadFiles\firmware\HYREL'

Add-Type -TypeDefinition @'
using System;
using System.IO;
using System.Text;
public static class DfuSeWriter
{
	public static uint Crc32(byte[] data, int length)
	{
		uint crc = 0xFFFFFFFFu;
		int index;
		for (index = 0; index < length; index++)
		{
			crc ^= data[index];
			int bit;
			for (bit = 0; bit < 8; bit++)
			{
				if ((crc & 1u) != 0)
					crc = (crc >> 1) ^ 0xEDB88320u;
				else
					crc >>= 1;
			}
		}
		return ~crc;
	}

	public static void Write(string binPath, uint address, string dfuPath, string targetName)
	{
		byte[] payload = File.ReadAllBytes(binPath);
		if (payload.Length < 1)
			throw new InvalidOperationException("empty bin: " + binPath);
		if (string.IsNullOrEmpty(targetName))
			targetName = "ST";
		if (targetName.Length > 254)
			targetName = targetName.Substring(0, 254);

		int elementSize = 8 + payload.Length;
		int targetSize = 274 + elementSize;
		int fileSize = 11 + targetSize + 16;
		byte[] file = new byte[fileSize];
		int pos = 0;

		byte[] sig = Encoding.ASCII.GetBytes("DfuSe");
		Buffer.BlockCopy(sig, 0, file, pos, 5); pos += 5;
		file[pos++] = 0x01;
		WriteU32(file, ref pos, (uint)fileSize);
		file[pos++] = 0x01;

		byte[] tgt = Encoding.ASCII.GetBytes("Target");
		Buffer.BlockCopy(tgt, 0, file, pos, 6); pos += 6;
		file[pos++] = 0x00;
		WriteU32(file, ref pos, 1u);
		byte[] nameBytes = Encoding.ASCII.GetBytes(targetName);
		Buffer.BlockCopy(nameBytes, 0, file, pos, nameBytes.Length);
		pos += 255;
		WriteU32(file, ref pos, (uint)elementSize);
		WriteU32(file, ref pos, 1u);

		WriteU32(file, ref pos, address);
		WriteU32(file, ref pos, (uint)payload.Length);
		Buffer.BlockCopy(payload, 0, file, pos, payload.Length);
		pos += payload.Length;

		WriteU16(file, ref pos, 0x0000);
		WriteU16(file, ref pos, 0xDF11);
		WriteU16(file, ref pos, 0x0483);
		WriteU16(file, ref pos, 0x011A);
		file[pos++] = (byte)'U';
		file[pos++] = (byte)'F';
		file[pos++] = (byte)'D';
		file[pos++] = 16;
		uint crc = Crc32(file, pos);
		WriteU32(file, ref pos, crc);

		Directory.CreateDirectory(Path.GetDirectoryName(dfuPath));
		File.WriteAllBytes(dfuPath, file);
	}

	static void WriteU16(byte[] file, ref int pos, ushort value)
	{
		file[pos++] = (byte)(value & 0xFF);
		file[pos++] = (byte)((value >> 8) & 0xFF);
	}

	static void WriteU32(byte[] file, ref int pos, uint value)
	{
		file[pos++] = (byte)(value & 0xFF);
		file[pos++] = (byte)((value >> 8) & 0xFF);
		file[pos++] = (byte)((value >> 16) & 0xFF);
		file[pos++] = (byte)((value >> 24) & 0xFF);
	}
}
'@

function Read-Define([string]$header, [string]$name) {
	foreach ($line in Get-Content $header) {
		if ($line -match ("^\s*#define\s+" + [regex]::Escape($name) + '\s+"([^"]+)"')) {
			return $Matches[1]
		}
	}
	return $null
}

$header = Join-Path $Here 'RevisionHistory.h'
$step = Read-Define $header 'MajorStep'
$hb = Read-Define $header 'HB_STRING'
if ([string]::IsNullOrWhiteSpace($step)) { $step = '0.000' }
if ([string]::IsNullOrWhiteSpace($hb)) { $hb = 'RGC' }

New-Item -ItemType Directory -Force -Path $HostFw | Out-Null
if ($PublishToUpload) { New-Item -ItemType Directory -Force -Path $PublishRoot | Out-Null }

$jobs = @(
	@{ Bin = 'H743.bin'; Dfu = 'RoboGrok_H743.dfu'; Pub = ("RoboGrok_H743_rev" + $step + ".dfu"); Name = ("RoboGrok H743 " + $hb) },
	@{ Bin = 'F407.bin'; Dfu = 'RoboGrok_F407.dfu'; Pub = ("RoboGrok_F407_rev" + $step + ".dfu"); Name = ("RoboGrok F407 " + $hb) }
)

foreach ($job in $jobs) {
	$binPath = Join-Path $Build $job.Bin
	if (-not (Test-Path $binPath)) { throw "Missing $binPath - run build.bat" }
	$dfuBuild = Join-Path $Build ($job.Bin -replace '\.bin$', '.dfu')
	$dfuHost = Join-Path $HostFw $job.Dfu
	[DfuSeWriter]::Write($binPath, 0x08000000, $dfuBuild, $job.Name)
	Copy-Item $dfuBuild $dfuHost -Force
	Write-Host ("DFU " + $job.Name + " -> " + $dfuHost)
	if ($PublishToUpload) {
		$binPub = Join-Path $PublishRoot ($job.Pub -replace '\.dfu$', '.Bin')
		$dfuPub = Join-Path $PublishRoot $job.Pub
		Copy-Item $binPath $binPub -Force
		Copy-Item $dfuBuild $dfuPub -Force
		Write-Host ("PUB " + $binPub)
		Write-Host ("PUB " + $dfuPub)
	}
}

Write-Host 'DFU files ready'
