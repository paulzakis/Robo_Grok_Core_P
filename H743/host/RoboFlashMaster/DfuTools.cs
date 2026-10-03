using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.IO.Ports;
using System.Management;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;

namespace RoboFlashMaster
{
	internal enum BoardKind
	{
		H743,
		F407
	}

	internal sealed class DfuHit
	{
		public BoardKind Kind;
		public bool Known;
		public string Serial = "";
		public string PortName = ""; /* USB1 from CubeProgrammer */
		public int DeviceId;
	}

	internal sealed class VcpHit
	{
		public string ComPort = "";
		public string Name = "";
	}

	internal static class DfuTools
	{
		public const int H743DeviceId = 0x0450;
		public const int F407DeviceId = 0x0413;

		public static string ToolsDirectory()
		{
			return Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "tools");
		}

		public static string DefaultImage(BoardKind kind)
		{
			string dfuName = (kind == BoardKind.H743) ? "RoboGrok_H743.dfu" : "RoboGrok_F407.dfu";
			string buildName = (kind == BoardKind.H743) ? "H743.dfu" : "F407.dfu";
			string root = @"C:\Users\karl6\Documents\GitHub\Robo_Grok_Core\H743";
			string[] candidates = new string[]
			{
				Path.Combine(root, "host", "RoboSharpControl", "firmware", dfuName),
				Path.Combine(root, "firmware", "_buildcheck", buildName),
				Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "firmware", dfuName)
			};
			int index;
			for (index = 0; index < candidates.Length; index++)
			{
				if (File.Exists(candidates[index]))
					return candidates[index];
			}
			return candidates[0];
		}

		public static bool TryParseDfu(string path, out string error)
		{
			error = "";
			try
			{
				byte[] fileData = File.ReadAllBytes(path);
				if (fileData.Length < 32)
				{
					error = "DFU file is too small";
					return false;
				}
				if (Encoding.ASCII.GetString(fileData, 0, 5) != "DfuSe")
				{
					error = "File signature is not DfuSe";
					return false;
				}
				if (fileData[5] != 1)
				{
					error = "DFU file version must be 1";
					return false;
				}
				int tail = fileData.Length;
				if (Encoding.ASCII.GetString(fileData, tail - 8, 3) != "UFD")
				{
					error = "DFU suffix is missing";
					return false;
				}
				return true;
			}
			catch (Exception ex)
			{
				error = ex.Message;
				return false;
			}
		}

		/* FlashMaster dfu2bin: DfuSe payload starts at 0x125 and the suffix is 16 bytes. */
		public static bool ExtractBin(string dfuPath, string binPath, out string error)
		{
			error = "";
			if (!TryParseDfu(dfuPath, out error))
				return false;
			byte[] source = File.ReadAllBytes(dfuPath);
			int prefixSize = 0x125;
			int suffixSize = 0x10;
			int length = source.Length - prefixSize - suffixSize;
			if (length < 1)
			{
				error = "DFU payload is empty";
				return false;
			}
			byte[] payload = new byte[length];
			Buffer.BlockCopy(source, prefixSize, payload, 0, length);
			File.WriteAllBytes(binPath, payload);
			return true;
		}

		public static void ReadUsb(out VcpHit h743, out VcpHit f407, out List<string> dfuSerials)
		{
			h743 = new VcpHit();
			f407 = new VcpHit();
			dfuSerials = new List<string>();
			ManagementObjectCollection collection;
			using (ManagementObjectSearcher searcher = new ManagementObjectSearcher(
				"SELECT Name, DeviceID FROM Win32_PnPEntity WHERE DeviceID LIKE 'USB%'"))
			{
				collection = searcher.Get();
			}
			foreach (ManagementObject device in collection)
			{
				object nameObject = device.GetPropertyValue("Name");
				object idObject = device.GetPropertyValue("DeviceID");
				string name = (nameObject == null) ? "" : nameObject.ToString();
				string deviceId = (idObject == null) ? "" : idObject.ToString();
				if (deviceId.IndexOf("PID_A743", StringComparison.OrdinalIgnoreCase) >= 0)
					TakeVcp(h743, name);
				else if (deviceId.IndexOf("PID_A407", StringComparison.OrdinalIgnoreCase) >= 0)
					TakeVcp(f407, name);
				else if (deviceId.IndexOf("PID_DF11", StringComparison.OrdinalIgnoreCase) >= 0)
				{
					int slash = deviceId.LastIndexOf('\\');
					if (slash >= 0 && slash + 1 < deviceId.Length)
						dfuSerials.Add(deviceId.Substring(slash + 1));
				}
				device.Dispose();
			}
			collection.Dispose();
		}

		private static void TakeVcp(VcpHit hit, string name)
		{
			Match com = Regex.Match(name, "\\((COM\\d+)\\)");
			if (!com.Success)
				return;
			hit.ComPort = com.Groups[1].Value;
			hit.Name = name;
		}

		public static List<DfuHit> QueryProgrammer(out string logText)
		{
			logText = "";
			List<DfuHit> hits = new List<DfuHit>();
			string cli = FindProgrammer();
			if (cli.Length == 0)
			{
				logText = "STM32_Programmer_CLI.exe was not found";
				return hits;
			}
			int code = Run(cli, "-l usb", 20000, out logText);
			if (code < 0)
				return hits;
			DfuHit current = null;
			string[] lines = logText.Split(new char[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
			int lineIndex;
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
			{
				string line = lines[lineIndex].Trim();
				if (line.StartsWith("Device Index", StringComparison.OrdinalIgnoreCase))
				{
					current = new DfuHit();
					int colon = line.IndexOf(':');
					if (colon >= 0)
						current.PortName = line.Substring(colon + 1).Trim();
					hits.Add(current);
				}
				else if (current != null && line.StartsWith("Serial number", StringComparison.OrdinalIgnoreCase))
				{
					int colon = line.IndexOf(':');
					if (colon >= 0)
						current.Serial = line.Substring(colon + 1).Trim();
				}
				else if (current != null && line.StartsWith("Device ID", StringComparison.OrdinalIgnoreCase))
				{
					int colon = line.IndexOf(':');
					if (colon >= 0)
					{
						string token = line.Substring(colon + 1).Trim();
						int deviceId;
						if (token.StartsWith("0x", StringComparison.OrdinalIgnoreCase))
							token = token.Substring(2);
						if (int.TryParse(token, System.Globalization.NumberStyles.HexNumber, null, out deviceId))
							current.DeviceId = deviceId;
					}
					if (current.DeviceId == H743DeviceId)
					{
						current.Kind = BoardKind.H743;
						current.Known = true;
					}
					else if (current.DeviceId == F407DeviceId)
					{
						current.Kind = BoardKind.F407;
						current.Known = true;
					}
				}
			}
			return hits;
		}

		public static string FindProgrammer()
		{
			string[] candidates = new string[]
			{
				@"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
				@"C:\Program Files (x86)\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
			};
			int index;
			for (index = 0; index < candidates.Length; index++)
			{
				if (File.Exists(candidates[index]))
					return candidates[index];
			}
			return "";
		}

		public static string SendM997(string comPort, out string reply)
		{
			reply = "";
			SerialPort port = new SerialPort(comPort, 115200, Parity.None, 8, StopBits.One);
			port.DtrEnable = true;
			port.RtsEnable = true;
			port.ReadTimeout = 400;
			port.WriteTimeout = 500;
			try
			{
				port.Open();
				System.Threading.Thread.Sleep(200);
				try { port.ReadExisting(); } catch (TimeoutException) { }
				port.Write("M997\n");
				System.Threading.Thread.Sleep(250);
				try { reply = port.ReadExisting(); } catch (TimeoutException) { }
			}
			finally
			{
				try
				{
					if (port.IsOpen)
						port.Close();
				}
				catch (IOException) { }
				port.Dispose();
			}
			return "";
		}

		public static string Ping(string comPort, out string reply)
		{
			reply = "";
			SerialPort port = new SerialPort(comPort, 115200, Parity.None, 8, StopBits.One);
			port.DtrEnable = true;
			port.RtsEnable = true;
			port.ReadTimeout = 800;
			port.WriteTimeout = 500;
			try
			{
				port.Open();
				System.Threading.Thread.Sleep(300);
				try { port.ReadExisting(); } catch (TimeoutException) { }
				port.Write(new byte[] { 0x07 }, 0, 1);
				System.Threading.Thread.Sleep(500);
				try { reply = port.ReadExisting(); } catch (TimeoutException) { }
			}
			finally
			{
				try
				{
					if (port.IsOpen)
						port.Close();
				}
				catch (IOException) { }
				port.Dispose();
			}
			return "";
		}

		public static string ReadCanSample(string comPort, int milliseconds, out string text)
		{
			text = "";
			SerialPort port = new SerialPort(comPort, 115200, Parity.None, 8, StopBits.One);
			port.DtrEnable = true;
			port.RtsEnable = true;
			port.ReadTimeout = 400;
			port.WriteTimeout = 500;
			StringBuilder sample = new StringBuilder();
			try
			{
				port.Open();
				DateTime end = DateTime.UtcNow.AddMilliseconds(milliseconds);
				while (DateTime.UtcNow < end)
				{
					try
					{
						string chunk = port.ReadExisting();
						if (!string.IsNullOrEmpty(chunk))
							sample.Append(chunk);
					}
					catch (TimeoutException) { }
					System.Threading.Thread.Sleep(100);
				}
			}
			finally
			{
				try
				{
					if (port.IsOpen)
						port.Close();
				}
				catch (IOException) { }
				port.Dispose();
			}
			text = sample.ToString();
			return "";
		}

		public static int FlashWithDfuUtil(string binPath, string serial, out string logText)
		{
			return FlashWithDfuUtil(binPath, serial, out logText, null);
		}

		public static int FlashWithDfuUtil(string binPath, string serial, out string logText, Action<string> onLine)
		{
			string exe = Path.Combine(ToolsDirectory(), "dfu-util.exe");
			if (!File.Exists(exe))
			{
				logText = "dfu-util.exe was not found in tools";
				if (onLine != null) onLine(logText);
				return -1;
			}
			string args = "-d 0483:df11 -a 0 -s 0x08000000:leave -D \"" + binPath + "\"";
			if (!string.IsNullOrEmpty(serial))
				args += " -S \"" + serial + "\"";
			return Run(exe, args, 120000, out logText, onLine);
		}

		public static int FlashWithProgrammer(string binPath, string portName, string serial, out string logText)
		{
			return FlashWithProgrammer(binPath, portName, serial, out logText, null);
		}

		public static int FlashWithProgrammer(string binPath, string portName, string serial, out string logText, Action<string> onLine)
		{
			string cli = FindProgrammer();
			if (cli.Length == 0)
			{
				logText = "STM32_Programmer_CLI.exe was not found";
				if (onLine != null) onLine(logText);
				return -1;
			}
			if (string.IsNullOrEmpty(portName))
				portName = "usb1";
			else
				portName = portName.ToLowerInvariant();
			string connect = "port=" + portName;
			if (!string.IsNullOrEmpty(serial))
				connect += " sn=" + serial;
			string writeArgs = "-c " + connect + " -w \"" + binPath + "\" 0x08000000 -v";
			int code = Run(cli, writeArgs, 120000, out logText, onLine);
			if (logText.IndexOf("Download verified successfully", StringComparison.OrdinalIgnoreCase) < 0)
				return (code == 0) ? -2 : code;
			string goLog;
			int goCode = Run(cli, "-c " + connect + " -g 0x08000000", 20000, out goLog, onLine);
			logText += "\n" + goLog;
			if (goLog.IndexOf("Start operation achieved successfully", StringComparison.OrdinalIgnoreCase) < 0)
				return (goCode == 0) ? code : goCode;
			return 0;
		}

		public static int Run(string exe, string args, int timeoutMs, out string text)
		{
			return Run(exe, args, timeoutMs, out text, null);
		}

		public static int Run(string exe, string args, int timeoutMs, out string text, Action<string> onLine)
		{
			StringBuilder output = new StringBuilder();
			Process process = new Process();
			process.StartInfo.FileName = exe;
			process.StartInfo.Arguments = args;
			process.StartInfo.WorkingDirectory = Path.GetDirectoryName(exe);
			process.StartInfo.UseShellExecute = false;
			process.StartInfo.CreateNoWindow = true;
			process.StartInfo.RedirectStandardOutput = true;
			process.StartInfo.RedirectStandardError = true;
			try
			{
				process.Start();
				/* dfu-util redraws the percent bar with CR and no newline.
				   BeginOutputReadLine would hold every update until the tool exits. */
				Thread stdoutPump = new Thread(new ThreadStart(delegate { PumpLines(process.StandardOutput, output, onLine); }));
				Thread stderrPump = new Thread(new ThreadStart(delegate { PumpLines(process.StandardError, output, onLine); }));
				stdoutPump.IsBackground = true;
				stderrPump.IsBackground = true;
				stdoutPump.Start();
				stderrPump.Start();
				if (!process.WaitForExit(timeoutMs))
				{
					try { process.Kill(); } catch (InvalidOperationException) { }
					stdoutPump.Join(1000);
					stderrPump.Join(1000);
					text = output.ToString();
					return -1;
				}
				process.WaitForExit();
				stdoutPump.Join(2000);
				stderrPump.Join(2000);
				text = output.ToString();
				return process.ExitCode;
			}
			catch (Exception ex)
			{
				text = ex.Message;
				if (onLine != null) onLine(text);
				return -1;
			}
			finally
			{
				process.Dispose();
			}
		}

		private static void PumpLines(StreamReader reader, StringBuilder output, Action<string> onLine)
		{
			char[] buffer = new char[128];
			StringBuilder line = new StringBuilder();
			int readCount;
			while ((readCount = reader.Read(buffer, 0, buffer.Length)) > 0)
			{
				int index;
				for (index = 0; index < readCount; index++)
				{
					char character = buffer[index];
					if (character != '\r' && character != '\n')
					{
						line.Append(character);
						continue;
					}
					if (line.Length == 0)
						continue;
					string finished = line.ToString();
					line.Length = 0;
					lock (output)
						output.AppendLine(finished);
					if (onLine != null) onLine(finished);
				}
			}
			if (line.Length == 0)
				return;
			string tail = line.ToString();
			lock (output)
				output.AppendLine(tail);
			if (onLine != null) onLine(tail);
		}
	}
}
