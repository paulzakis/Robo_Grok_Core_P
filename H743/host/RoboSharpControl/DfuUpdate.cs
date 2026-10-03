using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Threading;
using System.Windows.Forms;

namespace RoboSharpControl
{
	internal enum DfuBoard
	{
		H743,
		F407
	}

	internal static class DfuUpdate
	{
		public static string BoardTitle(DfuBoard board)
		{
			if (board == DfuBoard.H743)
				return "H743 Control";
			return "F407 Monitor";
		}

		public static string DefaultBinPath(DfuBoard board)
		{
			string dfuName = (board == DfuBoard.H743) ? "RoboGrok_H743.dfu" : "RoboGrok_F407.dfu";
			string binName = (board == DfuBoard.H743) ? "H743.bin" : "F407.bin";
			string exeDir = AppDomain.CurrentDomain.BaseDirectory;
			string[] candidates = new string[]
			{
				Path.Combine(exeDir, "firmware", dfuName),
				Path.GetFullPath(Path.Combine(exeDir, "..", "..", "firmware", dfuName)),
				Path.GetFullPath(Path.Combine(exeDir, "..", "..", "..",
					"firmware", "_buildcheck", binName.Replace(".bin", ".dfu"))),
				Path.Combine(
					@"C:\Users\karl6\Documents\GitHub\Robo_Grok_Core\H743\host\RoboSharpControl\firmware",
					dfuName),
				Path.Combine(
					@"C:\Users\karl6\Documents\GitHub\Robo_Grok_Core\H743\firmware\_buildcheck",
					binName)
			};
			int index;
			for (index = 0; index < candidates.Length; index++)
			{
				if (File.Exists(candidates[index]))
					return candidates[index];
			}
			return Path.Combine(exeDir, "firmware", dfuName);
		}

		public static string FindCli()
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
			return null;
		}

		public static string EnterDfu(DfuBoard board, RobotSerial robot)
		{
			string portName = FindCdcPort(board, robot);
			if (string.IsNullOrEmpty(portName))
				return "No " + BoardTitle(board) + " COM port";
			SendM997(board, portName, robot);
			return null;
		}

		public static void Run(Form owner, DfuBoard board, string binPath, Action onFinished)
		{
			DfuLogForm logForm = new DfuLogForm(BoardTitle(board));
			logForm.Show(owner);
			Thread worker = new Thread(delegate ()
			{
				string error = RunCore(logForm, binPath);
				try
				{
					logForm.BeginInvoke(new Action(delegate
					{
						if (string.IsNullOrEmpty(error))
							logForm.MarkDone("DFU finished. Reconnect COM when the CDC name is back.");
						else
							logForm.MarkDone("DFU failed: " + error);
						if (onFinished != null)
							onFinished();
					}));
				}
				catch
				{
				}
			});
			worker.IsBackground = true;
			worker.Start();
		}

		private static string RunCore(DfuLogForm logForm, string binPath)
		{
			string cli;
			string args;
			string text;
			int attempt;
			bool seen;
			StringBuilder output;

			if (string.IsNullOrEmpty(binPath) || !File.Exists(binPath))
				return "bin file not found";
			cli = FindCli();
			if (string.IsNullOrEmpty(cli))
				return "STM32_Programmer_CLI.exe not found (install STM32CubeProgrammer)";
			logForm.Append("Image  " + binPath);
			logForm.Append("CLI    " + cli);
			logForm.Append("Waiting for STM32 DFU (0483:DF11)...");
			seen = false;
			text = "";
			for (attempt = 0; attempt < 15; attempt++)
			{
				if (attempt > 0)
					Thread.Sleep(1000);
				output = new StringBuilder();
				RunCliCapture(cli, "-l usb", output, 12000);
				text = output.ToString();
				if (LooksLikeDfu(text))
				{
					seen = true;
					logForm.Append(text.Trim());
					break;
				}
			}
			if (!seen)
			{
				if (!string.IsNullOrEmpty(text))
					logForm.Append(text.Trim());
				return "No STM32 DFU device. M997 firmware may not be on this board yet.";
			}
			if (binPath.EndsWith(".dfu", StringComparison.OrdinalIgnoreCase))
			{
				logForm.Append("Programming DFU image (address inside file, soap bank kept)");
				args = "-c port=usb1 -w \"" + binPath + "\" -v -rst";
			}
			else
			{
				logForm.Append("Programming 0x08000000 (app image only, soap bank kept)");
				args = "-c port=usb1 -w \"" + binPath + "\" 0x08000000 -v -rst";
			}
			output = new StringBuilder();
			if (!RunCliCapture(cli, args, output, 180000))
			{
				logForm.Append(output.ToString().Trim());
				return "STM32_Programmer_CLI write failed";
			}
			logForm.Append(output.ToString().Trim());
			return null;
		}

		private static bool LooksLikeDfu(string text)
		{
			if (string.IsNullOrEmpty(text))
				return false;
			if (text.IndexOf("DF11", StringComparison.OrdinalIgnoreCase) >= 0)
				return true;
			if (text.IndexOf("BOOTLOADER", StringComparison.OrdinalIgnoreCase) >= 0)
				return true;
			if (text.IndexOf("Device in DFU", StringComparison.OrdinalIgnoreCase) >= 0)
				return true;
			if (text.IndexOf("USB1", StringComparison.OrdinalIgnoreCase) >= 0)
				return true;
			return false;
		}

		private static string FindCdcPort(DfuBoard board, RobotSerial robot)
		{
			List<PortChoice> ports = PortChoice.List();
			int index;
			for (index = 0; index < ports.Count; index++)
			{
				if (board == DfuBoard.H743)
				{
					if (PortChoice.IsRobot743(ports[index]))
						return ports[index].PortName;
				}
				else if (PortChoice.IsRobot407(ports[index]))
					return ports[index].PortName;
			}
			if ((board == DfuBoard.H743) && (robot != null) && robot.IsOpen)
				return "open";
			return null;
		}

		private static void SendM997(DfuBoard board, string portName, RobotSerial robot)
		{
			if ((board == DfuBoard.H743) && (robot != null) && robot.IsOpen)
			{
				robot.SendImmediate("M997");
				Thread.Sleep(120);
				robot.Close();
				return;
			}
			using (SerialPort port = new SerialPort(portName, 115200, Parity.None, 8, StopBits.One))
			{
				port.NewLine = "\n";
				port.ReadTimeout = 200;
				port.WriteTimeout = 500;
				port.DtrEnable = true;
				port.RtsEnable = true;
				port.Open();
				port.Write("M997\n");
				Thread.Sleep(120);
				port.Close();
			}
		}

		private static bool RunCliCapture(string cli, string args, StringBuilder output, int timeoutMs)
		{
			ProcessStartInfo info = new ProcessStartInfo();
			info.FileName = cli;
			info.Arguments = args;
			info.WorkingDirectory = Path.GetDirectoryName(cli);
			info.UseShellExecute = false;
			info.RedirectStandardOutput = true;
			info.RedirectStandardError = true;
			info.CreateNoWindow = true;
			try
			{
				using (Process proc = new Process())
				{
					proc.StartInfo = info;
					proc.OutputDataReceived += delegate (object sender, DataReceivedEventArgs e)
					{
						if (e.Data != null)
							lock (output)
								output.AppendLine(e.Data);
					};
					proc.ErrorDataReceived += delegate (object sender, DataReceivedEventArgs e)
					{
						if (e.Data != null)
							lock (output)
								output.AppendLine(e.Data);
					};
					proc.Start();
					proc.BeginOutputReadLine();
					proc.BeginErrorReadLine();
					if (!proc.WaitForExit(timeoutMs))
					{
						try { proc.Kill(); } catch { }
						output.AppendLine("CLI timeout");
						return false;
					}
					return proc.ExitCode == 0;
				}
			}
			catch (Exception ex)
			{
				output.AppendLine(ex.Message);
				return false;
			}
		}
	}

	internal sealed class DfuLogForm : Form
	{
		private readonly TextBox logBox;
		private readonly Button closeButton;
		private readonly Label statusLabel;

		public DfuLogForm(string title)
		{
			Text = "DFU  " + title;
			Width = 760;
			Height = 480;
			StartPosition = FormStartPosition.CenterParent;
			Font = UiStyle.Face;
			logBox = new TextBox();
			logBox.Multiline = true;
			logBox.ReadOnly = true;
			logBox.ScrollBars = ScrollBars.Both;
			logBox.WordWrap = false;
			logBox.Dock = DockStyle.Fill;
			logBox.Font = UiStyle.Mono;
			logBox.BackColor = Color.FromArgb(16, 28, 40);
			logBox.ForeColor = Color.FromArgb(220, 230, 236);
			closeButton = new Button();
			closeButton.Text = "Close";
			closeButton.Dock = DockStyle.Right;
			closeButton.Width = 140;
			closeButton.Enabled = false;
			closeButton.Click += delegate { Close(); };
			statusLabel = new Label();
			statusLabel.Text = "Programming...";
			statusLabel.Dock = DockStyle.Fill;
			statusLabel.TextAlign = ContentAlignment.MiddleLeft;
			statusLabel.Padding = new Padding(8, 0, 0, 0);
			Panel bottom = new Panel();
			bottom.Dock = DockStyle.Bottom;
			bottom.Height = 48;
			bottom.Controls.Add(statusLabel);
			bottom.Controls.Add(closeButton);
			Controls.Add(logBox);
			Controls.Add(bottom);
		}

		public void Append(string text)
		{
			if (string.IsNullOrEmpty(text))
				return;
			if (InvokeRequired)
			{
				BeginInvoke(new Action(delegate { Append(text); }));
				return;
			}
			logBox.AppendText(text + Environment.NewLine);
		}

		public void MarkDone(string status)
		{
			statusLabel.Text = status;
			closeButton.Enabled = true;
		}
	}
}
