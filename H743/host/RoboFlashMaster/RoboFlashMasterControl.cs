using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Text.RegularExpressions;
using System.Windows.Forms;

namespace RoboFlashMaster
{
	internal sealed class RoboFlashMasterControl : UserControl
	{
		private readonly CpuLane h743Lane;
		private readonly CpuLane f407Lane;
		private readonly RichTextBox logBox;
		private readonly Timer scanTimer;
		private readonly string settingsPath;
		private bool scanBusy;
		private bool workBusy;
		private ProveStep proveStep = ProveStep.Off;
		private DateTime proveDeadline;
		private bool proveSent407;
		private bool proveSent743;
		private bool proveFlashed407;
		private bool proveFlashed743;
		private bool provePinged407;
		private bool provePinged743;
		private bool proveCanStarted;
		private int proveRxFirst = -1;
		private int proveRxLast = -1;
		private int provePcLines;
		private readonly string provePath;

		public RoboFlashMasterControl()
		{
			DoubleBuffered = true;
			BackColor = Color.Black;
			Font = new Font("Segoe UI", 14f);
			settingsPath = Path.Combine(
				Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData),
				"RoboFlashMaster", "paths.txt");
			provePath = Path.Combine(Path.GetTempPath(), "RoboFlashMaster.prove.txt");

			h743Lane = new CpuLane(BoardKind.H743, "H743 Control");
			f407Lane = new CpuLane(BoardKind.F407, "F407 Monitor");
			h743Lane.AttachClicked += delegate { Attach(h743Lane); };
			f407Lane.AttachClicked += delegate { Attach(f407Lane); };
			h743Lane.FlashClicked += delegate { Flash(h743Lane); };
			f407Lane.FlashClicked += delegate { Flash(f407Lane); };
			h743Lane.Dock = DockStyle.Fill;
			f407Lane.Dock = DockStyle.Fill;

			TableLayoutPanel lanes = new TableLayoutPanel();
			lanes.Dock = DockStyle.Fill;
			lanes.BackColor = Color.Black;
			lanes.ColumnCount = 1;
			lanes.RowCount = 2;
			lanes.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100f));
			lanes.RowStyles.Add(new RowStyle(SizeType.Percent, 50f));
			lanes.RowStyles.Add(new RowStyle(SizeType.Percent, 50f));
			lanes.Controls.Add(h743Lane, 0, 0);
			lanes.Controls.Add(f407Lane, 0, 1);

			logBox = new RichTextBox();
			logBox.Dock = DockStyle.Fill;
			logBox.BackColor = Color.FromArgb(16, 16, 16);
			logBox.ForeColor = Color.FromArgb(220, 230, 220);
			logBox.Font = new Font("Consolas", 16f);
			logBox.ReadOnly = true;
			logBox.BorderStyle = BorderStyle.None;

			GroupBox logGroup = new GroupBox();
			logGroup.Text = "Log";
			logGroup.ForeColor = Color.Lime;
			logGroup.Dock = DockStyle.Bottom;
			logGroup.Height = 280;
			logGroup.Controls.Add(logBox);

			Controls.Add(lanes);
			Controls.Add(logGroup);

			LoadPaths();
			PaintLane(h743Lane, false, "");
			PaintLane(f407Lane, false, "");

			scanTimer = new Timer();
			scanTimer.Interval = 1200;
			scanTimer.Tick += delegate { ScanTick(); };
		}

		public void Start(bool prove)
		{
			Log("RoboFlashMaster " + RevisionInfo.Revision);
			Log("Attach sends M997 on Robot743 / Robot407. Flash turns lime when that CPU is in DFU.");
			if (prove)
			{
				try { File.Delete(provePath); } catch (IOException) { }
				proveStep = ProveStep.WaitScan;
				proveDeadline = DateTime.UtcNow.AddSeconds(8);
				Log("Prove: attach, DFU, flash, reset, ping, then CAN.");
			}
			scanTimer.Start();
		}

		private void ScanTick()
		{
			if (workBusy || scanBusy)
			{
				AdvanceProve();
				return;
			}
			scanBusy = true;
			System.Threading.ThreadPool.QueueUserWorkItem(delegate
			{
				VcpHit h743Vcp;
				VcpHit f407Vcp;
				List<string> dfuSerials;
				string programmerLog = "";
				List<DfuHit> hits = new List<DfuHit>();
				try
				{
					DfuTools.ReadUsb(out h743Vcp, out f407Vcp, out dfuSerials);
					if (dfuSerials.Count > 0)
						hits = DfuTools.QueryProgrammer(out programmerLog);
				}
				catch (Exception ex)
				{
					h743Vcp = new VcpHit();
					f407Vcp = new VcpHit();
					programmerLog = ex.Message;
				}
				try
				{
					BeginInvoke(new Action(delegate
					{
						ApplyScan(h743Vcp, f407Vcp, hits);
						scanBusy = false;
						AdvanceProve();
					}));
				}
				catch (InvalidOperationException)
				{
					scanBusy = false;
				}
			});
		}

		private void ApplyScan(VcpHit h743Vcp, VcpHit f407Vcp, List<DfuHit> hits)
		{
			ApplyLane(h743Lane, h743Vcp, FindHit(hits, BoardKind.H743));
			ApplyLane(f407Lane, f407Vcp, FindHit(hits, BoardKind.F407));
		}

		private static DfuHit FindHit(List<DfuHit> hits, BoardKind kind)
		{
			int index;
			for (index = 0; index < hits.Count; index++)
			{
				if (hits[index].Known && hits[index].Kind == kind)
					return hits[index];
			}
			return null;
		}

		private void ApplyLane(CpuLane lane, VcpHit vcp, DfuHit hit)
		{
			lane.ComPort = (vcp == null) ? "" : vcp.ComPort;
			lane.InDfu = hit != null;
			lane.DfuSerial = (hit == null) ? "" : hit.Serial;
			lane.DfuPort = (hit == null) ? "" : hit.PortName;
			lane.DeviceId = (hit == null) ? 0 : hit.DeviceId;
			string detail = "";
			if (lane.InDfu)
				detail = "DFU " + lane.DfuSerial;
			else if (lane.ComPort.Length > 0)
				detail = lane.ComPort;
			PaintLane(lane, lane.InDfu, detail);
		}

		private void PaintLane(CpuLane lane, bool inDfu, string detail)
		{
			Color title = Color.Red;
			if (inDfu)
				title = Color.Lime;
			else if (detail.Length > 0)
				title = Color.White;
			lane.SetTitle(title, detail);
			SetFlashLook(lane.FlashButton, inDfu);
			SetAttachLook(lane.AttachButton, !inDfu && lane.ComPort.Length > 0);
		}

		/* Same colors FlashMaster uses: lime text on the dark button when DFU is present. */
		private static void SetFlashLook(Button button, bool enabled)
		{
			if (enabled)
			{
				button.BackColor = Color.FromArgb(30, 30, 30);
				button.ForeColor = Color.Lime;
				button.FlatAppearance.MouseOverBackColor = Color.FromArgb(10, 10, 10);
				button.FlatAppearance.MouseDownBackColor = Color.FromArgb(30, 30, 30);
			}
			else
			{
				button.BackColor = Color.DarkGray;
				button.ForeColor = Color.Gray;
				button.FlatAppearance.MouseOverBackColor = Color.DarkGray;
				button.FlatAppearance.MouseDownBackColor = Color.DarkGray;
			}
		}

		private static void SetAttachLook(Button button, bool enabled)
		{
			if (enabled)
			{
				button.BackColor = Color.FromArgb(30, 30, 30);
				button.ForeColor = Color.White;
				button.FlatAppearance.MouseOverBackColor = Color.FromArgb(10, 10, 10);
				button.FlatAppearance.MouseDownBackColor = Color.Black;
			}
			else
			{
				button.BackColor = Color.DarkGray;
				button.ForeColor = Color.Gray;
				button.FlatAppearance.MouseOverBackColor = Color.DarkGray;
				button.FlatAppearance.MouseDownBackColor = Color.DarkGray;
			}
		}

		private void Attach(CpuLane lane)
		{
			if (workBusy)
				return;
			if (lane.ComPort.Length == 0)
			{
				Log(lane.Title + " VCP is not present");
				return;
			}
			workBusy = true;
			string comPort = lane.ComPort;
			string title = lane.Title;
			lane.SetStep("Connecting", 0);
			Log(title + " Attach M997 on " + comPort);
			System.Threading.ThreadPool.QueueUserWorkItem(delegate
			{
				string reply = "";
				string error = "";
				try
				{
					DfuTools.SendM997(comPort, out reply);
				}
				catch (Exception ex)
				{
					error = ex.Message;
				}
				BeginInvoke(new Action(delegate
				{
					if (error.Length > 0)
					{
						lane.SetStep("Failed", 0);
						Log(title + " Attach failed: " + error);
					}
					else if (reply.Length > 0)
						Log(title + " " + OneLine(reply));
					else
						Log(title + " M997 sent");
					workBusy = false;
				}));
			});
		}

		private void Flash(CpuLane lane)
		{
			if (workBusy)
				return;
			if (!lane.InDfu)
			{
				Log(lane.Title + " is not in DFU. Flash stays gray until the bootloader is up.");
				return;
			}
			string imagePath = lane.FilePath.Text.Trim();
			if (!File.Exists(imagePath))
			{
				Log(lane.Title + " firmware file was not found");
				MessageBox.Show(this, "Choose a .dfu or .bin file.", lane.Title);
				return;
			}
			int deviceId = lane.DeviceId;
			int expected = (lane.Kind == BoardKind.H743) ? DfuTools.H743DeviceId : DfuTools.F407DeviceId;
			if (deviceId != 0 && deviceId != expected)
			{
				Log(lane.Title + " device id 0x" + deviceId.ToString("X4") + " does not match this lane");
				return;
			}
			workBusy = true;
			string serial = lane.DfuSerial;
			string portName = lane.DfuPort;
			string title = lane.Title;
			lane.SetStep("Connecting", 0);
			Log(title + " flash " + imagePath);
			System.Threading.ThreadPool.QueueUserWorkItem(delegate
			{
				bool ok = ProgramImage(lane, title, imagePath, serial, portName);
				BeginInvoke(new Action(delegate
				{
					lane.LastFlashOk = ok;
					if (ok) lane.SetStep("Verifying", 100);
					else lane.SetStep("Failed", -1);
					workBusy = false;
					SavePaths();
					Log(title + (ok ? " flash verified" : " flash failed"));
				}));
			});
		}

		private bool ProgramImage(CpuLane lane, string title, string imagePath, string serial, string portName)
		{
			string binPath = imagePath;
			string tempBin = "";
			if (imagePath.EndsWith(".dfu", StringComparison.OrdinalIgnoreCase))
			{
				string parseError;
				tempBin = Path.Combine(Path.GetTempPath(), "RoboFlashMaster-" + title.Replace(' ', '_') + ".bin");
				if (!DfuTools.ExtractBin(imagePath, tempBin, out parseError))
				{
					PostLog(title + " DFU parse: " + parseError);
					return false;
				}
				binPath = tempBin;
				PostLog(title + " extracted DFU payload " + new FileInfo(binPath).Length.ToString() + " bytes");
			}
			string dfuLog;
			Action<string> onLine = delegate (string line) { OnToolLine(lane, line); };
			int dfuCode = DfuTools.FlashWithDfuUtil(binPath, serial, out dfuLog, onLine);
			if (dfuLog.IndexOf("File downloaded successfully", StringComparison.OrdinalIgnoreCase) >= 0)
				return true;
			PostLog(title + " dfu-util did not finish (code " + dfuCode.ToString() + "). Trying STM32_Programmer_CLI.");
			string cubeLog;
			int cubeCode = DfuTools.FlashWithProgrammer(binPath, portName, serial, out cubeLog, onLine);
			return cubeCode == 0
				&& cubeLog.IndexOf("Download verified successfully", StringComparison.OrdinalIgnoreCase) >= 0;
		}

		private void OnToolLine(CpuLane lane, string text)
		{
			if (string.IsNullOrEmpty(text))
				return;
			int percent;
			string step = StepFor(text, out percent);
			if (step.Length > 0)
			{
				try
				{
					Invoke(new Action(delegate { lane.SetStep(step, percent); })); /* paint before the next percent line */
				}
				catch (InvalidOperationException) { }
				return;
			}
			PostLog(text);
		}

		private static string StepFor(string text, out int percent)
		{
			percent = -1;
			string trimmed = text.Trim();
			if (trimmed.StartsWith("Opening DFU", StringComparison.OrdinalIgnoreCase)
				|| trimmed.StartsWith("Connecting", StringComparison.OrdinalIgnoreCase))
			{
				percent = 0;
				return "Connecting";
			}
			if (trimmed.StartsWith("Downloading", StringComparison.OrdinalIgnoreCase))
				return ""; /* header before erase; the Erase lines are the next step */
			if (trimmed.StartsWith("Erase", StringComparison.OrdinalIgnoreCase))
			{
				if (!TryParsePercent(trimmed, out percent)) percent = 100;
				return "Erasing";
			}
			if (trimmed.StartsWith("Download done", StringComparison.OrdinalIgnoreCase)
				|| trimmed.IndexOf("verified", StringComparison.OrdinalIgnoreCase) >= 0
				|| trimmed.IndexOf("File downloaded successfully", StringComparison.OrdinalIgnoreCase) >= 0)
			{
				percent = 100;
				return "Verifying";
			}
			if (trimmed.StartsWith("Download", StringComparison.OrdinalIgnoreCase))
			{
				if (!TryParsePercent(trimmed, out percent)) percent = -1;
				return "Flashing";
			}
			return "";
		}

		private static bool TryParsePercent(string text, out int percent)
		{
			percent = 0;
			int mark = text.LastIndexOf('%');
			if (mark <= 0)
				return false;
			bool progress = text.StartsWith("Download", StringComparison.OrdinalIgnoreCase)
				|| text.StartsWith("Erase", StringComparison.OrdinalIgnoreCase)
				|| text.Trim().EndsWith("%");
			if (!progress)
				return false;
			int start = mark - 1;
			while (start >= 0 && char.IsDigit(text[start])) start--;
			start++;
			if (start >= mark)
				return false;
			return int.TryParse(text.Substring(start, mark - start), out percent);
		}

		private void PostLog(string text)
		{
			if (string.IsNullOrEmpty(text))
				return;
			try
			{
				BeginInvoke(new Action(delegate { Log(text); }));
			}
			catch (InvalidOperationException) { }
		}

		private void AdvanceProve()
		{
			if (proveStep == ProveStep.Off || proveStep == ProveStep.Done)
				return;
			if (workBusy)
				return;
			switch (proveStep)
			{
				case ProveStep.WaitScan:
					if (f407Lane.ComPort.Length > 0 || h743Lane.ComPort.Length > 0 || DateTime.UtcNow > proveDeadline)
					{
						proveStep = ProveStep.Attach407;
						proveDeadline = DateTime.UtcNow.AddSeconds(15);
					}
					break;
				case ProveStep.Attach407:
					if (f407Lane.InDfu)
						proveStep = ProveStep.Flash407;
					else if (!proveSent407 && f407Lane.ComPort.Length > 0)
					{
						proveSent407 = true;
						proveDeadline = DateTime.UtcNow.AddSeconds(15);
						Attach(f407Lane);
					}
					else if (DateTime.UtcNow > proveDeadline)
						FailProve("F407 did not enter DFU after M997");
					break;
				case ProveStep.Flash407:
					if (f407Lane.InDfu && !proveFlashed407)
					{
						proveFlashed407 = true;
						NoteLime(f407Lane);
						proveDeadline = DateTime.UtcNow.AddSeconds(90);
						Flash(f407Lane);
					}
					else if (f407Lane.ComPort.Length > 0 && f407Lane.LastFlashOk)
						proveStep = ProveStep.Ping407;
					else if (DateTime.UtcNow > proveDeadline)
						FailProve("F407 flash did not return the VCP");
					break;
				case ProveStep.Ping407:
					if (!provePinged407)
					{
						provePinged407 = true;
						PingLane(f407Lane, "F407", ProveStep.Attach743);
					}
					break;
				case ProveStep.Attach743:
					if (h743Lane.InDfu)
						proveStep = ProveStep.Flash743;
					else if (!proveSent743 && h743Lane.ComPort.Length > 0)
					{
						proveSent743 = true;
						proveDeadline = DateTime.UtcNow.AddSeconds(15);
						Attach(h743Lane);
					}
					else if (DateTime.UtcNow > proveDeadline)
						FailProve("H743 did not enter DFU after M997");
					break;
				case ProveStep.Flash743:
					if (h743Lane.InDfu && !proveFlashed743)
					{
						proveFlashed743 = true;
						NoteLime(h743Lane);
						proveDeadline = DateTime.UtcNow.AddSeconds(90);
						Flash(h743Lane);
					}
					else if (h743Lane.ComPort.Length > 0 && h743Lane.LastFlashOk)
						proveStep = ProveStep.Ping743;
					else if (DateTime.UtcNow > proveDeadline)
						FailProve("H743 flash did not return the VCP");
					break;
				case ProveStep.Ping743:
					if (!provePinged743)
					{
						provePinged743 = true;
						PingLane(h743Lane, "H743", ProveStep.ReadCan);
					}
					break;
				case ProveStep.ReadCan:
					if (!proveCanStarted)
					{
						proveCanStarted = true;
						ReadCan();
					}
					break;
			}
		}

		private void NoteLime(CpuLane lane)
		{
			int deviceId = lane.DeviceId;
			Log(lane.Title + " flash button is lime (DFU " + lane.DfuSerial + " id 0x" + deviceId.ToString("X4") + ")");
		}

		private void PingLane(CpuLane lane, string label, ProveStep nextStep)
		{
			workBusy = true;
			string comPort = lane.ComPort;
			System.Threading.ThreadPool.QueueUserWorkItem(delegate
			{
				string reply = "";
				string error = "";
				try { DfuTools.Ping(comPort, out reply); }
				catch (Exception ex) { error = ex.Message; }
				BeginInvoke(new Action(delegate
				{
					if (error.Length > 0)
						FailProve(label + " ping failed: " + error);
					else
					{
						string line = RevisionLine(reply);
						Log(label + " ping " + line);
						if (line.IndexOf("RGC_", StringComparison.Ordinal) < 0)
							FailProve(label + " ping had no revision");
						else
						{
							AppendProve(label + " " + line);
							proveStep = nextStep;
							proveDeadline = DateTime.UtcNow.AddSeconds(15);
						}
					}
					workBusy = false;
				}));
			});
		}

		private void ReadCan()
		{
			if (h743Lane.ComPort.Length == 0)
			{
				FailProve("H743 VCP missing for CAN read");
				return;
			}
			workBusy = true;
			string h743Port = h743Lane.ComPort;
			string f407Port = f407Lane.ComPort;
			System.Threading.ThreadPool.QueueUserWorkItem(delegate
			{
				string h743Text = "";
				string f407Text = "";
				string error = "";
				try
				{
					DfuTools.ReadCanSample(h743Port, 3000, out h743Text);
					if (f407Port.Length > 0)
						DfuTools.ReadCanSample(f407Port, 1500, out f407Text);
				}
				catch (Exception ex)
				{
					error = ex.Message;
				}
				BeginInvoke(new Action(delegate
				{
					workBusy = false;
					if (error.Length > 0)
					{
						FailProve("CAN read failed: " + error);
						return;
					}
					ScoreCan(h743Text, f407Text);
				}));
			});
		}

		private void ScoreCan(string h743Text, string f407Text)
		{
			string[] lines = h743Text.Split(new char[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
			int lineIndex;
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
			{
				string line = lines[lineIndex];
				if (line.IndexOf(">PC:", StringComparison.Ordinal) < 0)
					continue;
				provePcLines++;
				Match rx = Regex.Match(line, "rx=(\\d+)");
				if (!rx.Success)
					continue;
				int value = int.Parse(rx.Groups[1].Value);
				if (proveRxFirst < 0)
					proveRxFirst = value;
				proveRxLast = value;
			}
			bool f407Tx = f407Text.IndexOf(">407:", StringComparison.Ordinal) >= 0;
			Log("CAN H743 >PC: lines=" + provePcLines.ToString()
				+ " rx " + proveRxFirst.ToString() + " -> " + proveRxLast.ToString()
				+ "  F407 TX " + (f407Tx ? "yes" : "no"));
			if (provePcLines > 0)
				Log(LastPc(h743Text));
			bool rxMoved = proveRxFirst >= 0 && proveRxLast > proveRxFirst;
			if (rxMoved && f407Tx)
			{
				AppendProve("CAN rx " + proveRxFirst.ToString() + " -> " + proveRxLast.ToString() + " and F407 TX");
				PassProve();
			}
			else
				FailProve("CAN did not show H743 rx rising and F407 TX");
		}

		private static string LastPc(string text)
		{
			string[] lines = text.Split(new char[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
			int lineIndex;
			for (lineIndex = lines.Length - 1; lineIndex >= 0; lineIndex--)
			{
				if (lines[lineIndex].IndexOf(">PC:", StringComparison.Ordinal) >= 0)
					return lines[lineIndex].Trim();
			}
			return "";
		}

		private static string RevisionLine(string reply)
		{
			string[] lines = reply.Split(new char[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
			int lineIndex;
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
			{
				if (lines[lineIndex].IndexOf(">Hy:", StringComparison.Ordinal) >= 0)
					return lines[lineIndex].Trim();
			}
			if (lines.Length == 0)
				return "(no reply)";
			return lines[0].Trim();
		}

		private void PassProve()
		{
			proveStep = ProveStep.Done;
			Log("PROVE PASS");
			AppendProve("PROVE PASS");
		}

		private void FailProve(string reason)
		{
			if (proveStep == ProveStep.Done)
				return;
			proveStep = ProveStep.Done;
			Log("PROVE FAIL " + reason);
			AppendProve("PROVE FAIL " + reason);
		}

		private void AppendProve(string line)
		{
			try
			{
				File.AppendAllText(provePath, line + Environment.NewLine);
			}
			catch (IOException) { }
		}

		private void Log(string text)
		{
			if (string.IsNullOrEmpty(text))
				return;
			string[] lines = text.Split(new char[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
			int lineIndex;
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
			{
				logBox.AppendText(lines[lineIndex] + Environment.NewLine);
				try
				{
					File.AppendAllText(Path.Combine(Path.GetTempPath(), "RoboFlashMaster.log"),
						lines[lineIndex] + Environment.NewLine);
				}
				catch (IOException) { }
			}
			logBox.SelectionStart = logBox.TextLength;
			logBox.ScrollToCaret();
		}

		private static string OneLine(string text)
		{
			string flat = text.Replace("\r", " ").Replace("\n", " ").Trim();
			if (flat.Length > 180)
				return flat.Substring(0, 180);
			return flat;
		}

		private void LoadPaths()
		{
			h743Lane.FilePath.Text = DfuTools.DefaultImage(BoardKind.H743);
			f407Lane.FilePath.Text = DfuTools.DefaultImage(BoardKind.F407);
			if (!File.Exists(settingsPath))
				return;
			string[] lines = File.ReadAllLines(settingsPath);
			if (lines.Length > 0 && File.Exists(lines[0]))
				h743Lane.FilePath.Text = lines[0];
			if (lines.Length > 1 && File.Exists(lines[1]))
				f407Lane.FilePath.Text = lines[1];
		}

		private void SavePaths()
		{
			try
			{
				Directory.CreateDirectory(Path.GetDirectoryName(settingsPath));
				File.WriteAllLines(settingsPath, new string[]
				{
					h743Lane.FilePath.Text,
					f407Lane.FilePath.Text
				});
			}
			catch (IOException) { }
		}

		private enum ProveStep
		{
			Off,
			WaitScan,
			Attach407,
			Flash407,
			Ping407,
			Attach743,
			Flash743,
			Ping743,
			ReadCan,
			Done
		}
	}

	internal sealed class CpuLane : GroupBox
	{
		public readonly BoardKind Kind;
		public readonly string Title;
		public readonly Button AttachButton;
		public readonly Button FlashButton;
		public readonly ProgressBar FlashProgress;
		public readonly Label StepLabel;
		public readonly TextBox FilePath;
		public string ComPort = "";
		public bool InDfu;
		public string DfuSerial = "";
		public string DfuPort = "";
		public int DeviceId;
		public bool LastFlashOk;

		public event EventHandler AttachClicked;
		public event EventHandler FlashClicked;

		public CpuLane(BoardKind kind, string title)
		{
			Kind = kind;
			Title = title;
			Text = title;
			ForeColor = Color.Red;
			Font = new Font("Segoe UI", 16f);
			BackColor = Color.Black;

			PictureBox picture = new PictureBox();
			picture.Left = 12;
			picture.Top = 36;
			picture.Width = 150;
			picture.Height = 120;
			picture.SizeMode = PictureBoxSizeMode.Zoom;
			picture.BackColor = Color.Black;
			string imagePath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "images", "fk407_stm32.JPG");
			if (File.Exists(imagePath))
				picture.Image = Image.FromFile(imagePath);

			AttachButton = MakeButton("Attach", 174, 36);
			FlashButton = MakeButton("Flash", 336, 36);
			AttachButton.Click += delegate { if (AttachClicked != null) AttachClicked(this, EventArgs.Empty); };
			FlashButton.Click += delegate { if (FlashClicked != null) FlashClicked(this, EventArgs.Empty); };

			StepLabel = new Label();
			StepLabel.Left = 540;
			StepLabel.Top = 74;
			StepLabel.Width = 300;
			StepLabel.Height = 44;
			StepLabel.Font = new Font("Segoe UI", 20f, FontStyle.Bold);
			StepLabel.ForeColor = Color.Lime;
			StepLabel.BackColor = Color.Black;
			StepLabel.Text = "";
			StepLabel.AutoEllipsis = true;
			StepLabel.Anchor = AnchorStyles.Left | AnchorStyles.Top | AnchorStyles.Right;

			FlashProgress = new ProgressBar();
			FlashProgress.Left = 12;
			FlashProgress.Top = 168;
			FlashProgress.Width = 200;
			FlashProgress.Height = 24;
			FlashProgress.Minimum = 0;
			FlashProgress.Maximum = 100;
			FlashProgress.Style = ProgressBarStyle.Continuous;
			FlashProgress.Anchor = AnchorStyles.Left | AnchorStyles.Top;

			FilePath = new TextBox();
			FilePath.Left = 12;
			FilePath.Top = 200;
			FilePath.Width = 200;
			FilePath.Font = new Font("Segoe UI", 13f);
			FilePath.ReadOnly = true;
			FilePath.BackColor = Color.FromArgb(24, 24, 24);
			FilePath.ForeColor = Color.White;
			FilePath.Anchor = AnchorStyles.Left | AnchorStyles.Top;
			FilePath.MouseDoubleClick += delegate { Browse(); };

			Controls.Add(picture);
			Controls.Add(AttachButton);
			Controls.Add(FlashButton);
			Controls.Add(StepLabel);
			Controls.Add(FlashProgress);
			Controls.Add(FilePath);
			Resize += delegate { LayoutBelowImage(); };
		}

		private void LayoutBelowImage()
		{
			int width = ClientSize.Width - 24;
			if (width < 120) width = 120; /* keep a visible bar before the panel is laid out */
			FlashProgress.Left = 12;
			FlashProgress.Width = width;
			FilePath.Left = 12;
			FilePath.Width = width;
			int labelLeft = FlashButton.Right + 16;
			int labelWidth = ClientSize.Width - labelLeft - 12;
			if (labelWidth < 80) labelWidth = 80;
			StepLabel.Left = labelLeft;
			StepLabel.Width = labelWidth;
		}

		public void SetStep(string step, int percent)
		{
			StepLabel.Text = step;
			StepLabel.ForeColor = (step == "Failed") ? Color.Red : Color.Lime;
			if (percent >= 0)
				SetProgress(percent);
			StepLabel.Refresh();
		}

		public void SetProgress(int percent)
		{
			if (percent < 0) percent = 0;
			if (percent > 100) percent = 100;
			/* Themed bars animate and would finish only after programming returns. */
			if (percent == FlashProgress.Maximum && percent > 0)
				FlashProgress.Value = percent - 1;
			FlashProgress.Value = percent;
			if (FlashProgress.IsHandleCreated)
				SendMessage(FlashProgress.Handle, ProgressSetPosition, (IntPtr)percent, IntPtr.Zero);
			FlashProgress.Refresh();
		}

		private const int ProgressSetPosition = 0x0402;

		[System.Runtime.InteropServices.DllImport("user32.dll")]
		private static extern IntPtr SendMessage(IntPtr window, int command, IntPtr value, IntPtr extra);

		public void SetTitle(Color color, string detail)
		{
			ForeColor = color;
			if (detail.Length == 0)
				Text = Title;
			else
				Text = Title + "  " + detail;
		}

		private void Browse()
		{
			OpenFileDialog dialog = new OpenFileDialog();
			dialog.Filter = "Firmware (*.dfu, *.bin)|*.dfu;*.bin|DFU (*.dfu)|*.dfu|Binary (*.bin)|*.bin|All files (*.*)|*.*";
			dialog.Title = Title + " firmware";
			dialog.FileName = FilePath.Text;
			if (File.Exists(FilePath.Text))
				dialog.InitialDirectory = Path.GetDirectoryName(FilePath.Text);
			if (dialog.ShowDialog(this) == DialogResult.OK)
				FilePath.Text = dialog.FileName;
		}

		private static Button MakeButton(string text, int left, int top)
		{
			Button button = new Button();
			button.Text = text;
			button.Left = left;
			button.Top = top;
			button.Width = 150;
			button.Height = 120;
			button.FlatStyle = FlatStyle.Flat;
			button.Font = new Font("Segoe UI", 16f, FontStyle.Bold);
			button.BackColor = Color.DarkGray;
			button.ForeColor = Color.Gray;
			button.FlatAppearance.BorderColor = Color.FromArgb(64, 64, 64);
			return button;
		}
	}
}
