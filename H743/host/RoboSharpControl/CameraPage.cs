using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using AForge.Controls;
using AForge.Video.DirectShow;

namespace RoboSharpControl
{
	/* DirectShow live view, the same capture stack as SSD CameraControl. */
	internal sealed class CameraPage : UserControl
	{
		private readonly VideoSourcePlayer player = new VideoSourcePlayer();
		private readonly ComboBox cameraBox = new ComboBox();
		private readonly List<string> monikers = new List<string>();
		private readonly ListBox resultList = new ListBox();
		private readonly Label statusLabel = new Label();
		private readonly Button sweepButton = new Button();
		private readonly string folder = Path.Combine(Path.GetTempPath(), "RoboSharpAngle");
		private readonly object logGate = new object();
		private bool sweeping;
		private bool sweepCancel;

		public Action<string> SendLine;
		public Func<bool> RobotIsOpen;
		public Func<bool> RobotIsBusy;

		public CameraPage()
		{
			Dock = DockStyle.Fill;
			BackColor = Color.FromArgb(18, 22, 28);
			BuildUi();
			EnumerateCameras();
		}

		public void StartVideo()
		{
			VideoCaptureDevice device;
			if ((monikers.Count == 0) || (cameraBox.SelectedIndex < 0) || (cameraBox.SelectedIndex >= monikers.Count))
			{
				SetStatus("No camera");
				return;
			}
			StopPlayer(true); /* restart must not cancel a sweep that just called Start */
			device = new VideoCaptureDevice(monikers[cameraBox.SelectedIndex]);
			player.VideoSource = device;
			player.Start();
			SetStatus("Camera on");
		}

		public void StopVideo()
		{
			sweepCancel = true;
			StopPlayer(true);
		}

		private void StopPlayer(bool keepSourceClear)
		{
			if (player.VideoSource == null)
				return;
			try
			{
				player.SignalToStop();
				player.WaitForStop();
			}
			catch (Exception)
			{
				/* camera already stopped */
			}
			if (keepSourceClear)
				player.VideoSource = null;
		}

		public Task RunSweepAsync()
		{
			if (sweeping)
				return Task.FromResult(0);
			sweeping = true;
			sweepCancel = false;
			EnableSweep(false);
			/* Picture grab and the Grok call stay off the UI thread.
			   The pump timer and the Stop button need that thread. */
			return Task.Run(new Action(RunSweepWork));
		}

		private void RunSweepWork()
		{
			List<double> commanded = new List<double>();
			List<double> seen = new List<double>();
			try
			{
				Directory.CreateDirectory(folder);
				lock (logGate)
					File.WriteAllText(Path.Combine(folder, "sweep.txt"),
						"START ruler zero, tip right, positive counterclockwise" + Environment.NewLine);
				ClearNotes();
				if (!EnsureCamera())
				{
					Note("NO-FRAME camera has no picture");
					Note("FAIL samples=0");
					return;
				}
				if ((RobotIsOpen == null) || !RobotIsOpen())
				{
					Note("NO-ROBOT connect Robot743 before the sweep");
					Note("FAIL samples=0");
					return;
				}
				SendMotion("M212 C1");
				SendMotion("G90");
				SendMotion("M211 S0");
				if (!WaitIdle(2000))
				{
					Note("BUSY servo mode was not accepted");
					Note("FAIL samples=0");
					return;
				}
				int angle;
				for (angle = -135; angle <= 135; angle += 10)
				{
					string sent;
					string path;
					Bitmap frame;
					AngleRead read;
					double delta;
					if (sweepCancel)
						break;
					sent = string.Format(CultureInfo.InvariantCulture, "G0 C{0}.0 F60", angle);
					SendMotion(sent);
					if (!WaitIdle(2000))
					{
						Note(angle.ToString(CultureInfo.InvariantCulture) + " BUSY");
						continue;
					}
					Thread.Sleep(800); /* arm and camera settle after the G0 */
					frame = GrabFrame();
					path = Path.Combine(folder, "c_" + angle.ToString(CultureInfo.InvariantCulture) + ".jpg");
					if (frame == null)
					{
						Note(angle.ToString(CultureInfo.InvariantCulture) + " NO-FRAME");
						continue;
					}
					try
					{
						AngleVision.SaveJpeg(frame, path);
					}
					finally
					{
						frame.Dispose();
					}
					SetStatus("Grok reading " + angle.ToString(CultureInfo.InvariantCulture));
					read = AngleVision.Ask(path);
					if (!read.HasAngle)
					{
						Note(string.Format(CultureInfo.InvariantCulture,
							"cmd {0}  seen --  {1}  {2}", angle, read.Error, path));
						continue;
					}
					commanded.Add(angle);
					seen.Add(read.Degrees);
					delta = (seen.Count < 2) ? 0.0 : read.Degrees - seen[seen.Count - 2];
					Note(string.Format(CultureInfo.InvariantCulture,
						"cmd {0}  seen {1:0.0}  delta {2:0.0}  {3}",
						angle, read.Degrees, delta, path));
				}
				if (sweepCancel)
					Note("FAIL stopped");
				else
					Finish(commanded, seen);
			}
			catch (Exception exception)
			{
				Note("FAIL " + exception.Message);
			}
			finally
			{
				sweeping = false;
				EnableSweep(true);
				SetStatus(sweepCancel ? "Sweep stopped" : "Sweep done");
			}
		}

		protected override void Dispose(bool disposing)
		{
			if (disposing)
				StopVideo();
			base.Dispose(disposing);
		}

		private void BuildUi()
		{
			Panel bar = new Panel();
			Button startButton = new Button();
			Button stopButton = new Button();
			bar.Dock = DockStyle.Top;
			bar.Height = 72;
			bar.BackColor = Color.FromArgb(28, 48, 66);
			cameraBox.DropDownStyle = ComboBoxStyle.DropDownList;
			cameraBox.Font = UiStyle.Face;
			cameraBox.Location = new Point(12, 16);
			cameraBox.Size = new Size(520, 40);
			startButton.Text = "Start";
			startButton.Font = UiStyle.FaceBold;
			startButton.Location = new Point(544, 12);
			startButton.Size = new Size(120, 48);
			startButton.Click += delegate { StartVideo(); };
			stopButton.Text = "Stop";
			stopButton.Font = UiStyle.FaceBold;
			stopButton.Location = new Point(672, 12);
			stopButton.Size = new Size(120, 48);
			stopButton.Click += delegate { StopVideo(); SetStatus("Camera off"); };
			sweepButton.Text = "Sweep J6";
			sweepButton.Font = UiStyle.FaceBold;
			sweepButton.Location = new Point(804, 12);
			sweepButton.Size = new Size(180, 48);
			sweepButton.Click += OnSweepClick;
			statusLabel.Font = UiStyle.Face;
			statusLabel.ForeColor = Color.White;
			statusLabel.AutoSize = false;
			statusLabel.Location = new Point(1000, 16);
			statusLabel.Size = new Size(520, 40);
			statusLabel.Text = "Camera";
			bar.Controls.Add(cameraBox);
			bar.Controls.Add(startButton);
			bar.Controls.Add(stopButton);
			bar.Controls.Add(sweepButton);
			bar.Controls.Add(statusLabel);
			resultList.Dock = DockStyle.Bottom;
			resultList.Height = 220;
			resultList.Font = UiStyle.Mono;
			resultList.BackColor = Color.FromArgb(12, 16, 20);
			resultList.ForeColor = Color.FromArgb(220, 230, 220);
			player.Dock = DockStyle.Fill;
			player.BackColor = Color.Black;
			Controls.Add(player);
			Controls.Add(resultList);
			Controls.Add(bar);
		}

		private void EnumerateCameras()
		{
			FilterInfoCollection devices;
			int index;
			monikers.Clear();
			cameraBox.Items.Clear();
			try
			{
				devices = new FilterInfoCollection(FilterCategory.VideoInputDevice);
				for (index = 0; index < devices.Count; index++)
				{
					monikers.Add(devices[index].MonikerString);
					cameraBox.Items.Add((index + 1).ToString(CultureInfo.InvariantCulture)
						+ " : " + devices[index].Name);
				}
			}
			catch (Exception)
			{
				/* no DirectShow devices */
			}
			if (cameraBox.Items.Count == 0)
			{
				cameraBox.Items.Add("No camera");
				cameraBox.SelectedIndex = 0;
				return;
			}
			cameraBox.SelectedIndex = 0;
		}

		private async void OnSweepClick(object sender, EventArgs e)
		{
			try
			{
				await RunSweepAsync();
			}
			catch (Exception exception)
			{
				Note("FAIL " + exception.Message);
			}
		}

		private void SendMotion(string line)
		{
			if (SendLine != null)
				SendLine(line);
		}

		private bool WaitIdle(int timeoutMs)
		{
			int waited = 0;
			while ((RobotIsBusy != null) && RobotIsBusy())
			{
				if (sweepCancel || (waited >= timeoutMs))
					return false;
				Thread.Sleep(50);
				waited += 50;
			}
			return true;
		}

		private bool EnsureCamera()
		{
			int attempt;
			try
			{
				Action startIfNeeded = delegate
				{
					bool running = (player.VideoSource != null) && player.IsRunning;
					if (!running)
						StartVideo(); /* already stopped, or never started */
				};
				if (player.InvokeRequired)
					player.Invoke(startIfNeeded);
				else
					startIfNeeded();
			}
			catch (Exception)
			{
				return false;
			}
			for (attempt = 0; attempt < 30; attempt++)
			{
				Bitmap frame = GrabFrame();
				if (frame != null)
				{
					frame.Dispose();
					return true;
				}
				Thread.Sleep(100);
			}
			return false;
		}

		private Bitmap GrabFrame()
		{
			try
			{
				return player.GetCurrentVideoFrame();
			}
			catch (Exception)
			{
				return null; /* camera stopped */
			}
		}

		private void Finish(List<double> commanded, List<double> seen)
		{
			int count = seen.Count;
			int sample;
			double travel;
			double meanCommand;
			double meanSeen;
			double variance;
			double covariance;
			double slope;
			double worstBack;
			string verdict;
			if (count < 28)
			{
				Note(string.Format(CultureInfo.InvariantCulture, "FAIL samples={0} need 28", count));
				return;
			}
			travel = seen[count - 1] - seen[0];
			meanCommand = 0.0;
			meanSeen = 0.0;
			for (sample = 0; sample < count; sample++)
			{
				meanCommand += commanded[sample];
				meanSeen += seen[sample];
			}
			meanCommand /= count;
			meanSeen /= count;
			variance = 0.0;
			covariance = 0.0;
			for (sample = 0; sample < count; sample++)
			{
				double commandDelta = commanded[sample] - meanCommand;
				variance += commandDelta * commandDelta;
				covariance += commandDelta * (seen[sample] - meanSeen);
			}
			slope = (variance > 0.0) ? (covariance / variance) : 0.0;
			worstBack = 0.0;
			for (sample = 1; sample < count; sample++)
			{
				double back = seen[sample - 1] - seen[sample];
				if (back > worstBack)
					worstBack = back;
			}
			if ((travel >= 150.0) && (slope >= 0.50) && (slope <= 1.20) && (worstBack <= 25.0))
				verdict = "PASS";
			else
				verdict = "FAIL";
			Note(string.Format(CultureInfo.InvariantCulture,
				"{0} samples={1} travel={2:0.0} slope={3:0.00} back={4:0.0}",
				verdict, count, travel, slope, worstBack));
		}

		private void EnableSweep(bool enabled)
		{
			if (IsDisposed)
				return;
			if (InvokeRequired)
			{
				BeginInvoke(new Action<bool>(EnableSweep), enabled);
				return;
			}
			sweepButton.Enabled = enabled;
		}

		private void ClearNotes()
		{
			if (IsDisposed)
				return;
			if (InvokeRequired)
			{
				BeginInvoke(new Action(ClearNotes));
				return;
			}
			resultList.Items.Clear();
		}

		private void Note(string line)
		{
			lock (logGate)
			{
				try
				{
					Directory.CreateDirectory(folder);
					File.AppendAllText(Path.Combine(folder, "sweep.txt"), line + Environment.NewLine);
				}
				catch (Exception)
				{
					/* log is best effort */
				}
			}
			if (IsDisposed)
				return;
			if (InvokeRequired)
			{
				BeginInvoke(new Action<string>(ShowNote), line);
				return;
			}
			ShowNote(line);
		}

		private void ShowNote(string line)
		{
			if (IsDisposed)
				return;
			resultList.Items.Add(line);
			resultList.TopIndex = resultList.Items.Count - 1;
			SetStatus(line);
		}

		private void SetStatus(string text)
		{
			if (IsDisposed)
				return;
			if (InvokeRequired)
			{
				BeginInvoke(new Action<string>(SetStatus), text);
				return;
			}
			statusLabel.Text = text;
		}
	}
}
