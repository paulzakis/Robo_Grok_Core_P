using System;
using System.Drawing;
using System.IO;
using System.Windows.Forms;

namespace RoboFlashMaster
{
	internal sealed class MainForm : Form
	{
		private readonly Timer heartTimer;
		private readonly string heartPath;

		public MainForm(bool prove)
		{
			RevisionInfo.Load();
			Text = RevisionInfo.Caption;
			BackColor = Color.Black;
			ForeColor = Color.White;
			Font = new Font("Segoe UI", 12f);
			StartPosition = FormStartPosition.CenterScreen;
			ClientSize = new Size(1180, 940);
			MinimumSize = new Size(980, 720);

			RoboFlashMasterControl control = new RoboFlashMasterControl();
			control.Dock = DockStyle.Fill;
			Controls.Add(control);

			heartPath = Path.Combine(Path.GetTempPath(), "RoboFlashMaster.heartbeat");
			heartTimer = new Timer();
			heartTimer.Interval = 1000;
			heartTimer.Tick += delegate { WriteHeart(); };
			Load += delegate
			{
				heartTimer.Start();
				WriteHeart();
				control.Start(prove);
			};
			FormClosed += delegate
			{
				heartTimer.Stop();
				try { File.Delete(heartPath); } catch (IOException) { }
			};
		}

		private void WriteHeart()
		{
			try
			{
				File.WriteAllText(heartPath, DateTime.UtcNow.ToString("o"));
			}
			catch (IOException) { }
		}
	}
}
