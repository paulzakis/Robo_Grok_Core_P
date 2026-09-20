using System;
using System.Drawing;
using System.Windows.Forms;

namespace RoboSc01
{
	internal sealed class JointSlider : Panel
	{
		private readonly Label nameLabel;
		private readonly TrackBar bar;
		private readonly NumericUpDown box;
		private bool syncing;

		public event Action ValueCommitted;
		public event Action ValueChanging;

		public JointSlider(string title, float minDeg, float maxDeg, float startDeg)
		{
			Height = 36;
			Padding = new Padding(4, 0, 4, 0);

			nameLabel = new Label();
			nameLabel.Text = title;
			nameLabel.AutoSize = false;
			nameLabel.Width = 92;
			nameLabel.Height = 22;
			nameLabel.Location = new Point(4, 8);
			nameLabel.Font = UiStyle.FaceBold;

			bar = new TrackBar();
			bar.Minimum = (int)(minDeg * 10.0f);
			bar.Maximum = (int)(maxDeg * 10.0f);
			bar.TickFrequency = 100;
			bar.TickStyle = TickStyle.None;
			bar.Location = new Point(96, 2);
			bar.Anchor = AnchorStyles.Left | AnchorStyles.Right | AnchorStyles.Top;
			bar.Width = 150;
			bar.Height = 32;
			bar.Value = Clamp(bar, (int)(startDeg * 10.0f));
			bar.Scroll += OnBarScroll;
			bar.MouseUp += OnBarMouseUp;

			box = new BigNumericUpDown();
			box.DecimalPlaces = 1;
			box.Minimum = (decimal)minDeg;
			box.Maximum = (decimal)maxDeg;
			box.Increment = 0.5m;
			box.Width = 72;
			box.Location = new Point(250, 4);
			box.Anchor = AnchorStyles.Right | AnchorStyles.Top;
			box.Value = (decimal)startDeg;
			box.ValueChanged += OnBoxChanged;

			Controls.Add(nameLabel);
			Controls.Add(bar);
			Controls.Add(box);
			Dock = DockStyle.Top;
		}

		public float ValueDeg
		{
			get { return (float)box.Value; }
			set
			{
				syncing = true;
				decimal v = (decimal)value;
				if (v < box.Minimum)
					v = box.Minimum;
				if (v > box.Maximum)
					v = box.Maximum;
				box.Value = v;
				bar.Value = Clamp(bar, (int)((float)v * 10.0f));
				syncing = false;
			}
		}

		protected override void OnResize(EventArgs e)
		{
			base.OnResize(e);
			if ((box == null) || (bar == null))
				return;
			box.Left = Width - box.Width - 12;
			bar.Width = box.Left - bar.Left - 8;
		}

		private void OnBarScroll(object sender, EventArgs e)
		{
			if (syncing)
				return;
			syncing = true;
			box.Value = (decimal)(bar.Value / 10.0f);
			syncing = false;
			if (ValueChanging != null)
				ValueChanging();
		}

		private void OnBarMouseUp(object sender, MouseEventArgs e)
		{
			if (ValueCommitted != null)
				ValueCommitted();
		}

		private void OnBoxChanged(object sender, EventArgs e)
		{
			if (syncing)
				return;
			syncing = true;
			bar.Value = Clamp(bar, (int)((float)box.Value * 10.0f));
			syncing = false;
			if (ValueCommitted != null)
				ValueCommitted();
		}

		private static int Clamp(TrackBar barRef, int value)
		{
			if (value < barRef.Minimum)
				return barRef.Minimum;
			if (value > barRef.Maximum)
				return barRef.Maximum;
			return value;
		}
	}
}
