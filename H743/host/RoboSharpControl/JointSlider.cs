using System;
using System.Drawing;
using System.Globalization;
using System.Windows.Forms;

namespace RoboSharpControl
{
	internal sealed class JointSlider : Panel
	{
		private readonly Label nameLabel;
		private readonly Label liveLabel;
		private readonly TrackBar bar;
		private readonly NumericUpDown box;
		private readonly Button minusButton;
		private readonly Button plusButton;
		private bool syncing;
		public float FastJogLowDeg = 0.0f; /* Shift jog stops at this. Servo uses the negative end. */
		public float FastJogHighDeg = 100000.0f; /* Shift jog stops at this or the slider top */

		public event Action ValueCommitted;
		public event Action ValueChanging;
		public event Action HomeClicked;
		public Func<float> StepSource;

		public JointSlider(string title, float minDeg, float maxDeg, float startDeg)
			: this(title, minDeg, maxDeg, startDeg, false)
		{
		}

		public JointSlider(string title, float minDeg, float maxDeg, float startDeg, bool showHome)
		{
			Height = 96;
			Padding = new Padding(8, 4, 8, 4);

			nameLabel = new Label();
			nameLabel.Text = title;
			nameLabel.AutoSize = false;
			nameLabel.Width = 178;
			nameLabel.Height = 30;
			nameLabel.Location = new Point(8, 6);
			nameLabel.Font = UiStyle.FaceBold;

			liveLabel = new Label();
			liveLabel.Text = "act --.-°";
			liveLabel.AutoSize = false;
			liveLabel.Width = 178;
			liveLabel.Height = 30;
			liveLabel.Location = new Point(8, 38);
			liveLabel.Font = UiStyle.Face;
			liveLabel.ForeColor = Color.FromArgb(0, 140, 70);

			minusButton = MakeJog("-");
			minusButton.Location = new Point(190, 28);
			minusButton.Click += delegate { JogBy(-1); };
			plusButton = MakeJog("+");
			plusButton.Location = new Point(230, 28);
			plusButton.Click += delegate { JogBy(1); };

			int barLeft = 274;
			if (showHome)
			{
				Button homeBtn = new Button();
				homeBtn.Text = "HOME";
				homeBtn.Font = UiStyle.FaceBold;
				homeBtn.BackColor = Color.LimeGreen;
				homeBtn.ForeColor = Color.Black;
				homeBtn.FlatStyle = FlatStyle.Flat;
				homeBtn.Width = 78;
				homeBtn.Height = 36;
				homeBtn.Location = new Point(274, 28);
				homeBtn.Click += delegate
				{
					if (HomeClicked != null)
						HomeClicked();
				};
				Controls.Add(homeBtn);
				barLeft = 358;
			}

			bar = new TrackBar();
			bar.Minimum = (int)(minDeg * 10.0f);
			bar.Maximum = (int)(maxDeg * 10.0f);
			bar.TickFrequency = 100;
			bar.TickStyle = TickStyle.None;
			bar.Location = new Point(barLeft, 22);
			bar.Anchor = AnchorStyles.Left | AnchorStyles.Right | AnchorStyles.Top;
			bar.Width = 160;
			bar.Height = 45;
			bar.Value = Clamp(bar, (int)(startDeg * 10.0f));
			bar.Scroll += OnBarScroll;
			bar.MouseUp += OnBarMouseUp;

			box = new BigNumericUpDown();
			box.DecimalPlaces = 1;
			box.Minimum = (decimal)minDeg;
			box.Maximum = (decimal)maxDeg;
			box.Increment = 0.5m;
			box.Width = 100;
			box.Location = new Point(520, 28);
			box.Anchor = AnchorStyles.Right | AnchorStyles.Top;
			box.Value = (decimal)startDeg;
			box.ValueChanged += OnBoxChanged;

			Controls.Add(nameLabel);
			Controls.Add(liveLabel);
			Controls.Add(minusButton);
			Controls.Add(plusButton);
			Controls.Add(bar);
			Controls.Add(box);
			Dock = DockStyle.Top;
		}

		private float StepOrDefault()
		{
			if (StepSource != null)
				return StepSource();
			return 1.0f;
		}

		public void SetLiveDeg(float deg)
		{
			liveLabel.Text = string.Format(CultureInfo.InvariantCulture, "act {0:0.0}°", deg);
		}

		/* Expand, clamp the thumb, then shrink. ValueCommitted must not fire. */
		public void SetRange(float minDeg, float maxDeg)
		{
			int barMin;
			int barMax;
			decimal boxMin;
			decimal boxMax;
			decimal shown;
			if (maxDeg <= minDeg)
				maxDeg = minDeg + 0.1f;
			barMin = (int)Math.Round(minDeg * 10.0);
			barMax = (int)Math.Round(maxDeg * 10.0);
			if (barMax <= barMin)
				barMax = barMin + 1;
			boxMin = (decimal)barMin / 10.0m;
			boxMax = (decimal)barMax / 10.0m;
			syncing = true;
			if (box.Minimum > boxMin)
				box.Minimum = boxMin;
			if (box.Maximum < boxMax)
				box.Maximum = boxMax;
			if (bar.Minimum > barMin)
				bar.Minimum = barMin;
			if (bar.Maximum < barMax)
				bar.Maximum = barMax;
			shown = box.Value;
			if (shown < boxMin)
				shown = boxMin;
			if (shown > boxMax)
				shown = boxMax;
			box.Value = shown;
			bar.Value = Clamp(bar, (int)Math.Round((double)shown * 10.0));
			box.Minimum = boxMin;
			box.Maximum = boxMax;
			bar.Minimum = barMin;
			bar.Maximum = barMax;
			bar.Value = Clamp(bar, (int)Math.Round((double)shown * 10.0));
			syncing = false;
		}

		public void SetJogTip(ToolTip tips, string text)
		{
			if ((tips == null) || (text == null))
				return;
			tips.SetToolTip(minusButton, text);
			tips.SetToolTip(plusButton, text);
		}

		/* direction is -1 or +1. Shift multiplies the step by 10 and stays inside FastJogLow/High. */
		private void JogBy(int direction)
		{
			float step;
			float next;
			float low;
			float high;
			bool fast;
			step = StepOrDefault();
			fast = (Control.ModifierKeys & Keys.Shift) == Keys.Shift;
			if (fast) step = step * 10.0f; /* Shift jog */
			next = ValueDeg + (step * direction);
			if (fast)
			{
				low = FastJogLowDeg;
				if ((float)box.Minimum > low) low = (float)box.Minimum;
				high = FastJogHighDeg;
				if (high > (float)box.Maximum) high = (float)box.Maximum;
				if (next < low) next = low; /* servo: negative half. stepper: 0 */
				if (next > high) next = high; /* positive travel end */
			}
			ValueDeg = next;
			if (ValueCommitted != null)
				ValueCommitted();
		}

		private static Button MakeJog(string text)
		{
			Button btn = new Button();
			btn.Text = text;
			btn.Font = UiStyle.FaceBold;
			btn.Width = 36;
			btn.Height = 36;
			btn.FlatStyle = FlatStyle.Flat;
			return btn;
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
			int gap = box.Left - bar.Left - 8;
			if (gap > 40)
				bar.Width = gap;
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
