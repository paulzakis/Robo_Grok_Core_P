using System;
using System.Drawing;
using System.Windows.Forms;

namespace RoboSharpControl
{
	/* Same toggle as Repetrel FormPrinterSettings:
	   DIR = CW/CCW two-state. Home = Low/High/None three-state. */
	internal sealed class PolarityButton : CheckBox
	{
		private readonly bool threeState;
		private readonly bool driveMode;
		private bool applying;

		public event EventHandler DriveModePicked;

		public static readonly Color ColorLow = Color.FromArgb(255, 128, 255, 255);
		public static readonly Color ColorHigh = Color.FromArgb(255, 192, 192, 255);
		public static readonly Color ColorNone = Color.Gray;
		public static readonly Color ColorCw = Color.FromArgb(192, 255, 255);
		public static readonly Color ColorStepper = Color.LimeGreen;
		public static readonly Color ColorServo = Color.LightBlue;

		public PolarityButton(bool homeSense)
			: this(homeSense, false)
		{
		}

		public static PolarityButton MakeDrive()
		{
			return new PolarityButton(false, true);
		}

		private PolarityButton(bool homeSense, bool drive)
		{
			threeState = homeSense;
			driveMode = drive;
			Appearance = Appearance.Button;
			FlatStyle = FlatStyle.Flat;
			Font = UiStyle.FaceBold;
			ForeColor = Color.Black;
			TextAlign = ContentAlignment.MiddleCenter;
			UseVisualStyleBackColor = false;
			MinimumSize = new Size(120, 40);
			MaximumSize = new Size(160, 44);
			Size = new Size(140, 42);
			if (driveMode)
			{
				FlatAppearance.CheckedBackColor = ColorServo;
				CheckedChanged += OnDriveChanged;
				SetDriveMode(0);
			}
			else if (threeState)
			{
				FlatAppearance.CheckedBackColor = Color.Yellow;
				MouseUp += OnHomeMouseUp;
				SetHomeMode(2);
			}
			else
			{
				FlatAppearance.CheckedBackColor = Color.Yellow;
				CheckedChanged += OnDirChanged;
				SetDirMode(0);
			}
		}

		public int Mode
		{
			get
			{
				if (threeState)
				{
					if (Text == "High")
						return 1;
					if (Text == "None")
						return 2;
					return 0;
				}
				return Checked ? 1 : 0;
			}
			set
			{
				if (driveMode)
					SetDriveMode(value);
				else if (threeState)
					SetHomeMode(value);
				else
					SetDirMode(value);
			}
		}

		private void OnDriveChanged(object sender, EventArgs e)
		{
			if (applying)
				return;
			if (Checked)
			{
				Text = "SERVO";
				BackColor = ColorServo;
			}
			else
			{
				Text = "Stepper";
				BackColor = ColorStepper;
			}
			if (DriveModePicked != null)
				DriveModePicked(this, EventArgs.Empty);
		}

		private void SetDriveMode(int mode)
		{
			applying = true;
			Checked = (mode != 0);
			if (Checked)
			{
				Text = "SERVO";
				BackColor = ColorServo;
			}
			else
			{
				Text = "Stepper";
				BackColor = ColorStepper;
			}
			applying = false;
		}

		private void OnDirChanged(object sender, EventArgs e)
		{
			if (applying)
				return;
			if (Checked)
				Text = "CCW";
			else
			{
				Text = "CW";
				BackColor = ColorCw;
			}
		}

		private void OnHomeMouseUp(object sender, MouseEventArgs e)
		{
			Checked = false;
			if (Text == "High")
				SetHomeMode(0);
			else if (Text == "Low")
				SetHomeMode(2);
			else
				SetHomeMode(1);
			Invalidate();
		}

		private void SetDirMode(int mode)
		{
			applying = true;
			Checked = (mode != 0);
			if (Checked)
				Text = "CCW";
			else
			{
				Text = "CW";
				BackColor = ColorCw;
			}
			applying = false;
		}

		private void SetHomeMode(int mode)
		{
			applying = true;
			Checked = false;
			if (mode == 1)
			{
				Text = "High";
				BackColor = ColorHigh;
			}
			else if (mode == 2)
			{
				Text = "None";
				BackColor = ColorNone;
			}
			else
			{
				Text = "Low";
				BackColor = ColorLow;
			}
			applying = false;
		}
	}
}
