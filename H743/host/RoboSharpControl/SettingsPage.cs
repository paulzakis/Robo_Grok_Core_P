using System;
using System.Drawing;
using System.Globalization;
using System.Windows.Forms;

namespace RoboSharpControl
{
	internal sealed class SettingsPage : Panel
	{
		private readonly AxisConfig[] axes;
		private readonly NumericUpDown[] ppuBox;
		private readonly NumericUpDown[] velBox;
		private readonly NumericUpDown[] accBox;
		private readonly NumericUpDown[] ppsBox;
		private readonly PolarityButton[] driveBox;
		private readonly PolarityButton[] dirBox;
		private readonly PolarityButton[] home1Box;
		private readonly PolarityButton[] home2Box;
		private readonly NumericUpDown[] hoffBox;
		private readonly NumericUpDown[] travelBox;
		private readonly Button[] homeRunBtn;
		private readonly Button[] rapidHomeBtn;
		private Label pulsesHead;
		private Label homeOffHead;
		private Label rotHead;
		private bool loading; /* box reload must not send a servo map */
		private NumericUpDown kinErectBox;
		private NumericUpDown kinShoulderZBox;
		private NumericUpDown kinUpperArmBox;
		private NumericUpDown kinForearmBox;
		private NumericUpDown kinWristBox;
		private Panel axisHost;
		private Panel speedsHost;
		private Panel fileBar;
		private TextBox filePathBox;
		private Button axisTabButton;
		private Button speedsTabButton;

		public event Action ApplyClicked;
		public event Action DriveModeChanged;
		public event Action SaveToFlashClicked;
		public event Action DumpFlashClicked;
		public event Action LoadFromFileClicked;
		public event Action SaveToFileClicked;
		public event Action<char> HomeAxisClicked;
		public event Action<char> RapidHomeClicked;
		public event Action ServoMapChanged;
		public event Action<char, int> JogAxisClicked;
		public event Action GoHomeAllClicked;
		public event Action GoVerticalClicked;

		public float JogStepDeg = 1.0f;

		public string SettingsFilePath
		{
			get
			{
				if (filePathBox == null)
					return AxisConfig.FilePath();
				return filePathBox.Text;
			}
			set
			{
				if (filePathBox != null)
					filePathBox.Text = value ?? "";
			}
		}

		public SettingsPage(AxisConfig[] axisList)
		{
			axes = axisList;
			ppuBox = new NumericUpDown[axes.Length];
			velBox = new NumericUpDown[axes.Length];
			accBox = new NumericUpDown[axes.Length];
			ppsBox = new NumericUpDown[axes.Length];
			driveBox = new PolarityButton[axes.Length];
			dirBox = new PolarityButton[axes.Length];
			home1Box = new PolarityButton[axes.Length];
			home2Box = new PolarityButton[axes.Length];
			hoffBox = new NumericUpDown[axes.Length];
			travelBox = new NumericUpDown[axes.Length];
			homeRunBtn = new Button[axes.Length];
			rapidHomeBtn = new Button[axes.Length];
			Dock = DockStyle.Fill;
			BackColor = Color.FromArgb(245, 247, 250);
			Build();
			LoadFromConfig();
		}

		public void LoadFromConfig()
		{
			int axisIndex;
			loading = true;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				velBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].VelocityDegPerSec, velBox[axisIndex]);
				accBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].AccelDegPerSec2, accBox[axisIndex]);
				ppsBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].MaxPulsePerSec, ppsBox[axisIndex]);
				driveBox[axisIndex].Mode = axes[axisIndex].DriveMode;
				dirBox[axisIndex].Mode = axes[axisIndex].DirInvert;
				home1Box[axisIndex].Mode = axes[axisIndex].Home1Mode;
				home2Box[axisIndex].Mode = axes[axisIndex].Home2Mode;
				ApplyNudLimits(axisIndex);
				ShowScaleFields(axisIndex);
			}
			loading = false;
			if (kinErectBox != null)
			{
				kinErectBox.Value = ClampDec((decimal)KinConfig.Current.ErectLengthMm, kinErectBox);
				kinShoulderZBox.Value = ClampDec((decimal)KinConfig.Current.ShoulderZMm, kinShoulderZBox);
				kinUpperArmBox.Value = ClampDec((decimal)KinConfig.Current.UpperArmMm, kinUpperArmBox);
				kinForearmBox.Value = ClampDec((decimal)KinConfig.Current.ForearmMm, kinForearmBox);
				kinWristBox.Value = ClampDec((decimal)KinConfig.Current.WristMm, kinWristBox);
			}
		}

		public void StoreToConfig()
		{
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				axes[axisIndex].VelocityDegPerSec = (float)velBox[axisIndex].Value;
				axes[axisIndex].AccelDegPerSec2 = (float)accBox[axisIndex].Value;
				axes[axisIndex].MaxPulsePerSec = (float)ppsBox[axisIndex].Value;
				axes[axisIndex].DriveMode = driveBox[axisIndex].Mode;
				axes[axisIndex].DirInvert = dirBox[axisIndex].Mode;
				axes[axisIndex].Home1Mode = home1Box[axisIndex].Mode;
				axes[axisIndex].Home2Mode = home2Box[axisIndex].Mode;
				WriteScaleFields(axisIndex, driveBox[axisIndex].Mode);
			}
			if (kinErectBox != null)
			{
				KinConfig.Current.ErectLengthMm = (float)kinErectBox.Value;
				KinConfig.Current.ShoulderZMm = (float)kinShoulderZBox.Value;
				KinConfig.Current.UpperArmMm = (float)kinUpperArmBox.Value;
				KinConfig.Current.ForearmMm = (float)kinForearmBox.Value;
				KinConfig.Current.WristMm = (float)kinWristBox.Value;
				KinConfig.Save();
				ArmKinematics.ApplyLengths(
					KinConfig.Current.ErectLengthMm,
					KinConfig.Current.ShoulderZMm,
					KinConfig.Current.UpperArmMm,
					KinConfig.Current.ForearmMm,
					KinConfig.Current.WristMm);
			}
		}

		public string[] BuildMcodes()
		{
			StoreToConfig();
			AxisConfig.Save(axes);
			return new string[]
			{
				WordLine("M212", delegate(AxisConfig a) { return a.DriveMode.ToString(CultureInfo.InvariantCulture); }),
				WordLine("M94", delegate(AxisConfig a) { return a.DirInvert.ToString(CultureInfo.InvariantCulture); }),
				WordLine("M92", ScaleWord),
				WordLine("M93", delegate(AxisConfig a) { return a.Home1Mode.ToString(CultureInfo.InvariantCulture); }),
				WordLine("M98", delegate(AxisConfig a) { return a.Home2Mode.ToString(CultureInfo.InvariantCulture); }),
				WordLine("M210", MaxUnitsFromPps),
				WordLine("M205", delegate(AxisConfig a) { return ScaledMax(a, 0.5f); }),
				WordLine("M223", delegate(AxisConfig a) { return ScaledMax(a, 0.1f); }),
				WordLine("M233", delegate(AxisConfig a) { return "5"; }),
				WordLine("M216", ZeroWord),
				WordLine("M91", TravelWord),
				WordLine("M214", delegate(AxisConfig a) { return "1"; }),
				string.Format(CultureInfo.InvariantCulture,
					"M665 Z{0:0.###} A{1:0.###} B{2:0.###} C{3:0.###} S{4:0.###}",
					KinConfig.Current.ShoulderZMm,
					KinConfig.Current.UpperArmMm,
					KinConfig.Current.ForearmMm,
					KinConfig.Current.WristMm,
					KinConfig.Current.ErectLengthMm),
				WordLine("M203", delegate(AxisConfig a) { return a.VelocityDegPerSec.ToString("0.###", CultureInfo.InvariantCulture); }),
				WordLine("M208", delegate(AxisConfig a) { return a.AccelDegPerSec2.ToString("0.###", CultureInfo.InvariantCulture); })
			};
		}

		public string DriveModeLine()
		{
			StoreToConfig();
			return WordLine("M212", delegate(AxisConfig a) { return a.DriveMode.ToString(CultureInfo.InvariantCulture); });
		}

		/* M212 first so M216 is the zero pulse, not a degree offset. */
		public string[] ServoMapLines()
		{
			StoreToConfig();
			AxisConfig.Save(axes);
			return new string[]
			{
				WordLine("M212", delegate(AxisConfig a) { return a.DriveMode.ToString(CultureInfo.InvariantCulture); }),
				WordLine("M94", delegate(AxisConfig a) { return a.DirInvert.ToString(CultureInfo.InvariantCulture); }),
				WordLine("M92", ScaleWord),
				WordLine("M216", ZeroWord),
				WordLine("M91", TravelWord)
			};
		}

		public void InstallTips(ToolTip tips)
		{
			int axisIndex;
			string pulsesTip;
			string zeroTip;
			string travelTip;
			string dirTip;
			if (tips == null)
				return;
			pulsesTip = "Stepper: step pulses per degree (M92). Servo: microseconds of PWM per degree (M92), typically 10.00. That is 10 µs for each degree.";
			zeroTip = "Stepper: home-switch offset in degrees (M216). Servo: PWM microseconds at 0 degrees (M216), typically 1500. HOME moves a servo to this pulse.";
			travelTip = "Stepper: allowed travel from the home switch, in degrees (M91), default 300. Servo: full horn travel in degrees. The slider is plus and minus half of this. 191 is about ±95.5 degrees.";
			dirTip = "CW: slider negative end is 500 µs, the middle is the home-off pulse, and the positive end is toward 2500 µs. CCW: negative end is 2500 µs, middle is the home-off pulse, positive end is toward 500 µs.";
			tips.SetToolTip(pulsesHead, pulsesTip);
			tips.SetToolTip(homeOffHead, zeroTip);
			tips.SetToolTip(rotHead, travelTip);
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				tips.SetToolTip(ppuBox[axisIndex], pulsesTip);
				tips.SetToolTip(hoffBox[axisIndex], zeroTip);
				tips.SetToolTip(travelBox[axisIndex], travelTip);
				tips.SetToolTip(dirBox[axisIndex], dirTip);
				tips.SetToolTip(homeRunBtn[axisIndex], "Stepper: hunt the home switch (G28). Servo: go to 0 degrees, the home-off pulse (typically 1500 µs).");
				tips.SetToolTip(rapidHomeBtn[axisIndex], "Stepper: rapid to the home-offset angle. Servo: PWM at the negative end, 500 µs when DIR is CW and 2500 µs when DIR is CCW.");
			}
		}

		private void OnDriveModeChanged(object sender, EventArgs e)
		{
			int axisIndex;
			int previousMode;
			if (loading)
				return;
			axisIndex = DriveIndex(sender);
			if (axisIndex < 0)
				return;
			previousMode = axes[axisIndex].DriveMode;
			WriteScaleFields(axisIndex, previousMode); /* boxes still show the old mode */
			axes[axisIndex].DriveMode = driveBox[axisIndex].Mode;
			loading = true;
			ApplyNudLimits(axisIndex);
			ShowScaleFields(axisIndex);
			loading = false;
			StoreToConfig();
			AxisConfig.Save(axes);
			if (DriveModeChanged != null)
				DriveModeChanged();
		}

		private void OnServoScaleChanged(object sender, EventArgs e)
		{
			NumericUpDown box;
			int axisIndex;
			if (loading)
				return;
			box = sender as NumericUpDown;
			if (box == null)
				return;
			axisIndex = (int)box.Tag;
			if (driveBox[axisIndex].Mode == 0)
				return; /* stepper numbers go out on Apply */
			if (ServoMapChanged != null)
				ServoMapChanged();
		}

		private void OnServoDirChanged(object sender, EventArgs e)
		{
			PolarityButton dir;
			int axisIndex;
			if (loading)
				return;
			dir = sender as PolarityButton;
			if (dir == null)
				return;
			axisIndex = (int)dir.Tag;
			if (driveBox[axisIndex].Mode == 0)
				return; /* stepper DIR still waits for Apply */
			if (ServoMapChanged != null)
				ServoMapChanged();
		}

		private int DriveIndex(object sender)
		{
			int axisIndex;
			for (axisIndex = 0; axisIndex < driveBox.Length; axisIndex++)
			{
				if (driveBox[axisIndex] == sender)
					return axisIndex;
			}
			return -1;
		}

		private void WriteScaleFields(int axisIndex, int mode)
		{
			if (mode != 0)
			{
				axes[axisIndex].ServoUsPerDeg = (float)ppuBox[axisIndex].Value;
				axes[axisIndex].ServoZeroUs = (float)hoffBox[axisIndex].Value;
				axes[axisIndex].ServoTravelDeg = (float)travelBox[axisIndex].Value;
				return;
			}
			axes[axisIndex].PulsesPerUnit = (float)ppuBox[axisIndex].Value;
			axes[axisIndex].HomeOffsetDeg = (float)hoffBox[axisIndex].Value;
			axes[axisIndex].TravelDeg = (float)travelBox[axisIndex].Value;
		}

		private void ShowScaleFields(int axisIndex)
		{
			if (driveBox[axisIndex].Mode != 0)
			{
				ppuBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].ServoUsPerDeg, ppuBox[axisIndex]);
				hoffBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].ServoZeroUs, hoffBox[axisIndex]);
				travelBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].ServoTravelDeg, travelBox[axisIndex]);
				return;
			}
			ppuBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].PulsesPerUnit, ppuBox[axisIndex]);
			hoffBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].HomeOffsetDeg, hoffBox[axisIndex]);
			travelBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].TravelDeg, travelBox[axisIndex]);
		}

		private void ApplyNudLimits(int axisIndex)
		{
			if (driveBox[axisIndex].Mode != 0)
			{
				SetNudRange(ppuBox[axisIndex], 2, 0.01m, 100m, 0.1m);
				SetNudRange(hoffBox[axisIndex], 0, 500m, 2500m, 10m);
				SetNudRange(travelBox[axisIndex], 1, 1m, 720m, 1m);
				return;
			}
			SetNudRange(ppuBox[axisIndex], 1, 0.1m, 100000m, 1m);
			SetNudRange(hoffBox[axisIndex], 1, -180m, 180m, 1m);
			SetNudRange(travelBox[axisIndex], 1, 1m, 720m, 1m);
		}

		private static void SetNudRange(NumericUpDown box, int decimals, decimal min, decimal max, decimal increment)
		{
			decimal shown;
			if (min < box.Minimum)
				box.Minimum = min; /* expand before the value moves */
			if (max > box.Maximum)
				box.Maximum = max;
			shown = box.Value;
			if (shown < min)
				shown = min;
			if (shown > max)
				shown = max;
			box.DecimalPlaces = decimals;
			box.Value = shown;
			box.Minimum = min;
			box.Maximum = max;
			box.Increment = increment;
		}

		private static string ScaleWord(AxisConfig axis)
		{
			float scale = (axis.DriveMode != 0) ? axis.ServoUsPerDeg : axis.PulsesPerUnit;
			return scale.ToString("0.###", CultureInfo.InvariantCulture);
		}

		private static string ZeroWord(AxisConfig axis)
		{
			float zero = (axis.DriveMode != 0) ? axis.ServoZeroUs : axis.HomeOffsetDeg;
			return zero.ToString("0.###", CultureInfo.InvariantCulture);
		}

		private static string TravelWord(AxisConfig axis)
		{
			float travel = (axis.DriveMode != 0) ? axis.ServoTravelDeg : axis.TravelDeg;
			return travel.ToString("0.###", CultureInfo.InvariantCulture);
		}

		private static string MaxUnitsFromPps(AxisConfig a)
		{
			return ScaledMax(a, 1.0f);
		}

		private static string ScaledMax(AxisConfig a, float fraction)
		{
			float ppu = a.PulsesPerUnit; /* stepper steps/deg; servo µs/deg must not scale M210 */
			if (ppu < 0.1f)
				ppu = 0.1f;
			return ((a.MaxPulsePerSec / ppu) * fraction).ToString("0.###", CultureInfo.InvariantCulture);
		}

		private delegate string AxisWord(AxisConfig a);

		private string WordLine(string code, AxisWord word)
		{
			string line = code;
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				line += " ";
				line += axes[axisIndex].Letter;
				line += word(axes[axisIndex]);
			}
			return line;
		}

		private void Build()
		{
			fileBar = new Panel();
			fileBar.Dock = DockStyle.Fill;
			fileBar.BackColor = Color.FromArgb(32, 44, 58);
			FlowLayoutPanel fileFlow = new FlowLayoutPanel();
			fileFlow.Dock = DockStyle.Fill;
			fileFlow.Padding = new Padding(8, 6, 8, 6);
			fileFlow.WrapContents = true;
			fileFlow.AutoScroll = true;
			Button loadFile = MakeAction("Load Settings from File", Color.FromArgb(70, 110, 160));
			loadFile.Click += delegate
			{
				if (LoadFromFileClicked != null)
					LoadFromFileClicked();
			};
			Button saveFile = MakeAction("Save Settings to File", Color.FromArgb(70, 110, 160));
			saveFile.Click += delegate
			{
				StoreToConfig();
				if (SaveToFileClicked != null)
					SaveToFileClicked();
			};
			Button apply = MakeAction("Apply to 743", Color.FromArgb(50, 130, 90));
			apply.Click += delegate
			{
				StoreToConfig();
				AxisConfig.Save(axes);
				if (ApplyClicked != null)
					ApplyClicked();
			};
			Button flash = MakeAction("Flash Motion Settings", Color.FromArgb(180, 110, 40));
			flash.Click += delegate
			{
				StoreToConfig();
				AxisConfig.Save(axes);
				if (SaveToFlashClicked != null)
					SaveToFlashClicked();
			};
			Button dump = MakeAction("Flash>>Log", Color.FromArgb(90, 90, 160));
			dump.Width = 140;
			dump.Click += delegate
			{
				if (DumpFlashClicked != null)
					DumpFlashClicked();
			};
			fileFlow.AutoSize = false;
			fileFlow.Controls.Add(apply);
			fileFlow.Controls.Add(loadFile);
			fileFlow.Controls.Add(saveFile);
			fileFlow.Controls.Add(flash);
			fileFlow.Controls.Add(dump);
			filePathBox = new TextBox();
			filePathBox.Font = UiStyle.Face;
			filePathBox.Dock = DockStyle.Bottom;
			filePathBox.Height = 36;
			filePathBox.Margin = new Padding(8, 4, 12, 8);
			filePathBox.Text = AxisConfig.FilePath();
			fileBar.Controls.Add(fileFlow);
			fileBar.Controls.Add(filePathBox);

			Panel bottom = new Panel();
			bottom.Dock = DockStyle.Fill;
			bottom.Height = 88;
			bottom.Padding = new Padding(12, 8, 12, 8);
			Label hint = new Label();
			hint.Text = "MODE: Stepper=STEP+DIR, SERVO=PWM.  DIR: CW/CCW.  Home: Low/High/None.";
			hint.Font = UiStyle.Face;
			hint.AutoSize = false;
			hint.Location = new Point(224, 12);
			hint.Size = new Size(700, 64);
			Label stepLab = new Label();
			stepLab.Text = "Jog";
			stepLab.Font = UiStyle.Face;
			stepLab.AutoSize = true;
			stepLab.Location = new Point(430, 18);
			ComboBox stepBox = new ComboBox();
			stepBox.DropDownStyle = ComboBoxStyle.DropDownList;
			stepBox.Font = UiStyle.Face;
			stepBox.Items.Add("0.1");
			stepBox.Items.Add("1");
			stepBox.Items.Add("10");
			stepBox.Items.Add("45");
			stepBox.SelectedIndex = 1;
			stepBox.Width = 80;
			stepBox.Location = new Point(470, 12);
			stepBox.SelectedIndexChanged += delegate
			{
				if (stepBox.SelectedIndex == 0)
					JogStepDeg = 0.1f;
				else if (stepBox.SelectedIndex == 2)
					JogStepDeg = 10.0f;
				else if (stepBox.SelectedIndex == 3)
					JogStepDeg = 45.0f;
				else
					JogStepDeg = 1.0f;
			};
			hint.Location = new Point(380, 12);
			Button goHomeAll = new Button();
			goHomeAll.Text = "GO HOME ALL";
			goHomeAll.Font = UiStyle.FaceBold;
			goHomeAll.BackColor = Color.FromArgb(173, 216, 230);
			goHomeAll.ForeColor = Color.Black;
			goHomeAll.FlatStyle = FlatStyle.Flat;
			goHomeAll.Size = new Size(170, 40);
			goHomeAll.Location = new Point(560, 8);
			goHomeAll.Click += delegate
			{
				if (GoHomeAllClicked != null)
					GoHomeAllClicked();
			};
			Button goVertical = new Button();
			goVertical.Text = "ERECT";
			goVertical.Font = UiStyle.FaceBold;
			goVertical.BackColor = Color.FromArgb(180, 220, 140);
			goVertical.ForeColor = Color.Black;
			goVertical.FlatStyle = FlatStyle.Flat;
			goVertical.Size = new Size(110, 40);
			goVertical.Location = new Point(740, 8);
			goVertical.Click += delegate
			{
				if (GoVerticalClicked != null)
					GoVerticalClicked();
			};
			hint.Location = new Point(860, 12);
			bottom.Controls.Add(stepLab);
			bottom.Controls.Add(stepBox);
			bottom.Controls.Add(goHomeAll);
			bottom.Controls.Add(goVertical);
			bottom.Controls.Add(hint);

			Panel subBar = new Panel();
			subBar.Dock = DockStyle.Fill;
			subBar.Height = 52;
			subBar.BackColor = Color.FromArgb(40, 52, 66);
			axisTabButton = MakeSubTab("AXIS", 8, true);
			speedsTabButton = MakeSubTab("SPEEDS", 168, false);
			axisTabButton.Click += delegate { ShowAxisSheet(); };
			speedsTabButton.Click += delegate { ShowSpeedsSheet(); };
			subBar.Controls.Add(axisTabButton);
			subBar.Controls.Add(speedsTabButton);

			axisHost = new Panel();
			axisHost.Dock = DockStyle.Fill;
			speedsHost = new Panel();
			speedsHost.Dock = DockStyle.Fill;
			speedsHost.Visible = false;
			BuildSpeedsGrid(speedsHost);

			TableLayoutPanel grid = new TableLayoutPanel();
			grid.Dock = DockStyle.Fill;
			grid.ColumnCount = 12;
			grid.RowCount = axes.Length + 2;
			grid.Padding = new Padding(12, 8, 12, 8);
			grid.AutoScroll = true;
			grid.GrowStyle = TableLayoutPanelGrowStyle.FixedSize;
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 140f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 150f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 140f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 130f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 130f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 130f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 56f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 48f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 90f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 72f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 130f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 120f));
			grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 44f));
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
				grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 52f));
			grid.RowStyles.Add(new RowStyle(SizeType.Percent, 100f));

			grid.Controls.Add(Head("Axis"), 0, 0);
			grid.Controls.Add(Head("MODE"), 1, 0);
			pulsesHead = Head("Pulses/deg");
			grid.Controls.Add(pulsesHead, 2, 0);
			grid.Controls.Add(Head("DIR"), 3, 0);
			grid.Controls.Add(Head("Home1"), 4, 0);
			grid.Controls.Add(Head("Home2"), 5, 0);
			grid.Controls.Add(Head("-"), 6, 0);
			grid.Controls.Add(Head("+"), 7, 0);
			grid.Controls.Add(Head("HOME"), 8, 0);
			grid.Controls.Add(Head("G0 H"), 9, 0);
			homeOffHead = Head("Home off deg");
			rotHead = Head("Rot deg");
			grid.Controls.Add(homeOffHead, 10, 0);
			grid.Controls.Add(rotHead, 11, 0);

			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				int row = axisIndex + 1;
				Label name = new Label();
				name.Text = axes[axisIndex].Title;
				name.Font = UiStyle.FaceBold;
				name.TextAlign = ContentAlignment.MiddleLeft;
				name.Dock = DockStyle.Fill;
				name.AutoSize = false;

				NumericUpDown ppu = new BigNumericUpDown();
				ppu.DecimalPlaces = 1;
				ppu.Minimum = 0.1m;
				ppu.Maximum = 100000m;
				ppu.Increment = 1m;
				ppu.Dock = DockStyle.Left;
				ppu.Width = 160;
				ppu.Anchor = AnchorStyles.Left | AnchorStyles.Top;
				ppu.Margin = new Padding(4, 8, 4, 8);
				ppu.Tag = axisIndex;
				ppu.ValueChanged += OnServoScaleChanged;
				ppuBox[axisIndex] = ppu;

				PolarityButton drive = PolarityButton.MakeDrive();
				drive.Margin = new Padding(4, 8, 4, 8);
				drive.DriveModePicked += OnDriveModeChanged;
				driveBox[axisIndex] = drive;

				PolarityButton dir = new PolarityButton(false);
				dir.Margin = new Padding(4, 8, 4, 8);
				dir.Tag = axisIndex;
				dir.CheckedChanged += OnServoDirChanged;
				dirBox[axisIndex] = dir;

				PolarityButton h1 = new PolarityButton(true);
				h1.Margin = new Padding(4, 8, 4, 8);
				home1Box[axisIndex] = h1;

				PolarityButton h2 = new PolarityButton(true);
				h2.Margin = new Padding(4, 8, 4, 8);
				home2Box[axisIndex] = h2;

				char letter = axes[axisIndex].Letter;
				Button jogMinus = JogButton("-", letter, -1);
				Button jogPlus = JogButton("+", letter, 1);
				Button homeRun = new Button();
				homeRun.Text = "HOME";
				homeRun.Font = UiStyle.FaceBold;
				homeRun.BackColor = Color.LimeGreen;
				homeRun.ForeColor = Color.Black;
				homeRun.FlatStyle = FlatStyle.Flat;
				homeRun.Dock = DockStyle.Top;
				homeRun.Height = 36;
				homeRun.Margin = new Padding(2, 6, 2, 6);
				homeRun.Tag = letter;
				homeRun.Click += OnHomeAxisClick;
				homeRunBtn[axisIndex] = homeRun;

				Button rapidHome = new Button();
				rapidHome.Text = "G0 H";
				rapidHome.Font = UiStyle.FaceBold;
				rapidHome.BackColor = Color.FromArgb(173, 216, 230);
				rapidHome.ForeColor = Color.Black;
				rapidHome.FlatStyle = FlatStyle.Flat;
				rapidHome.Dock = DockStyle.Top;
				rapidHome.Height = 36;
				rapidHome.Margin = new Padding(2, 6, 2, 6);
				rapidHome.Tag = letter;
				rapidHome.Click += OnRapidHomeClick;
				rapidHomeBtn[axisIndex] = rapidHome;

				NumericUpDown hoff = new BigNumericUpDown();
				hoff.DecimalPlaces = 1;
				hoff.Minimum = -180m;
				hoff.Maximum = 180m;
				hoff.Increment = 1m;
				hoff.Dock = DockStyle.Top;
				hoff.Height = 32;
				hoff.Margin = new Padding(4, 8, 4, 8);
				hoff.Tag = axisIndex;
				hoff.ValueChanged += OnServoScaleChanged;
				hoffBox[axisIndex] = hoff;

				NumericUpDown trav = new BigNumericUpDown();
				trav.DecimalPlaces = 1;
				trav.Minimum = 1m;
				trav.Maximum = 720m;
				trav.Increment = 1m;
				trav.Dock = DockStyle.Top;
				trav.Height = 32;
				trav.Margin = new Padding(4, 8, 4, 8);
				trav.Tag = axisIndex;
				trav.ValueChanged += OnServoScaleChanged;
				travelBox[axisIndex] = trav;

				grid.Controls.Add(name, 0, row);
				grid.Controls.Add(drive, 1, row);
				grid.Controls.Add(ppu, 2, row);
				grid.Controls.Add(dir, 3, row);
				grid.Controls.Add(h1, 4, row);
				grid.Controls.Add(h2, 5, row);
				grid.Controls.Add(jogMinus, 6, row);
				grid.Controls.Add(jogPlus, 7, row);
				grid.Controls.Add(homeRun, 8, row);
				grid.Controls.Add(rapidHome, 9, row);
				grid.Controls.Add(hoff, 10, row);
				grid.Controls.Add(trav, 11, row);
			}

			Panel kinCol = new Panel();
			kinCol.Dock = DockStyle.Right;
			kinCol.Width = 320;
			kinCol.Padding = new Padding(8, 8, 12, 8);
			kinCol.BackColor = Color.FromArgb(236, 240, 248);
			Label kinHead = new Label();
			kinHead.Text = "Arm lengths mm";
			kinHead.Font = UiStyle.FaceBold;
			kinHead.Dock = DockStyle.Top;
			kinHead.Height = 36;
			kinWristBox = KinNud(40m);
			kinForearmBox = KinNud(230m);
			kinUpperArmBox = KinNud(320m);
			kinShoulderZBox = KinNud(190m);
			kinErectBox = KinNud(780m);
			kinCol.Controls.Add(WrapKin("Wrist", kinWristBox));
			kinCol.Controls.Add(WrapKin("Forearm", kinForearmBox));
			kinCol.Controls.Add(WrapKin("Shoulder COR to elbow COR", kinUpperArmBox));
			kinCol.Controls.Add(WrapKin("Shoulder COR on Z", kinShoulderZBox));
			kinCol.Controls.Add(WrapKin("Length at erect", kinErectBox));
			kinCol.Controls.Add(kinHead);

			axisHost.Controls.Add(grid);
			axisHost.Controls.Add(kinCol);
			Panel body = new Panel();
			body.Dock = DockStyle.Fill;
			body.Controls.Add(axisHost);
			body.Controls.Add(speedsHost);
			TableLayoutPanel root = new TableLayoutPanel();
			root.Dock = DockStyle.Fill;
			root.ColumnCount = 1;
			root.RowCount = 4;
			root.RowStyles.Add(new RowStyle(SizeType.Absolute, 148f));
			root.RowStyles.Add(new RowStyle(SizeType.Absolute, 52f));
			root.RowStyles.Add(new RowStyle(SizeType.Percent, 100f));
			root.RowStyles.Add(new RowStyle(SizeType.Absolute, 88f));
			root.Controls.Add(fileBar, 0, 0);
			root.Controls.Add(subBar, 0, 1);
			root.Controls.Add(body, 0, 2);
			root.Controls.Add(bottom, 0, 3);
			subBar.Dock = DockStyle.Fill;
			bottom.Dock = DockStyle.Fill;
			Controls.Add(root);
			ShowAxisSheet();
		}

		private static Button MakeAction(string text, Color back)
		{
			Button b = new Button();
			b.Text = text;
			b.Font = UiStyle.FaceBold;
			b.Width = 232;
			b.Height = 40;
			b.Margin = new Padding(4, 2, 4, 2);
			b.FlatStyle = FlatStyle.Flat;
			b.BackColor = back;
			b.ForeColor = Color.White;
			return b;
		}

		private void BuildSpeedsGrid(Panel host)
		{
			TableLayoutPanel grid = new TableLayoutPanel();
			grid.Dock = DockStyle.Fill;
			grid.ColumnCount = 4;
			grid.RowCount = axes.Length + 1;
			grid.Padding = new Padding(12, 8, 12, 8);
			grid.AutoScroll = true;
			grid.GrowStyle = TableLayoutPanelGrowStyle.FixedSize;
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 180f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 220f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 240f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100f));
			grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 44f));
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
				grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 68f));

			grid.Controls.Add(Head("Axis"), 0, 0);
			grid.Controls.Add(Head("Velocity deg/s"), 1, 0);
			grid.Controls.Add(Head("Max vel pulses/s"), 2, 0);
			grid.Controls.Add(Head("Accel deg/s^2"), 3, 0);

			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				int row = axisIndex + 1;
				Label name = new Label();
				name.Text = axes[axisIndex].Title;
				name.Font = UiStyle.FaceBold;
				name.TextAlign = ContentAlignment.MiddleLeft;
				name.Dock = DockStyle.Fill;
				name.AutoSize = false;

				NumericUpDown vel = new BigNumericUpDown();
				vel.DecimalPlaces = 1;
				vel.Minimum = 0.1m;
				vel.Maximum = 1000m;
				vel.Increment = 1m;
				vel.Dock = DockStyle.Left;
				vel.Width = 180;
				vel.Margin = new Padding(4, 8, 4, 8);
				velBox[axisIndex] = vel;

				NumericUpDown acc = new BigNumericUpDown();
				acc.DecimalPlaces = 0;
				acc.Minimum = 100m;
				acc.Maximum = 1000m;
				acc.Increment = 10m;
				acc.Dock = DockStyle.Left;
				acc.Width = 180;
				acc.Margin = new Padding(4, 8, 4, 8);
				accBox[axisIndex] = acc;

				NumericUpDown pps = new BigNumericUpDown();
				pps.DecimalPlaces = 0;
				pps.Minimum = 1m;
				pps.Maximum = 200000m;
				pps.Increment = 100m;
				pps.Dock = DockStyle.Left;
				pps.Width = 180;
				pps.Margin = new Padding(4, 8, 4, 8);
				ppsBox[axisIndex] = pps;

				grid.Controls.Add(name, 0, row);
				grid.Controls.Add(vel, 1, row);
				grid.Controls.Add(pps, 2, row);
				grid.Controls.Add(acc, 3, row);
			}
			host.Controls.Add(grid);
		}

		private Button MakeSubTab(string text, int x, bool selected)
		{
			Button b = new Button();
			b.Text = text;
			b.Location = new Point(x, 6);
			b.Size = new Size(150, 40);
			b.Font = UiStyle.FaceBold;
			b.UseVisualStyleBackColor = false;
			StyleSubTab(b, selected);
			return b;
		}

		private static void StyleSubTab(Button b, bool selected)
		{
			if (selected)
			{
				b.BackColor = Color.FromArgb(236, 240, 248);
				b.ForeColor = Color.FromArgb(16, 28, 40);
				b.FlatStyle = FlatStyle.Standard;
			}
			else
			{
				b.BackColor = Color.FromArgb(72, 92, 114);
				b.ForeColor = Color.FromArgb(230, 236, 242);
				b.FlatStyle = FlatStyle.Popup;
			}
		}

		private void ShowAxisSheet()
		{
			speedsHost.Visible = false;
			axisHost.Visible = true;
			axisHost.BringToFront();
			StyleSubTab(axisTabButton, true);
			StyleSubTab(speedsTabButton, false);
		}

		private void ShowSpeedsSheet()
		{
			axisHost.Visible = false;
			speedsHost.Visible = true;
			speedsHost.BringToFront();
			StyleSubTab(axisTabButton, false);
			StyleSubTab(speedsTabButton, true);
		}

		private Button JogButton(string text, char letter, int direction)
		{
			Button btn = new Button();
			btn.Text = text;
			btn.Font = UiStyle.FaceBold;
			btn.Dock = DockStyle.Top;
			btn.Height = 36;
			btn.Margin = new Padding(2, 6, 2, 6);
			btn.Tag = letter;
			btn.MouseDown += delegate
			{
				if (JogAxisClicked != null)
					JogAxisClicked(letter, direction);
			};
			return btn;
		}

		private void OnHomeAxisClick(object sender, EventArgs e)
		{
			Button btn = sender as Button;
			if (btn == null || HomeAxisClicked == null)
				return;
			HomeAxisClicked((char)btn.Tag);
		}

		private void OnRapidHomeClick(object sender, EventArgs e)
		{
			Button btn = sender as Button;
			if (btn == null || RapidHomeClicked == null)
				return;
			RapidHomeClicked((char)btn.Tag);
		}

		private static Panel WrapKin(string title, NumericUpDown box)
		{
			Panel row = new Panel();
			row.Dock = DockStyle.Top;
			row.Height = 84;
			Label lab = new Label();
			lab.Text = title;
			lab.Font = UiStyle.Face;
			lab.AutoSize = false;
			lab.Dock = DockStyle.Top;
			lab.Height = 36;
			box.Dock = DockStyle.Top;
			box.Height = 40;
			row.Controls.Add(box);
			row.Controls.Add(lab);
			return row;
		}

		private static NumericUpDown KinNud(decimal startMm)
		{
			NumericUpDown box = new BigNumericUpDown();
			box.DecimalPlaces = 1;
			box.Minimum = 1m;
			box.Maximum = 2000m;
			box.Increment = 1m;
			box.Value = startMm;
			return box;
		}

		private static Label Head(string text)
		{
			Label l = new Label();
			l.Text = text;
			l.Font = UiStyle.FaceBold;
			l.TextAlign = ContentAlignment.MiddleLeft;
			l.Dock = DockStyle.Fill;
			l.AutoSize = false;
			return l;
		}

		private static decimal ClampDec(decimal v, NumericUpDown box)
		{
			if (v < box.Minimum)
				return box.Minimum;
			if (v > box.Maximum)
				return box.Maximum;
			return v;
		}
	}
}
