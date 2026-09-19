using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Text;
using System.Windows.Forms;

namespace RoboSharpControl
{
	internal sealed class MainForm : Form
	{
		private readonly RobotSerial robot = new RobotSerial();
		private readonly ArmView3D view = new ArmView3D();
		private readonly List<NamedPose> sequence = new List<NamedPose>();
		private readonly string sequencePath;
		private readonly string gcodePath;
		private string lastGcodeFile;
		private readonly AppSettings settings;
		private readonly AxisConfig[] axes;

		private ComboBox portBox;
		private Button connectButton;
		private Label identLabel;
		private JointSlider j1;
		private JointSlider j2;
		private JointSlider j3;
		private JointSlider j4;
		private JointSlider grip;
		private JointSlider feed;
		private NumericUpDown cartX;
		private NumericUpDown cartY;
		private NumericUpDown cartZ;
		private NumericUpDown dwellBox;
		private RadioButton jointMode;
		private RadioButton cartMode;
		private ListBox poseList;
		private RichTextBox gcodeBox;
		private Button gcodeRunButton;
		private Button gcodeStopButton;
		private bool gcodeColoring;
		private RichTextBox logBox;
		private Font logFont;
		private ToolStripStatusLabel statusLink;
		private ToolStripStatusLabel statusQueue;
		private Panel teachPage;
		private SettingsPage settingsPage;
		private Button movementTabButton;
		private Button settingsTabButton;
		private Timer pumpTimer;
		private Timer playTimer;
		private int playIndex = -1;
		private string[] gcodePlayWords;
		private int[] gcodePlayRawIndex;
		private DateTime playSentAt;
		private bool applyingFeedback;
		private DateTime lastUserMove;
		private DateTime lastJointSend;

		private struct NamedPose
		{
			public string Name;
			public ArmKinematics.Pose Pose;
			public float Feed;

			public override string ToString()
			{
				return string.Format(CultureInfo.InvariantCulture,
					"{0}  J1 {1:0.0}  J2 {2:0.0}  J3 {3:0.0}  J4 {4:0.0}  F{5:0}",
					Name, Pose.J1Deg, Pose.J2Deg, Pose.J3Deg, Pose.J4Deg, Feed);
			}
		}

		public MainForm()
		{
			RevisionInfo.Load();
			Text = RevisionInfo.Caption;
			Width = 1600;
			Height = 900;
			MinimumSize = new Size(1320, 760);
			Font = UiStyle.Face;
			BackColor = Color.FromArgb(236, 239, 244);
			sequencePath = Path.Combine(
				Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments),
				"RoboSharpControlPoses.txt");
			gcodePath = Path.Combine(
				Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments),
				"RoboSharpControl.gcode");
			lastGcodeFile = gcodePath;
			settings = AppSettings.Load();
			axes = AxisConfig.Defaults();
			AxisConfig.Load(axes);
			KinConfig.Load();
			ApplySavedBounds();

			BuildUi();
			robot.LineReceived += OnRobotLine;
			robot.StatusChanged += OnRobotStatus;
			robot.PositionReceived += OnRobotPosition;
			LoadSequence();
			LoadGcode();
			RefreshPorts();
			UpdateViewFromSliders();
			Shown += OnFirstShown;

			pumpTimer = new Timer();
			pumpTimer.Interval = 80;
			pumpTimer.Tick += OnPumpTick;
			pumpTimer.Start();

			playTimer = new Timer();
			playTimer.Interval = 150;
			playTimer.Tick += OnPlayTick;
		}

		protected override void OnFormClosing(FormClosingEventArgs e)
		{
			bool userClickedX = (e.CloseReason == CloseReason.UserClosing);
			if (!userClickedX)
			{
				e.Cancel = true;
				CloseLog.WriteClosing(e.CloseReason, false, true);
				return;
			}
			SaveWindowBounds();
			SaveGcode();
			settings.Save();
			CloseLog.WriteClosing(e.CloseReason, true, false);
			base.OnFormClosing(e);
		}

		private void ApplySavedBounds()
		{
			if (settings.WindowW < MinimumSize.Width)
				return;
			if (settings.WindowH < MinimumSize.Height)
				return;
			StartPosition = FormStartPosition.Manual;
			Rectangle box = new Rectangle(settings.WindowX, settings.WindowY,
				settings.WindowW, settings.WindowH);
			if (!BoundsOnScreen(box))
			{
				Rectangle work = Screen.PrimaryScreen.WorkingArea;
				box.X = work.X + 40;
				box.Y = work.Y + 40;
			}
			Bounds = box;
			if (settings.WindowMaximized != 0)
				WindowState = FormWindowState.Maximized;
		}

		private void SaveWindowBounds()
		{
			Rectangle box = (WindowState == FormWindowState.Normal) ? Bounds : RestoreBounds;
			settings.WindowX = box.X;
			settings.WindowY = box.Y;
			settings.WindowW = box.Width;
			settings.WindowH = box.Height;
			settings.WindowMaximized = (WindowState == FormWindowState.Maximized) ? 1 : 0;
		}

		private static bool BoundsOnScreen(Rectangle box)
		{
			Screen[] screens = Screen.AllScreens;
			int screenIndex;
			for (screenIndex = 0; screenIndex < screens.Length; screenIndex++)
			{
				if (screens[screenIndex].WorkingArea.IntersectsWith(box))
					return true;
			}
			return false;
		}

		private void BuildUi()
		{
			Panel top = MakePanel(DockStyle.Top, 64, Color.FromArgb(28, 48, 66));
			portBox = new ComboBox();
			portBox.DropDownStyle = ComboBoxStyle.DropDownList;
			portBox.Font = UiStyle.Face;
			portBox.Width = 320;
			portBox.Location = new Point(12, 14);
			Button refresh = MakeButton("Refresh", 340, 12, 120);
			refresh.Click += delegate { RefreshPorts(); };
			connectButton = MakeButton("Connect", 468, 12, 140);
			connectButton.Click += OnConnectClick;
			Button ping = MakeButton("Ping", 616, 12, 90);
			ping.Click += delegate { robot.Ping(); };
			identLabel = new Label();
			identLabel.ForeColor = Color.White;
			identLabel.Font = UiStyle.Face;
			identLabel.AutoSize = false;
			identLabel.Location = new Point(716, 16);
			identLabel.Size = new Size(640, 32);
			identLabel.Text = "Disconnected — pick Robot743 Com";
			top.Controls.Add(portBox);
			top.Controls.Add(refresh);
			top.Controls.Add(connectButton);
			top.Controls.Add(ping);
			top.Controls.Add(identLabel);

			Panel left = MakePanel(DockStyle.Left, 640, Color.FromArgb(245, 247, 250));
			left.Padding = new Padding(8);

			Label man = Section("Manual joints (deg)");
			j1 = new JointSlider("J1 Base X", -180.0f, 180.0f, 0.0f, true);
			j2 = new JointSlider("J2 Shldr Y", -180.0f, 180.0f, 20.0f, true);
			j3 = new JointSlider("J3 Elbow Z", -180.0f, 180.0f, 50.0f, true);
			j4 = new JointSlider("J4 Wrist A", -180.0f, 180.0f, 0.0f, true);
			grip = new JointSlider("Gripper", 0.0f, 90.0f, 0.0f);
			feed = new JointSlider("Feed F", 5.0f, 200.0f, 40.0f);
			HookSlider(j1, 'X');
			HookSlider(j2, 'Y');
			HookSlider(j3, 'Z');
			HookSlider(j4, 'A');
			j1.HomeClicked += delegate { OnHomeAxis('X'); };
			j2.HomeClicked += delegate { OnHomeAxis('Y'); };
			j3.HomeClicked += delegate { OnHomeAxis('Z'); };
			j4.HomeClicked += delegate { OnHomeAxis('A'); };
			grip.ValueChanging += UpdateViewFromSliders;
			grip.ValueCommitted += UpdateViewFromSliders;

			Panel modeRow = new Panel();
			modeRow.Height = 44;
			modeRow.Dock = DockStyle.Top;
			jointMode = new RadioButton();
			jointMode.Text = "Joint  M211 S0";
			jointMode.Checked = true;
			jointMode.Location = new Point(10, 8);
			jointMode.AutoSize = true;
			cartMode = new RadioButton();
			cartMode.Text = "Cartesian mm  M211 S1";
			cartMode.Location = new Point(160, 8);
			cartMode.AutoSize = true;
			jointMode.CheckedChanged += OnModeChanged;
			modeRow.Controls.Add(jointMode);
			modeRow.Controls.Add(cartMode);

			Panel xyz = new Panel();
			xyz.Height = 48;
			xyz.Dock = DockStyle.Top;
			cartX = MakeXyz(xyz, "X", 8);
			cartY = MakeXyz(xyz, "Y", 140);
			cartZ = MakeXyz(xyz, "Z", 272);
			Button goCart = MakeButton("Go XYZ", 330, 6, 78);
			goCart.Click += OnGoXyz;
			xyz.Controls.Add(goCart);

			Panel buttons = new Panel();
			buttons.Height = 150;
			buttons.Dock = DockStyle.Top;
			Button g28 = MakeButton("G28", 8, 8, 100);
			g28.Click += OnHome;
			Button erect = MakeButton("ERECT", 380, 8, 120);
			erect.BackColor = Color.FromArgb(180, 220, 140);
			erect.Click += delegate { OnGoVertical(); };
			Button save = MakeButton("Save pose", 116, 8, 140);
			save.Click += OnSavePose;
			Button del = MakeButton("Delete", 264, 8, 110);
			del.Click += OnDeletePose;
			Button play = MakeButton("Play", 8, 54, 100);
			play.Click += OnPlay;
			Button stop = MakeButton("Stop", 116, 54, 100);
			stop.Click += OnStopPlay;
			Button pause = MakeButton("M0 pause", 224, 54, 140);
			pause.Click += delegate { robot.EnqueueLine("M0"); };
			Button resume = MakeButton("Resume 0x01", 372, 54, 160);
			resume.Click += delegate { robot.Resume(); };
			Button abort = MakeButton("ESTOP 0x08", 8, 100, 160);
			abort.BackColor = Color.FromArgb(176, 52, 42);
			abort.ForeColor = Color.White;
			abort.FlatStyle = FlatStyle.Flat;
			abort.Click += OnEstop;
			Button lineAb = MakeButton("Line A→B", 380, 100, 160);
			lineAb.BackColor = Color.FromArgb(180, 210, 255);
			lineAb.Click += OnAppendLineFromPoses;
			Label dwellLab = new Label();
			dwellLab.Text = "Dwell s";
			dwellLab.Font = UiStyle.Face;
			dwellLab.Location = new Point(180, 108);
			dwellLab.AutoSize = true;
			dwellBox = new BigNumericUpDown();
			dwellBox.DecimalPlaces = 1;
			dwellBox.Minimum = 0.2m;
			dwellBox.Maximum = 30m;
			dwellBox.Increment = 0.1m;
			dwellBox.Value = (decimal)settings.PlayDwellSec;
			dwellBox.Width = 90;
			dwellBox.Location = new Point(280, 104);
			buttons.Controls.Add(g28);
			buttons.Controls.Add(erect);
			buttons.Controls.Add(save);
			buttons.Controls.Add(del);
			buttons.Controls.Add(play);
			buttons.Controls.Add(stop);
			buttons.Controls.Add(pause);
			buttons.Controls.Add(resume);
			buttons.Controls.Add(abort);
			buttons.Controls.Add(lineAb);
			buttons.Controls.Add(dwellLab);
			buttons.Controls.Add(dwellBox);

			poseList = new ListBox();
			poseList.Dock = DockStyle.Fill;
			poseList.Font = UiStyle.Face;
			poseList.IntegralHeight = false;
			poseList.SelectionMode = SelectionMode.MultiExtended;
			poseList.DoubleClick += delegate { ApplySelectedPose(true); };

			left.Controls.Add(poseList);
			left.Controls.Add(buttons);
			left.Controls.Add(xyz);
			left.Controls.Add(modeRow);
			left.Controls.Add(feed);
			left.Controls.Add(grip);
			left.Controls.Add(j4);
			left.Controls.Add(j3);
			left.Controls.Add(j2);
			left.Controls.Add(j1);
			left.Controls.Add(man);

			Panel bottom = MakePanel(DockStyle.Bottom, 240, Color.FromArgb(18, 22, 28));
			logFont = UiStyle.Mono;
			logBox = new RichTextBox();
			logBox.ReadOnly = true;
			logBox.DetectUrls = false;
			logBox.WordWrap = false;
			logBox.HideSelection = false;
			logBox.ScrollBars = RichTextBoxScrollBars.Vertical;
			logBox.Dock = DockStyle.Fill;
			logBox.BorderStyle = BorderStyle.None;
			logBox.BackColor = Color.FromArgb(18, 22, 28);
			logBox.ForeColor = Color.White;
			logBox.Font = logFont;
			bottom.Controls.Add(logBox);

			StatusStrip strip = new StatusStrip();
			strip.Font = UiStyle.Face;
			statusLink = new ToolStripStatusLabel("Link down");
			statusQueue = new ToolStripStatusLabel("Q 0");
			strip.Items.Add(statusLink);
			strip.Items.Add(new ToolStripStatusLabel("|"));
			strip.Items.Add(statusQueue);
			strip.Items.Add(new ToolStripStatusLabel(RevisionInfo.Caption));

			view.Dock = DockStyle.Fill;
			view.MinimumSize = new Size(280, 200);

			Panel gcodeHost = MakePanel(DockStyle.Left, 400, Color.FromArgb(18, 22, 28));
			Panel gcodeBar = new Panel();
			gcodeBar.Dock = DockStyle.Top;
			gcodeBar.Height = 48;
			gcodeBar.BackColor = Color.FromArgb(18, 22, 28);
			gcodeRunButton = MakeButton("Run", 6, 4, 88);
			gcodeRunButton.BackColor = Color.FromArgb(32, 150, 72);
			gcodeRunButton.ForeColor = Color.White;
			gcodeRunButton.FlatStyle = FlatStyle.Flat;
			gcodeRunButton.Click += OnPlay;
			gcodeStopButton = MakeButton("Stop", 98, 4, 88);
			gcodeStopButton.BackColor = Color.FromArgb(176, 52, 42);
			gcodeStopButton.ForeColor = Color.White;
			gcodeStopButton.FlatStyle = FlatStyle.Flat;
			gcodeStopButton.Click += OnStopPlay;
			Button gcodeSave = MakeButton("Save", 190, 4, 88);
			gcodeSave.ForeColor = Color.White;
			gcodeSave.BackColor = Color.FromArgb(50, 70, 96);
			gcodeSave.FlatStyle = FlatStyle.Flat;
			gcodeSave.Click += OnSaveGcodeFile;
			Button gcodeLoad = MakeButton("Load", 282, 4, 88);
			gcodeLoad.ForeColor = Color.White;
			gcodeLoad.BackColor = Color.FromArgb(50, 70, 96);
			gcodeLoad.FlatStyle = FlatStyle.Flat;
			gcodeLoad.Click += OnLoadGcodeFile;
			gcodeBar.Controls.Add(gcodeRunButton);
			gcodeBar.Controls.Add(gcodeStopButton);
			gcodeBar.Controls.Add(gcodeSave);
			gcodeBar.Controls.Add(gcodeLoad);
			gcodeBox = new RichTextBox();
			gcodeBox.Dock = DockStyle.Fill;
			gcodeBox.Font = UiStyle.Mono;
			gcodeBox.DetectUrls = false;
			gcodeBox.WordWrap = false;
			gcodeBox.AcceptsTab = true;
			gcodeBox.HideSelection = false;
			gcodeBox.ScrollBars = RichTextBoxScrollBars.Both;
			gcodeBox.BorderStyle = BorderStyle.None;
			gcodeBox.BackColor = Color.Black;
			gcodeBox.ForeColor = Color.FromArgb(230, 230, 230);
			gcodeBox.TextChanged += OnGcodeTextChanged;
			gcodeHost.Controls.Add(gcodeBox);
			gcodeHost.Controls.Add(gcodeBar);

			teachPage = new Panel();
			teachPage.Dock = DockStyle.Fill;
			teachPage.Controls.Add(view);
			teachPage.Controls.Add(gcodeHost);
			teachPage.Controls.Add(left);

			settingsPage = new SettingsPage(axes);
			settingsPage.Dock = DockStyle.Fill;
			settingsPage.Visible = false;
			settingsPage.ApplyClicked += SendAxisSettings;
			settingsPage.HomeAxisClicked += OnHomeAxis;
			settingsPage.RapidHomeClicked += OnRapidHome;
			settingsPage.JogAxisClicked += OnJogAxis;
			settingsPage.GoHomeAllClicked += OnGoHomeAll;
			settingsPage.GoVerticalClicked += OnGoVertical;
			j1.StepSource = GetJogStep;
			j2.StepSource = GetJogStep;
			j3.StepSource = GetJogStep;
			j4.StepSource = GetJogStep;
			grip.StepSource = GetJogStep;

			Panel tabBar = MakePanel(DockStyle.Top, 56, Color.FromArgb(40, 52, 66));
			movementTabButton = MakePopupTab("Movement", 8, true);
			settingsTabButton = MakePopupTab("Settings", 236, false);
			movementTabButton.Click += delegate { ShowMovementPage(); };
			settingsTabButton.Click += delegate { ShowSettingsPage(); };
			tabBar.Controls.Add(movementTabButton);
			tabBar.Controls.Add(settingsTabButton);

			Panel pages = new Panel();
			pages.Dock = DockStyle.Fill;
			pages.Controls.Add(teachPage);
			pages.Controls.Add(settingsPage);

			Controls.Add(pages);
			Controls.Add(tabBar);
			Controls.Add(bottom);
			Controls.Add(top);
			Controls.Add(strip);
			UiStyle.ApplyNudsIn(this);
			ShowMovementPage();
		}

		private Button MakePopupTab(string text, int x, bool selected)
		{
			Button b = new Button();
			b.Text = text;
			b.Location = new Point(x, 6);
			b.Size = new Size(220, 44);
			b.Font = UiStyle.FaceBold;
			b.FlatStyle = FlatStyle.Popup;
			b.UseVisualStyleBackColor = false;
			StylePopupTab(b, selected);
			return b;
		}

		private static void StylePopupTab(Button b, bool selected)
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

		private void ShowMovementPage()
		{
			settingsPage.StoreToConfig();
			AxisConfig.Save(axes);
			settingsPage.Visible = false;
			teachPage.Visible = true;
			teachPage.BringToFront();
			view.Invalidate();
			StylePopupTab(movementTabButton, true);
			StylePopupTab(settingsTabButton, false);
			statusQueue.Text = "Movement";
		}

		private void ShowSettingsPage()
		{
			settingsPage.LoadFromConfig();
			teachPage.Visible = false;
			settingsPage.Visible = true;
			settingsPage.BringToFront();
			StylePopupTab(movementTabButton, false);
			StylePopupTab(settingsTabButton, true);
			statusQueue.Text = "Settings";
		}

		private void SendAxisSettings()
		{
			string[] lines = settingsPage.BuildMcodes();
			int lineIndex;
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
				robot.EnqueueLine(lines[lineIndex]);
			AxisConfig.Save(axes);
		}

		private static Panel MakePanel(DockStyle dock, int size, Color color)
		{
			Panel p = new Panel();
			p.Dock = dock;
			p.BackColor = color;
			if ((dock == DockStyle.Top) || (dock == DockStyle.Bottom))
				p.Height = size;
			else
				p.Width = size;
			return p;
		}

		private static Label Section(string text)
		{
			Label l = new Label();
			l.Text = text;
			l.Dock = DockStyle.Top;
			l.Height = 24;
			l.TextAlign = ContentAlignment.BottomLeft;
			l.Padding = new Padding(8, 0, 0, 0);
			l.Height = 32;
			l.Font = UiStyle.FaceBold;
			return l;
		}

		private static Button MakeButton(string text, int x, int y, int w)
		{
			Button b = new Button();
			b.Text = text;
			b.Location = new Point(x, y);
			b.Width = w;
			b.Height = 40;
			b.Font = UiStyle.Face;
			b.FlatStyle = FlatStyle.System;
			return b;
		}

		private static NumericUpDown MakeXyz(Control parent, string title, int x)
		{
			Label l = new Label();
			l.Text = title;
			l.Font = UiStyle.FaceBold;
			l.Location = new Point(x, 10);
			l.AutoSize = true;
			NumericUpDown n = new BigNumericUpDown();
			n.DecimalPlaces = 1;
			n.Minimum = -600;
			n.Maximum = 600;
			n.Increment = 1;
			n.Width = 90;
			n.Location = new Point(x + 28, 6);
			parent.Controls.Add(l);
			parent.Controls.Add(n);
			return n;
		}

		private void HookSlider(JointSlider slider, char letter)
		{
			slider.ValueChanging += delegate
			{
				lastUserMove = DateTime.UtcNow;
				UpdateViewFromSliders();
				MaybeSendOneJoint(letter, false);
			};
			slider.ValueCommitted += delegate
			{
				lastUserMove = DateTime.UtcNow;
				UpdateViewFromSliders();
				MaybeSendOneJoint(letter, true);
			};
		}

		private void RefreshPorts()
		{
			string keepName = null;
			PortChoice keep = portBox.SelectedItem as PortChoice;
			if (keep != null)
				keepName = keep.PortName;
			if (string.IsNullOrEmpty(keepName))
				keepName = settings.LastPort;

			portBox.Items.Clear();
			List<PortChoice> ports = PortChoice.List();
			int i;
			int pick = 0;
			int bestScore = 999;
			for (i = 0; i < ports.Count; i++)
			{
				portBox.Items.Add(ports[i]);
				if (string.Equals(ports[i].PortName, keepName, StringComparison.OrdinalIgnoreCase))
				{
					pick = i;
					bestScore = -1;
				}
				else if ((bestScore >= 0) && (PortChoice.Score(ports[i]) < bestScore))
				{
					bestScore = PortChoice.Score(ports[i]);
					pick = i;
				}
			}
			if (portBox.Items.Count > 0)
				portBox.SelectedIndex = pick;
		}

		private void OnFirstShown(object sender, EventArgs e)
		{
			Shown -= OnFirstShown;
			RefreshPorts();
			TryOpenPort(true);
		}

		private void OnConnectClick(object sender, EventArgs e)
		{
			if (robot.IsOpen)
			{
				robot.Close();
				connectButton.Text = "Connect";
				identLabel.Text = "Disconnected";
				statusLink.Text = "Link down";
				return;
			}
			TryOpenPort(false);
		}

		private void TryOpenPort(bool autoStart)
		{
			PortChoice choice = portBox.SelectedItem as PortChoice;
			if (choice == null)
				return;
			if (!autoStart
				&& (choice.Caption.IndexOf("Robot407", StringComparison.OrdinalIgnoreCase) >= 0))
			{
				if (MessageBox.Show(this,
					"That looks like the F407 monitor VCP. Motion commands belong on Robot743 Com. Connect anyway?",
					"RoboSharpControl", MessageBoxButtons.YesNo, MessageBoxIcon.Warning) != DialogResult.Yes)
					return;
			}
			if (!autoStart
				&& PortChoice.IsCh340(choice)
				&& !string.Equals(choice.PortName, "COM20", StringComparison.OrdinalIgnoreCase))
			{
				if (MessageBox.Show(this,
					"That CH340 is not COM20 (MEG UART to the 743). Connect anyway?",
					"RoboSharpControl", MessageBoxButtons.YesNo, MessageBoxIcon.Warning) != DialogResult.Yes)
					return;
			}
			if (autoStart
				&& (choice.Caption.IndexOf("Robot407", StringComparison.OrdinalIgnoreCase) >= 0))
				return;
			try
			{
				robot.Open(choice.PortName);
				connectButton.Text = "Disconnect";
				settings.LastPort = choice.PortName;
				settings.Save();
				statusLink.Text = "Link " + choice.Caption;
				SendAxisSettings();
			}
			catch (Exception ex)
			{
				identLabel.Text = "Auto-connect failed";
				statusLink.Text = "Link down";
				if (!autoStart)
					MessageBox.Show(this, ex.Message, "Serial");
			}
		}

		private void OnModeChanged(object sender, EventArgs e)
		{
			if (!jointMode.Checked)
				robot.EnqueueLine("M211 S1");
			else
				robot.EnqueueLine("M211 S0");
		}

		private float GetJogStep()
		{
			return settingsPage.JogStepDeg;
		}

		private void OnHome(object sender, EventArgs e)
		{
			SendAxisSettings();
			robot.EnqueueLine("M211 S0");
			robot.EnqueueLine("G28 S1 X0 Y0 Z0");
			jointMode.Checked = true;
			SetProgrammedToHomeOffset('X');
			SetProgrammedToHomeOffset('Y');
			SetProgrammedToHomeOffset('Z');
		}

		private void OnHomeAxis(char letter)
		{
			SendAxisSettings();
			robot.EnqueueLine("M211 S0");
			robot.EnqueueLine("G28 S1 " + letter + "0");
			jointMode.Checked = true;
			SetProgrammedToHomeOffset(letter);
			Log("HOME " + letter);
		}

		private float HomeOffsetOf(char letter)
		{
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				if (axes[axisIndex].Letter == letter)
					return axes[axisIndex].HomeOffsetDeg;
			}
			return 0.0f;
		}

		/* Sliders / FK are machine degrees (switch = M216). G90 word is
		   home-relative; the 743 adds M216 to get the machine target. */
		private float JointWordFromMachine(char letter, float machineDeg)
		{
			return machineDeg - HomeOffsetOf(letter);
		}

		private void SetProgrammedToHomeOffset(char letter)
		{
			float hoff = HomeOffsetOf(letter);
			applyingFeedback = true;
			if (letter == 'X')
				j1.ValueDeg = hoff;
			else if (letter == 'Y')
				j2.ValueDeg = hoff;
			else if (letter == 'Z')
				j3.ValueDeg = hoff;
			else if (letter == 'A')
				j4.ValueDeg = hoff;
			applyingFeedback = false;
			UpdateViewFromSliders();
		}

		private void OnRapidHome(char letter)
		{
			float feedRate = 100.0f;
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				if (axes[axisIndex].Letter == letter)
					feedRate = axes[axisIndex].VelocityDegPerSec;
			}
			robot.EnqueueLine("M211 S0");
			robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
				"G0 {0}{1:0.###} F{2:0.###}", letter,
				JointWordFromMachine(letter, HomeOffsetOf(letter)), feedRate));
			jointMode.Checked = true;
			SetProgrammedToHomeOffset(letter);
			Log("G0 HOME " + letter);
		}

		private void OnGoHomeAll()
		{
			float f = RapidFeed();
			int axisIndex;
			settingsPage.StoreToConfig();
			robot.EnqueueLine("M211 S0");
			/* One G0 per axis: word 0 + M216 on the 743 is the switch. */
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
					"G0 {0}{1:0.###} F{2:0.###}",
					axes[axisIndex].Letter,
					JointWordFromMachine(axes[axisIndex].Letter, axes[axisIndex].HomeOffsetDeg),
					f));
			}
			jointMode.Checked = true;
			SetProgrammedToHomeOffset('X');
			SetProgrammedToHomeOffset('Y');
			SetProgrammedToHomeOffset('Z');
			SetProgrammedToHomeOffset('A');
			Log("G0 HOME ALL to home-offset (switch)");
		}

		private static float ErectWorldDeg(char letter)
		{
			if (letter == 'Y')
				return 90.0f; /* J2 shoulder/elbow: 90 deg erect */
			return 0.0f; /* J1 base, J3, wrist, B, C */
		}

		private void OnGoVertical()
		{
			settingsPage.StoreToConfig();
			float f = RapidFeed();
			StringBuilder line = new StringBuilder("G0");
			int axisIndex;
			float[] machine = new float[6];
			robot.EnqueueLine("M211 S0");
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				float machineDeg = ErectWorldDeg(axes[axisIndex].Letter);
				machine[axisIndex] = machineDeg;
				line.Append(' ');
				line.Append(axes[axisIndex].Letter);
				line.Append(JointWordFromMachine(axes[axisIndex].Letter, machineDeg)
					.ToString("0.###", CultureInfo.InvariantCulture));
			}
			line.Append(" F");
			line.Append(f.ToString("0.###", CultureInfo.InvariantCulture));
			robot.EnqueueLine(line.ToString());
			jointMode.Checked = true;
			applyingFeedback = true;
			j1.ValueDeg = machine[0];
			j2.ValueDeg = machine[1];
			j3.ValueDeg = machine[2];
			j4.ValueDeg = machine[3];
			applyingFeedback = false;
			UpdateViewFromSliders();
			Log("ERECT");
		}

		private float RapidFeed()
		{
			float f = axes[0].VelocityDegPerSec;
			if (f < 1.0f)
				f = 1.0f;
			return f;
		}

		private void OnJogAxis(char letter, int direction)
		{
			float step = settingsPage.JogStepDeg * (float)direction;
			float nowDeg;
			float f = feed.ValueDeg;
			jointMode.Checked = true;
			robot.EnqueueLine("M211 S0");
			if (f < 1.0f)
				f = 1.0f;
			applyingFeedback = true;
			if (letter == 'X')
				j1.ValueDeg = j1.ValueDeg + step;
			else if (letter == 'Y')
				j2.ValueDeg = j2.ValueDeg + step;
			else if (letter == 'Z')
				j3.ValueDeg = j3.ValueDeg + step;
			else if (letter == 'A')
				j4.ValueDeg = j4.ValueDeg + step;
			else
			{
				applyingFeedback = false;
				robot.EnqueueLine("G91");
				robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
					"G0 {0}{1:0.000} F{2:0.000}", letter, step, f));
				robot.EnqueueLine("G90");
				lastUserMove = DateTime.UtcNow;
				UpdateViewFromSliders();
				return;
			}
			applyingFeedback = false;
			nowDeg = ProgrammedDeg(letter);
			robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
				"G0 {0}{1:0.000} F{2:0.000}", letter,
				JointWordFromMachine(letter, nowDeg), f));
			lastUserMove = DateTime.UtcNow;
			UpdateViewFromSliders();
		}

		private float ProgrammedDeg(char letter)
		{
			if (letter == 'X')
				return j1.ValueDeg;
			if (letter == 'Y')
				return j2.ValueDeg;
			if (letter == 'Z')
				return j3.ValueDeg;
			if (letter == 'A')
				return j4.ValueDeg;
			return 0.0f;
		}

		private void OnEstop(object sender, EventArgs e)
		{
			StopGcodePlay(true);
		}

		private ArmKinematics.Pose CurrentPose()
		{
			ArmKinematics.Pose p;
			p.J1Deg = j1.ValueDeg;
			p.J2Deg = j2.ValueDeg;
			p.J3Deg = j3.ValueDeg;
			p.J4Deg = j4.ValueDeg;
			p.Grip = grip.ValueDeg;
			return p;
		}

		private void UpdateViewFromSliders()
		{
			if (applyingFeedback)
				return;
			ArmKinematics.Pose p = CurrentPose();
			view.Pose = p;
			ArmKinematics.StickFigure fig = ArmKinematics.Forward(p);
			if (!cartX.Focused)
				cartX.Value = ClampDec((decimal)fig.Wrist.X, cartX);
			if (!cartY.Focused)
				cartY.Value = ClampDec((decimal)fig.Wrist.Y, cartY);
			if (!cartZ.Focused)
				cartZ.Value = ClampDec((decimal)fig.Wrist.Z, cartZ);
		}

		private static decimal ClampDec(decimal v, NumericUpDown box)
		{
			if (v < box.Minimum)
				return box.Minimum;
			if (v > box.Maximum)
				return box.Maximum;
			return Math.Round(v, 1);
		}

		private void MaybeSendJoints(bool force)
		{
			if (applyingFeedback)
				return;
			if (!robot.IsOpen)
				return;
			if (!jointMode.Checked && !force)
				return;
			if (!force && (DateTime.UtcNow - lastJointSend).TotalMilliseconds < 150.0)
				return;
			lastJointSend = DateTime.UtcNow;
			SendCurrent();
		}

		private void MaybeSendOneJoint(char letter, bool force)
		{
			float nowDeg;
			float f;
			if (applyingFeedback)
				return;
			if (!robot.IsOpen)
				return;
			if (!jointMode.Checked && !force)
				return;
			if (!force && (DateTime.UtcNow - lastJointSend).TotalMilliseconds < 150.0)
				return;
			lastJointSend = DateTime.UtcNow;
			f = feed.ValueDeg;
			if (f < 1.0f)
				f = 1.0f;
			nowDeg = ProgrammedDeg(letter);
			robot.EnqueueLine("M211 S0");
			robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
				"G0 {0}{1:0.000} F{2:0.000}", letter,
				JointWordFromMachine(letter, nowDeg), f));
		}

		private void SendCurrent()
		{
			ArmKinematics.Pose p = CurrentPose();
			float f = feed.ValueDeg;
			if (f < 1.0f)
				f = 1.0f;
			if (jointMode.Checked)
			{
				robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
					"G0 X{0:0.000} Y{1:0.000} Z{2:0.000} A{3:0.000} F{4:0.000}",
					JointWordFromMachine('X', p.J1Deg),
					JointWordFromMachine('Y', p.J2Deg),
					JointWordFromMachine('Z', p.J3Deg),
					JointWordFromMachine('A', p.J4Deg), f));
			}
			else
			{
				robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
					"G0 X{0:0.000} Y{1:0.000} Z{2:0.000} F{3:0.000}",
					(float)cartX.Value, (float)cartY.Value, (float)cartZ.Value, f));
			}
		}

		private void OnGoXyz(object sender, EventArgs e)
		{
			cartMode.Checked = true;
			robot.EnqueueLine("M211 S1");
			SendCurrent();
			ArmKinematics.Pose p = CurrentPose();
			if (ArmKinematics.Inverse((float)cartX.Value, (float)cartY.Value, (float)cartZ.Value, p, out p))
			{
				applyingFeedback = true;
				j1.ValueDeg = p.J1Deg;
				j2.ValueDeg = p.J2Deg;
				j3.ValueDeg = p.J3Deg;
				applyingFeedback = false;
				view.Pose = CurrentPose();
			}
			else
				Log("IK unreachable");
		}

		private void OnSavePose(object sender, EventArgs e)
		{
			NamedPose item;
			item.Name = "P" + (sequence.Count + 1).ToString();
			item.Pose = CurrentPose();
			item.Feed = feed.ValueDeg;
			sequence.Add(item);
			poseList.Items.Add(item);
			SaveSequence();
		}

		private void OnAppendLineFromPoses(object sender, EventArgs e)
		{
			NamedPose poseA;
			NamedPose poseB;
			if (!TryPickLinePoses(out poseA, out poseB))
			{
				Log("Line A→B: save or select two poses");
				return;
			}
			AppendStraightLineGcode(poseA, poseB);
		}

		private bool TryPickLinePoses(out NamedPose poseA, out NamedPose poseB)
		{
			int[] picked = SelectedPoseOrder();
			poseA = default(NamedPose);
			poseB = default(NamedPose);
			if (picked.Length == 2)
			{
				poseA = sequence[picked[0]];
				poseB = sequence[picked[1]];
				return true;
			}
			if (sequence.Count < 2)
				return false;
			poseA = sequence[sequence.Count - 2];
			poseB = sequence[sequence.Count - 1];
			return true;
		}

		private int[] SelectedPoseOrder()
		{
			List<int> order = new List<int>();
			int selIndex;
			for (selIndex = 0; selIndex < poseList.SelectedIndices.Count; selIndex++)
				order.Add(poseList.SelectedIndices[selIndex]);
			order.Sort();
			return order.ToArray();
		}

		private void AppendStraightLineGcode(NamedPose poseA, NamedPose poseB)
		{
			ArmKinematics.StickFigure figA = ArmKinematics.Forward(poseA.Pose);
			ArmKinematics.StickFigure figB = ArmKinematics.Forward(poseB.Pose);
			ArmKinematics.Point3 startMm = figA.Wrist;
			ArmKinematics.Point3 endMm = figB.Wrist;
			float feedRate = feed.ValueDeg;
			float dx = endMm.X - startMm.X;
			float dy = endMm.Y - startMm.Y;
			float dz = endMm.Z - startMm.Z;
			float lenMm = (float)Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
			StringBuilder block = new StringBuilder();
			if (feedRate < 1.0f)
				feedRate = 1.0f;
			if ((gcodeBox.TextLength > 0) && !gcodeBox.Text.EndsWith("\n"))
				block.AppendLine();
			block.Append("; straight line ");
			block.Append(poseA.Name);
			block.Append(" -> ");
			block.Append(poseB.Name);
			block.Append("  len ");
			block.Append(lenMm.ToString("0.0", CultureInfo.InvariantCulture));
			block.AppendLine(" mm (forearm end)");
			block.AppendLine("M211 S1");
			block.AppendLine("G90");
			block.AppendLine(FormatCartG0(startMm, feedRate));
			block.AppendLine(FormatCartG0(endMm, feedRate));
			gcodeBox.AppendText(block.ToString());
			gcodeBox.SelectionStart = gcodeBox.TextLength;
			gcodeBox.ScrollToCaret();
			SaveGcode();
			Log("Line A→B appended " + poseA.Name + " -> " + poseB.Name
				+ "  " + lenMm.ToString("0.0", CultureInfo.InvariantCulture) + " mm");
		}

		private static string FormatCartG0(ArmKinematics.Point3 mm, float feedRate)
		{
			return string.Format(CultureInfo.InvariantCulture,
				"G0 X{0:0.000} Y{1:0.000} Z{2:0.000} F{3:0.000}",
				mm.X, mm.Y, mm.Z, feedRate);
		}

		private void OnDeletePose(object sender, EventArgs e)
		{
			int idx = poseList.SelectedIndex;
			if (idx < 0)
				return;
			sequence.RemoveAt(idx);
			poseList.Items.RemoveAt(idx);
			SaveSequence();
		}

		private void ApplySelectedPose(bool send)
		{
			int idx = poseList.SelectedIndex;
			if (idx < 0)
				return;
			NamedPose item = sequence[idx];
			applyingFeedback = true;
			j1.ValueDeg = item.Pose.J1Deg;
			j2.ValueDeg = item.Pose.J2Deg;
			j3.ValueDeg = item.Pose.J3Deg;
			j4.ValueDeg = item.Pose.J4Deg;
			grip.ValueDeg = item.Pose.Grip;
			feed.ValueDeg = item.Feed;
			applyingFeedback = false;
			UpdateViewFromSliders();
			if (send)
			{
				jointMode.Checked = true;
				robot.EnqueueLine("M211 S0");
				SendCurrent();
			}
		}

		private void OnPlay(object sender, EventArgs e)
		{
			if (playIndex >= 0)
				return;
			if (!robot.IsOpen)
			{
				Log("G-code Play: not connected");
				return;
			}
			if (BuildGcodePlay() == 0)
			{
				Log("G-code Play: no commands");
				return;
			}
			gcodeBox.ReadOnly = true;
			if (gcodeRunButton != null)
				gcodeRunButton.Enabled = false;
			playIndex = 0;
			playSentAt = DateTime.MinValue;
			HighlightGcodeRawLine(gcodePlayRawIndex[0]);
			playTimer.Start();
			Log("G-code Run " + gcodePlayWords.Length.ToString(CultureInfo.InvariantCulture) + " lines");
		}

		private void OnStopPlay(object sender, EventArgs e)
		{
			StopGcodePlay(true);
		}

		private void StopGcodePlay(bool abortMotion)
		{
			playTimer.Stop();
			playIndex = -1;
			if (gcodeBox != null)
				gcodeBox.ReadOnly = false;
			if (gcodeRunButton != null)
				gcodeRunButton.Enabled = true;
			ClearGcodeHighlight();
			ColorizeGcode();
			if (abortMotion)
				robot.Abort();
		}

		private int BuildGcodePlay()
		{
			List<string> words = new List<string>();
			List<int> rawAt = new List<int>();
			string[] raw = gcodeBox.Lines;
			int lineIndex;
			for (lineIndex = 0; lineIndex < raw.Length; lineIndex++)
			{
				string line = StripGcodeComment(raw[lineIndex]);
				if (line.Length == 0)
					continue;
				words.Add(line);
				rawAt.Add(lineIndex);
			}
			gcodePlayWords = words.ToArray();
			gcodePlayRawIndex = rawAt.ToArray();
			return gcodePlayWords.Length;
		}

		private static string StripGcodeComment(string rawLine)
		{
			int commentAt;
			if (string.IsNullOrEmpty(rawLine))
				return "";
			commentAt = rawLine.IndexOf(';');
			if (commentAt >= 0)
				rawLine = rawLine.Substring(0, commentAt);
			rawLine = rawLine.Trim();
			if (rawLine.StartsWith("(", StringComparison.Ordinal) &&
				rawLine.EndsWith(")", StringComparison.Ordinal))
				return "";
			return rawLine;
		}

		private void OnGcodeTextChanged(object sender, EventArgs e)
		{
			if (gcodeColoring)
				return;
			ColorizeGcode();
		}

		private void ColorizeGcode()
		{
			int caret;
			int selLen;
			int pos;
			string text;
			if ((gcodeBox == null) || gcodeColoring)
				return;
			gcodeColoring = true;
			caret = gcodeBox.SelectionStart;
			selLen = gcodeBox.SelectionLength;
			text = gcodeBox.Text;
			gcodeBox.SelectAll();
			gcodeBox.SelectionColor = Color.FromArgb(230, 230, 230);
			gcodeBox.SelectionBackColor = Color.Black;
			pos = 0;
			while (pos < text.Length)
			{
				char ch = text[pos];
				int endAt;
				Color ink;
				if (ch == ';')
				{
					endAt = text.IndexOf('\n', pos);
					if (endAt < 0)
						endAt = text.Length;
					gcodeBox.Select(pos, endAt - pos);
					gcodeBox.SelectionColor = Color.FromArgb(110, 190, 110);
					pos = endAt;
					continue;
				}
				if (!GcodeWordStartsHere(text, pos) || !char.IsLetter(ch))
				{
					pos++;
					continue;
				}
				endAt = GcodeWordEnd(text, pos);
				if ((ch == 'G') || (ch == 'g'))
					ink = Color.FromArgb(80, 210, 255);
				else if ((ch == 'M') || (ch == 'm'))
					ink = Color.FromArgb(255, 170, 80);
				else if (IsGcodeAxisLetter(ch))
					ink = Color.FromArgb(180, 230, 120);
				else
					ink = Color.FromArgb(230, 230, 230);
				gcodeBox.Select(pos, endAt - pos);
				gcodeBox.SelectionColor = ink;
				pos = endAt;
			}
			if (caret > gcodeBox.TextLength)
				caret = gcodeBox.TextLength;
			gcodeBox.Select(caret, selLen);
			gcodeColoring = false;
		}

		private static bool GcodeWordStartsHere(string text, int pos)
		{
			char prev;
			if (pos <= 0)
				return true;
			prev = text[pos - 1];
			return char.IsWhiteSpace(prev);
		}

		private static int GcodeWordEnd(string text, int pos)
		{
			int endAt = pos + 1;
			while (endAt < text.Length)
			{
				char ch = text[endAt];
				if (char.IsLetterOrDigit(ch) || (ch == '.') || (ch == '-') || (ch == '+'))
				{
					endAt++;
					continue;
				}
				break;
			}
			return endAt;
		}

		private static bool IsGcodeAxisLetter(char ch)
		{
			char up = char.ToUpperInvariant(ch);
			return (up == 'X') || (up == 'Y') || (up == 'Z') ||
				(up == 'A') || (up == 'B') || (up == 'C') ||
				(up == 'F') || (up == 'S') || (up == 'P');
		}

		private void HighlightGcodeRawLine(int rawLine)
		{
			int start;
			int length;
			string[] raw;
			ClearGcodeHighlight();
			if ((gcodeBox == null) || (rawLine < 0))
				return;
			raw = gcodeBox.Lines;
			if (rawLine >= raw.Length)
				return;
			start = gcodeBox.GetFirstCharIndexFromLine(rawLine);
			if (start < 0)
				return;
			length = raw[rawLine].Length;
			if (length < 1)
				length = 1;
			gcodeBox.Select(start, length);
			gcodeBox.SelectionBackColor = Color.FromArgb(255, 220, 120);
			gcodeBox.ScrollToCaret();
		}

		private void ClearGcodeHighlight()
		{
			if (gcodeBox == null)
				return;
			int mark = gcodeBox.SelectionStart;
			gcodeBox.SelectAll();
			gcodeBox.SelectionBackColor = gcodeBox.BackColor;
			gcodeBox.Select(mark, 0);
		}

		private void OnPlayTick(object sender, EventArgs e)
		{
			try
			{
				OnPlayTickCore();
			}
			catch (Exception ex)
			{
				CloseLog.Write("OnPlayTick", ex);
			}
		}

		private void OnPlayTickCore()
		{
			if ((gcodePlayWords == null) || (playIndex < 0) ||
				(playIndex >= gcodePlayWords.Length))
			{
				StopGcodePlay(false);
				statusQueue.Text = "G-code done";
				return;
			}
			if (robot.IsBusy)
				return;
			HighlightGcodeRawLine(gcodePlayRawIndex[playIndex]);
			robot.EnqueueLine(gcodePlayWords[playIndex]);
			playSentAt = DateTime.UtcNow;
			playIndex++;
		}

		private void OnPumpTick(object sender, EventArgs e)
		{
			try
			{
				robot.Pump();
				if ((playIndex >= 0) && (gcodePlayWords != null))
					statusQueue.Text = "G-code " + playIndex.ToString(CultureInfo.InvariantCulture)
						+ "/" + gcodePlayWords.Length.ToString(CultureInfo.InvariantCulture)
						+ " Q " + robot.QueuedCount.ToString(CultureInfo.InvariantCulture);
				else
					statusQueue.Text = robot.IsOpen
						? ("Q " + robot.QueuedCount.ToString() + (robot.IsBusy ? " busy" : " idle"))
						: "Q —";
				File.WriteAllText(Path.Combine(Path.GetTempPath(), "RoboSharpControl.heartbeat"),
					DateTime.UtcNow.ToString("o", CultureInfo.InvariantCulture));
			}
			catch (Exception ex)
			{
				CloseLog.Write("OnPumpTick", ex);
			}
		}

		private void SafeInvoke(Action action)
		{
			if (IsDisposed)
				return;
			try
			{
				BeginInvoke(new Action(delegate
				{
					try
					{
						action();
					}
					catch (Exception ex)
					{
						CloseLog.Write("UI invoke", ex);
					}
				}));
			}
			catch (Exception ex)
			{
				CloseLog.Write("BeginInvoke", ex);
			}
		}

		private void OnRobotLine(string line)
		{
			SafeInvoke(delegate { Log(line); });
		}

		private void OnRobotStatus(string text)
		{
			SafeInvoke(delegate
			{
				if (text.StartsWith(">Hy:"))
					identLabel.Text = text;
				Log(text);
			});
		}

		private void OnRobotPosition(ArmKinematics.Pose pose)
		{
			SafeInvoke(delegate
			{
				j1.SetLiveDeg(pose.J1Deg);
				j2.SetLiveDeg(pose.J2Deg);
				j3.SetLiveDeg(pose.J3Deg);
				j4.SetLiveDeg(pose.J4Deg);
				if (playIndex >= 0)
					return;
				if ((DateTime.UtcNow - lastUserMove).TotalMilliseconds < 900.0)
					return;
				applyingFeedback = true;
				j1.ValueDeg = pose.J1Deg;
				j2.ValueDeg = pose.J2Deg;
				j3.ValueDeg = pose.J3Deg;
				j4.ValueDeg = pose.J4Deg;
				applyingFeedback = false;
				view.Pose = CurrentPose();
			});
		}

		private void Log(string text)
		{
			if (!string.IsNullOrEmpty(text) && text.StartsWith(">PO:", StringComparison.Ordinal))
				return;
			LogColored(text, ColorForLogLine(text));
		}

		private static Color ColorForLogLine(string text)
		{
			if (string.IsNullOrEmpty(text))
				return Color.White;
			if (text.StartsWith("TX ", StringComparison.OrdinalIgnoreCase)
				|| text.IndexOf("error", StringComparison.OrdinalIgnoreCase) >= 0
				|| text.StartsWith("IK ", StringComparison.Ordinal))
				return Color.FromArgb(255, 96, 96);
			if (text.StartsWith(">Hy:", StringComparison.Ordinal))
				return Color.FromArgb(255, 210, 80);
			if (text.StartsWith(">PO:", StringComparison.Ordinal))
				return Color.FromArgb(120, 220, 140);
			if (text.StartsWith("> ", StringComparison.Ordinal)
				&& (text.Length > 3)
				&& ((text[2] == 'G') || (text[2] == 'M') || (text[2] == 'T')))
				return Color.FromArgb(80, 210, 255);
			if (text.StartsWith("Opened", StringComparison.Ordinal)
				|| text.StartsWith("Closed", StringComparison.Ordinal)
				|| text.StartsWith("Link", StringComparison.Ordinal))
				return Color.FromArgb(170, 180, 190);
			if (text.StartsWith(">", StringComparison.Ordinal))
				return Color.FromArgb(160, 230, 255);
			return Color.FromArgb(230, 230, 230);
		}

		private void LogColored(string text, Color color)
		{
			if (logBox.TextLength > 80000)
				logBox.Clear();
			logBox.SelectionStart = logBox.TextLength;
			logBox.SelectionLength = 0;
			logBox.SelectionColor = color;
			logBox.SelectionFont = logFont;
			logBox.AppendText(text + Environment.NewLine);
			logBox.SelectionStart = logBox.TextLength;
			logBox.ScrollToCaret();
		}

		private void LoadSequence()
		{
			if (!File.Exists(sequencePath))
				return;
			string[] lines = File.ReadAllLines(sequencePath);
			int i;
			for (i = 0; i < lines.Length; i++)
			{
				string[] p = lines[i].Split(',');
				if (p.Length < 6)
					continue;
				NamedPose item;
				item.Name = p[0];
				item.Pose.J1Deg = ParseF(p[1]);
				item.Pose.J2Deg = ParseF(p[2]);
				item.Pose.J3Deg = ParseF(p[3]);
				item.Pose.J4Deg = ParseF(p[4]);
				item.Pose.Grip = ParseF(p[5]);
				item.Feed = (p.Length > 6) ? ParseF(p[6]) : 40.0f;
				sequence.Add(item);
				poseList.Items.Add(item);
			}
		}

		private static string DefaultGcode()
		{
			return
				"; Home first. Cartesian mm = straight line. Joint G0 is an arc." + Environment.NewLine +
				"; Comments start with ; and are not sent." + Environment.NewLine +
				"M211 S1" + Environment.NewLine +
				"G90" + Environment.NewLine +
				"G0 X0 Y250 Z0 F30" + Environment.NewLine +
				"G0 X80 Y250 Z0 F30" + Environment.NewLine +
				"M211 S0" + Environment.NewLine;
		}

		private void LoadGcode()
		{
			if (File.Exists(gcodePath))
				gcodeBox.Text = File.ReadAllText(gcodePath);
			else
				gcodeBox.Text = DefaultGcode();
			ColorizeGcode();
		}

		private void SaveGcode()
		{
			if (gcodeBox == null)
				return;
			File.WriteAllText(gcodePath, gcodeBox.Text);
		}

		private void OnSaveGcodeFile(object sender, EventArgs e)
		{
			SaveFileDialog dlg = new SaveFileDialog();
			dlg.Title = "Save G-code";
			dlg.Filter = "G-code (*.gcode;*.nc;*.txt)|*.gcode;*.nc;*.txt|All files (*.*)|*.*";
			dlg.DefaultExt = "gcode";
			dlg.FileName = Path.GetFileName(lastGcodeFile);
			dlg.InitialDirectory = Path.GetDirectoryName(lastGcodeFile);
			if (dlg.ShowDialog(this) != DialogResult.OK)
				return;
			File.WriteAllText(dlg.FileName, gcodeBox.Text);
			lastGcodeFile = dlg.FileName;
			SaveGcode();
			Log("G-code saved " + dlg.FileName);
		}

		private void OnLoadGcodeFile(object sender, EventArgs e)
		{
			OpenFileDialog dlg = new OpenFileDialog();
			dlg.Title = "Load G-code";
			dlg.Filter = "G-code (*.gcode;*.nc;*.txt)|*.gcode;*.nc;*.txt|All files (*.*)|*.*";
			dlg.FileName = Path.GetFileName(lastGcodeFile);
			dlg.InitialDirectory = Path.GetDirectoryName(lastGcodeFile);
			if (dlg.ShowDialog(this) != DialogResult.OK)
				return;
			gcodeBox.Text = File.ReadAllText(dlg.FileName);
			lastGcodeFile = dlg.FileName;
			ColorizeGcode();
			SaveGcode();
			Log("G-code loaded " + dlg.FileName);
		}

		private void SaveSequence()
		{
			StringBuilder sb = new StringBuilder();
			int i;
			for (i = 0; i < sequence.Count; i++)
			{
				NamedPose item = sequence[i];
				sb.AppendFormat(CultureInfo.InvariantCulture,
					"{0},{1:0.000},{2:0.000},{3:0.000},{4:0.000},{5:0.000},{6:0.000}\n",
					item.Name, item.Pose.J1Deg, item.Pose.J2Deg, item.Pose.J3Deg,
					item.Pose.J4Deg, item.Pose.Grip, item.Feed);
			}
			File.WriteAllText(sequencePath, sb.ToString());
		}

		private static float ParseF(string s)
		{
			float v;
			float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out v);
			return v;
		}

		protected override void OnFormClosed(FormClosedEventArgs e)
		{
			CloseLog.Write("OnFormClosed reason=" + e.CloseReason.ToString(), null);
			try
			{
				settings.PlayDwellSec = (float)dwellBox.Value;
				settings.Save();
				SaveGcode();
				if (settingsPage != null)
				{
					settingsPage.StoreToConfig();
					AxisConfig.Save(axes);
				}
			}
			catch (Exception ex)
			{
				CloseLog.Write("OnFormClosed settings", ex);
			}
			if (playTimer != null)
				playTimer.Stop();
			if (pumpTimer != null)
				pumpTimer.Stop();
			try
			{
				robot.Dispose();
			}
			catch (Exception ex)
			{
				CloseLog.Write("OnFormClosed robot.Dispose", ex);
			}
			base.OnFormClosed(e);
		}
	}
}
