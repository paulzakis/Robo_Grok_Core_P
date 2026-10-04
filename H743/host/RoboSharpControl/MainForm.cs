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
		private JointSlider j5;
		private JointSlider j6;
		private JointSlider grip;
		private JointSlider feed;
		private NumericUpDown cartX;
		private NumericUpDown cartY;
		private NumericUpDown cartZ;
		private NumericUpDown dwellBox;
		private RadioButton jointMode;
		private RadioButton cartMode;
		private RichTextBox poseBox;
		private bool poseColoring;
		private int poseMarkStart;
		private int poseMarkLen;
		private RichTextBox gcodeBox;
		private Button gcodeRunButton;
		private Button gcodeStopButton;
		private Button posePlayButton;
		private bool gcodeColoring;
		private bool gcodeHostPaused;
		private bool gcodeWaitHome;
		private int gcodeHlStart = -1;
		private int gcodeHlLen;
		private ToolTip tips;
		private RichTextBox logBox;
		private Font logFont;
		private ToolStripStatusLabel statusLink;
		private ToolStripStatusLabel statusQueue;
		private Panel teachPage;
		private SettingsPage settingsPage;
		private CameraPage cameraPage;
		private Button movementTabButton;
		private Button settingsTabButton;
		private Button cameraTabButton;
		private bool sweepOnStart;
		private Label[] pulse743;
		private Label[] pulse407;
		private Label[] pulseErr;
		private Label[] pulsePwm;
		private Label pulseFoot;
		private Timer pumpTimer;
		private System.Threading.Timer pumpThread;
		private Timer playTimer;
		private int playIndex = -1;
		private int posePlayIndex = -1;
		private readonly List<NamedPose> linePlay = new List<NamedPose>();
		private int linePlayIndex = -1;
		private string lastPoseFile;
		private string lastSettingsFile;
		private string[] gcodePlayWords;
		private int[] gcodePlayRawIndex;
		private DateTime playSentAt;
		private bool applyingFeedback;
		private DateTime lastUserMove;
		private DateTime lastJointSend;
		private readonly string segLogPath = Path.Combine(Path.GetTempPath(), "RoboSharpSeg.log");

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

		public MainForm(string[] args)
		{
			sweepOnStart = HasSweepArg(args);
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
			lastPoseFile = sequencePath;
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
			/* DirectShow can stop the UI timer. This thread keeps the link and the heartbeat. */
			pumpThread = new System.Threading.Timer(OnPumpThread, null, 80, 80);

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
			SaveSplitterDistances();
			SaveGcode();
			settings.Save();
			if (cameraPage != null)
				cameraPage.StopVideo();
			CloseLog.WriteClosing(e.CloseReason, true, false);
			base.OnFormClosing(e);
		}

		protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
		{
			RichTextBox box;
			if (keyData != Keys.Delete)
				return base.ProcessCmdKey(ref msg, keyData);
			box = ActiveControl as RichTextBox;
			if ((box == null) || box.ReadOnly || !box.Enabled)
				return base.ProcessCmdKey(ref msg, keyData);
			if (box.SelectionLength > 0)
				box.SelectedText = "";
			else if (box.SelectionStart < box.TextLength)
			{
				int start = box.SelectionStart;
				box.Select(start, 1);
				box.SelectedText = "";
				box.SelectionStart = start;
			}
			return true;
		}

		private void ApplySavedBounds()
		{
			Rectangle work = Screen.PrimaryScreen.WorkingArea;
			StartPosition = FormStartPosition.Manual;
			if ((settings.WindowW >= MinimumSize.Width) &&
				(settings.WindowH >= MinimumSize.Height) &&
				(settings.WindowX != int.MinValue))
			{
				Rectangle box = new Rectangle(settings.WindowX, settings.WindowY,
					settings.WindowW, settings.WindowH);
				if (BoundsOnScreen(box))
					work = box;
			}
			Bounds = work;
			WindowState = FormWindowState.Maximized;
		}

		private void SaveWindowBounds()
		{
			Rectangle box = (WindowState == FormWindowState.Normal) ? Bounds : RestoreBounds;
			settings.WindowX = box.X;
			settings.WindowY = box.Y;
			settings.WindowW = box.Width;
			settings.WindowH = box.Height;
			settings.WindowMaximized = 1;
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
			tips = new ToolTip();
			tips.AutoPopDelay = 12000;
			tips.InitialDelay = 400;
			tips.ReshowDelay = 200;
			tips.OwnerDraw = true;
			tips.Active = Control.IsKeyLocked(Keys.CapsLock); /* tips only while Caps Lock is on */
			capsTips = tips.Active;
			tips.Popup += OnTipPopup;
			tips.Draw += OnTipDraw;
			KeyPreview = true;
			Panel top = MakePanel(DockStyle.Top, 64, Color.FromArgb(28, 48, 66));
			portBox = new ComboBox();
			portBox.DropDownStyle = ComboBoxStyle.DropDownList;
			portBox.Font = UiStyle.Face;
			portBox.Width = 320;
			portBox.Location = new Point(12, 14);
			portBox.DropDown += OnPortDropDown;
			Tip(portBox, "COM port list. Opening this box scans the ports again.");
			Button refresh = MakeButton("Refresh", 340, 12, 120);
			refresh.Click += delegate { RefreshPorts(); };
			Tip(refresh, "Rescan COM ports. Prefer Robot743 / COM20 MEG.");
			connectButton = MakeButton("Connect", 468, 12, 140);
			connectButton.Click += OnConnectClick;
			Tip(connectButton, "Open or close the 743 USB serial port.");
			Button ping = MakeButton("Ping", 616, 12, 90);
			ping.Click += delegate { robot.Ping(); };
			Tip(ping, "Send a ping and show the 743 ident line.");
			identLabel = new Label();
			identLabel.ForeColor = Color.White;
			identLabel.Font = UiStyle.Face;
			identLabel.AutoSize = false;
			identLabel.Location = new Point(716, 16);
			identLabel.Size = new Size(480, 32);
			identLabel.AutoEllipsis = true;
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
			j5 = new JointSlider("J5 B", -180.0f, 180.0f, 0.0f, true);
			j6 = new JointSlider("J6 C", -180.0f, 180.0f, 0.0f, true);
			grip = new JointSlider("Gripper", 0.0f, 90.0f, 0.0f);
			feed = new JointSlider("Feed F", 5.0f, 200.0f, 40.0f);
			HookSlider(j1, 'X');
			HookSlider(j2, 'Y');
			HookSlider(j3, 'Z');
			HookSlider(j4, 'A');
			HookSlider(j5, 'B');
			HookSlider(j6, 'C');
			j1.HomeClicked += delegate { OnHomeAxis('X'); };
			j2.HomeClicked += delegate { OnHomeAxis('Y'); };
			j3.HomeClicked += delegate { OnHomeAxis('Z'); };
			j4.HomeClicked += delegate { OnHomeAxis('A'); };
			j5.HomeClicked += delegate { OnHomeAxis('B'); };
			j6.HomeClicked += delegate { OnHomeAxis('C'); };
			j5.StepSource = GetJogStep;
			j6.StepSource = GetJogStep;
			feed.StepSource = GetJogStep;
			InstallJointJogTips();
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
			Tip(goCart, "Cartesian G0 to X Y Z mm (M211 S1). Straight line in world millimetres.");
			xyz.Controls.Add(goCart);

			Panel buttons = new Panel();
			buttons.Height = 198;
			buttons.Dock = DockStyle.Top;
			Button g28 = MakeButton("G28", 8, 8, 100);
			g28.Click += OnHome;
			Tip(g28, "Home selected axes (G28). Blocks later G-code until finished.");
			Button erect = MakeButton("ERECT", 380, 8, 120);
			erect.BackColor = Color.FromArgb(180, 220, 140);
			erect.Click += delegate { OnGoVertical(); };
			Tip(erect, "Move to erect pose at 40 deg/s: J1=0, J2=90, J3=0, J4=0 (world).");
			Button save = MakeButton("Save pose", 116, 8, 140);
			save.Click += OnSavePose;
			Tip(save, "Append the current joint angles as a new point line.");
			Button del = MakeButton("Delete", 264, 8, 110);
			del.UseMnemonic = false;
			del.Click += OnDeletePose;
			Tip(del, "Delete the selected point line(s) from the editor.");
			Button pause = MakeButton("M0 pause", 8, 54, 140);
			pause.Click += delegate { robot.EnqueueLine("M0"); };
			Tip(pause, "M0: pause the 743 program. Use Resume 0x01 to continue.");
			Button resume = MakeButton("Resume 0x01", 156, 54, 160);
			resume.Click += OnResumeGcode;
			Tip(resume, "Resume after M0 (0x01). Continues G-code RUN if it is paused.");
			Button abort = MakeButton("ESTOP 0x08", 8, 100, 160);
			abort.BackColor = Color.FromArgb(176, 52, 42);
			abort.ForeColor = Color.White;
			abort.FlatStyle = FlatStyle.Flat;
			abort.Click += OnEstop;
			Tip(abort, "Emergency stop (0x08). Clears the queue and aborts motion.");
			Button lineAb = MakeButton("Line A→B", 380, 100, 160);
			lineAb.BackColor = Color.FromArgb(180, 210, 255);
			lineAb.Click += OnAppendLineFromPoses;
			Tip(lineAb, "Append Cartesian G0s plus M0 after each move. Resume 0x01 to continue.");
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
			Button hSeq = MakeButton("H2>H3>H1>ERECT", 8, 148, 520);
			hSeq.BackColor = Color.FromArgb(180, 220, 140);
			hSeq.Click += OnHome231Erect;
			Tip(hSeq, "Home shoulder (Y), then elbow (Z), then base (X). Each G28 finishes before the next. Then ERECT at 40 deg/s.");
			buttons.Controls.Add(hSeq);
			buttons.Controls.Add(g28);
			buttons.Controls.Add(erect);
			buttons.Controls.Add(save);
			buttons.Controls.Add(del);
			buttons.Controls.Add(pause);
			buttons.Controls.Add(resume);
			buttons.Controls.Add(abort);
			buttons.Controls.Add(lineAb);
			buttons.Controls.Add(dwellLab);
			buttons.Controls.Add(dwellBox);

			poseBox = new RichTextBox();
			poseBox.Dock = DockStyle.Fill;
			poseBox.Font = UiStyle.Mono;
			poseBox.DetectUrls = false;
			poseBox.WordWrap = false;
			poseBox.AcceptsTab = true;
			poseBox.ShortcutsEnabled = true;
			poseBox.HideSelection = false;
			poseBox.ScrollBars = RichTextBoxScrollBars.Both;
			poseBox.BorderStyle = BorderStyle.None;
			poseBox.HideSelection = false;
			poseBox.BackColor = Color.Black;
			poseBox.ForeColor = Color.FromArgb(230, 230, 230);
			poseBox.TextChanged += OnPoseTextChanged;
			poseBox.SelectionChanged += delegate { RememberPoseMark(); };
			poseBox.MouseUp += delegate { RememberPoseMark(); };
			poseBox.MouseDoubleClick += delegate { ApplySelectedPose(true); };

			Panel poseHost = new Panel();
			poseHost.Dock = DockStyle.Fill;
			poseHost.BackColor = Color.FromArgb(18, 22, 28);
			Panel poseBar = new Panel();
			poseBar.Dock = DockStyle.Top;
			poseBar.Height = 96;
			poseBar.BackColor = Color.FromArgb(18, 22, 28);
			posePlayButton = MakeButton("Play", 6, 4, 80);
			posePlayButton.BackColor = Color.FromArgb(32, 150, 72);
			posePlayButton.ForeColor = Color.White;
			posePlayButton.FlatStyle = FlatStyle.Flat;
			posePlayButton.Click += OnPlayPoses;
			Tip(posePlayButton, "Play saved points in order. Each G0 finishes (G4) before the next. Dwell s after each point.");
			Button poseStop = MakeButton("Stop", 90, 4, 80);
			poseStop.BackColor = Color.FromArgb(176, 52, 42);
			poseStop.ForeColor = Color.White;
			poseStop.FlatStyle = FlatStyle.Flat;
			poseStop.Click += OnStopPoses;
			Tip(poseStop, "Stop point-to-point play and abort motion.");
			Button poseSave = MakeButton("Save", 174, 4, 80);
			poseSave.ForeColor = Color.White;
			poseSave.BackColor = Color.FromArgb(50, 70, 96);
			poseSave.FlatStyle = FlatStyle.Flat;
			poseSave.Click += OnSavePoseFile;
			Tip(poseSave, "Save the point editor to a file.");
			Button poseLoad = MakeButton("Load", 258, 4, 80);
			poseLoad.ForeColor = Color.White;
			poseLoad.BackColor = Color.FromArgb(50, 70, 96);
			poseLoad.FlatStyle = FlatStyle.Flat;
			poseLoad.Click += OnLoadPoseFile;
			Tip(poseLoad, "Load a point file into the editor.");
			Button goPoint = MakeButton(">>Point", 6, 48, 140);
			goPoint.BackColor = Color.FromArgb(32, 150, 72);
			goPoint.ForeColor = Color.White;
			goPoint.FlatStyle = FlatStyle.Flat;
			goPoint.Click += OnGoPoint;
			Tip(goPoint, "G90 joint move to the J1–J4 angles on the selected point line.");
			Button goPtsLine = MakeButton(">>Line", 150, 48, 140);
			goPtsLine.BackColor = Color.FromArgb(32, 150, 72);
			goPtsLine.ForeColor = Color.White;
			goPtsLine.FlatStyle = FlatStyle.Flat;
			goPtsLine.Click += OnGoPointLine;
			Tip(goPtsLine, "Point-editor >>Line: click P1, or drag across P1 and P2 (partial lines are enough). Not the G-code >>Line.");
			Button pToGcode = MakeButton("P>Gcode", 294, 48, 160);
			pToGcode.BackColor = Color.FromArgb(180, 210, 255);
			pToGcode.FlatStyle = FlatStyle.Flat;
			pToGcode.Click += OnPointToGcode;
			Tip(pToGcode, "Append G90 G0 X Y Z F S1 for this point (Cartesian mm on the G0 line, no M211).");
			poseBar.Controls.Add(posePlayButton);
			poseBar.Controls.Add(poseStop);
			poseBar.Controls.Add(poseSave);
			poseBar.Controls.Add(poseLoad);
			poseBar.Controls.Add(goPoint);
			poseBar.Controls.Add(goPtsLine);
			poseBar.Controls.Add(pToGcode);
			poseHost.Controls.Add(poseBox);
			poseHost.Controls.Add(poseBar);

			Panel pulseHost = BuildPulsePanel();
			Panel sliderHost = new Panel();
			sliderHost.Dock = DockStyle.Fill;
			sliderHost.BackColor = left.BackColor;
			FlowLayoutPanel jointColumn = new FlowLayoutPanel();
			jointColumn.Dock = DockStyle.Fill;
			jointColumn.FlowDirection = FlowDirection.TopDown;
			jointColumn.WrapContents = false;
			jointColumn.AutoScroll = true;
			jointColumn.BackColor = left.BackColor;
			AddJointRow(jointColumn, man);
			AddJointRow(jointColumn, j1);
			AddJointRow(jointColumn, j2);
			AddJointRow(jointColumn, j3);
			AddJointRow(jointColumn, j4);
			AddJointRow(jointColumn, j5);
			AddJointRow(jointColumn, j6);
			AddJointRow(jointColumn, grip);
			AddJointRow(jointColumn, feed);
			AddJointRow(jointColumn, modeRow);
			AddJointRow(jointColumn, xyz);
			AddJointRow(jointColumn, buttons);
			jointColumn.Resize += delegate { FitJointRows(jointColumn); };
			sliderHost.Controls.Add(jointColumn);
			SplitContainer leftSplit = new SplitContainer();
			leftSplit.Orientation = Orientation.Horizontal;
			leftSplit.Size = new Size(640, 900);
			leftSplit.SplitterWidth = 8;
			leftSplit.Panel1MinSize = 180;
			leftSplit.Panel2MinSize = 160;
			leftSplit.SplitterDistance = 560;
			leftSplit.Dock = DockStyle.Fill;
			leftSplit.BackColor = Color.FromArgb(40, 52, 66);
			leftSplit.Panel1.Controls.Add(sliderHost);
			leftSplit.Panel2.Controls.Add(pulseHost);
			left.Controls.Add(leftSplit);

			Panel logHost = MakePanel(DockStyle.Bottom, 160, Color.FromArgb(18, 22, 28));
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
			logHost.Controls.Add(logBox);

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

			Panel gcodeHost = new Panel();
			gcodeHost.Dock = DockStyle.Fill;
			gcodeHost.BackColor = Color.FromArgb(18, 22, 28);
			Panel gcodeBar = new Panel();
			gcodeBar.Dock = DockStyle.Top;
			gcodeBar.Height = 96;
			gcodeBar.BackColor = Color.FromArgb(18, 22, 28);
			gcodeRunButton = MakeButton("Run", 6, 4, 120);
			gcodeRunButton.BackColor = Color.FromArgb(32, 150, 72);
			gcodeRunButton.ForeColor = Color.White;
			gcodeRunButton.FlatStyle = FlatStyle.Flat;
			gcodeRunButton.Click += OnPlay;
			Tip(gcodeRunButton, "Run the G-code editor from the top. Cartesian M211 S1 is a straight line.");
			gcodeStopButton = MakeButton("Stop", 130, 4, 120);
			gcodeStopButton.BackColor = Color.FromArgb(176, 52, 42);
			gcodeStopButton.ForeColor = Color.White;
			gcodeStopButton.FlatStyle = FlatStyle.Flat;
			gcodeStopButton.Click += OnStopPlay;
			Tip(gcodeStopButton, "Stop G-code run and abort motion.");
			Button gcodePause = MakeButton("Pause", 254, 4, 130);
			gcodePause.ForeColor = Color.White;
			gcodePause.BackColor = Color.FromArgb(180, 130, 40);
			gcodePause.FlatStyle = FlatStyle.Flat;
			gcodePause.Click += delegate { robot.EnqueueLine("M0"); };
			Tip(gcodePause, "M0 pause. Resume with Resume 0x01 on the left.");
			Button gcodeSave = MakeButton("Save", 6, 48, 120);
			gcodeSave.ForeColor = Color.White;
			gcodeSave.BackColor = Color.FromArgb(50, 70, 96);
			gcodeSave.FlatStyle = FlatStyle.Flat;
			gcodeSave.Click += OnSaveGcodeFile;
			Tip(gcodeSave, "Save the G-code editor to a file.");
			Button gcodeLoad = MakeButton("Load", 130, 48, 120);
			gcodeLoad.ForeColor = Color.White;
			gcodeLoad.BackColor = Color.FromArgb(50, 70, 96);
			gcodeLoad.FlatStyle = FlatStyle.Flat;
			gcodeLoad.Click += OnLoadGcodeFile;
			Tip(gcodeLoad, "Load a G-code file into the editor.");
			Button goLine = MakeButton(">>Line", 254, 48, 130);
			goLine.BackColor = Color.FromArgb(32, 150, 72);
			goLine.ForeColor = Color.White;
			goLine.FlatStyle = FlatStyle.Flat;
			goLine.Click += OnGoGcodeLine;
			Tip(goLine, "Send the G-code line at the caret (comments skipped).");
			gcodeBar.Controls.Add(gcodeRunButton);
			gcodeBar.Controls.Add(gcodeStopButton);
			gcodeBar.Controls.Add(gcodePause);
			gcodeBar.Controls.Add(gcodeSave);
			gcodeBar.Controls.Add(gcodeLoad);
			gcodeBar.Controls.Add(goLine);
			gcodeBox = new RichTextBox();
			gcodeBox.Dock = DockStyle.Fill;
			gcodeBox.Font = UiStyle.Mono;
			gcodeBox.DetectUrls = false;
			gcodeBox.WordWrap = false;
			gcodeBox.AcceptsTab = true;
			gcodeBox.ShortcutsEnabled = true;
			gcodeBox.HideSelection = false;
			gcodeBox.ScrollBars = RichTextBoxScrollBars.Both;
			gcodeBox.BorderStyle = BorderStyle.None;
			gcodeBox.BackColor = Color.Black;
			gcodeBox.ForeColor = Color.FromArgb(230, 230, 230);
			gcodeBox.TextChanged += OnGcodeTextChanged;
			gcodeHost.Controls.Add(gcodeBox);
			gcodeHost.Controls.Add(gcodeBar);

			SplitContainer editors = new SplitContainer();
			editors.Orientation = Orientation.Horizontal;
			editors.Size = new Size(800, 600);
			editors.SplitterWidth = 8;
			editors.Panel1MinSize = 80;
			editors.Panel2MinSize = 80;
			editors.SplitterDistance = 280;
			editors.Dock = DockStyle.Fill;
			editors.BackColor = Color.FromArgb(40, 52, 66);
			editors.Panel1.Controls.Add(gcodeHost);
			editors.Panel2.Controls.Add(poseHost);

			SplitContainer split = new SplitContainer();
			split.Orientation = Orientation.Vertical;
			split.SplitterWidth = 8;
			split.Size = new Size(800, 600);
			split.SplitterDistance = 400;
			split.Panel1MinSize = 180;
			split.Panel2MinSize = 200;
			split.Dock = DockStyle.Fill;
			split.BackColor = Color.FromArgb(40, 52, 66);
			split.Panel1.Controls.Add(editors);
			split.Panel2.Controls.Add(view);

			Panel rightHost = new Panel();
			rightHost.Dock = DockStyle.Fill;
			rightHost.Controls.Add(split);
			rightHost.Controls.Add(logHost);

			teachPage = new Panel();
			teachPage.Dock = DockStyle.Fill;
			teachPage.Controls.Add(rightHost);
			teachPage.Controls.Add(left);

			settingsPage = new SettingsPage(axes);
			settingsPage.Dock = DockStyle.Fill;
			settingsPage.Visible = false;
			settingsPage.ApplyClicked += ApplySettingsAndServos;
			settingsPage.DriveModeChanged += ApplyLiveMap;
			settingsPage.ServoMapChanged += ApplyLiveMap;
			settingsPage.SaveToFlashClicked += SaveAxisSettingsToFlash;
			settingsPage.DumpFlashClicked += DumpFlashToLog;
			settingsPage.LoadFromFileClicked += delegate { OnLoadSettingsFile(null, EventArgs.Empty); };
			settingsPage.SaveToFileClicked += delegate { OnSaveSettingsFile(null, EventArgs.Empty); };
			settingsPage.HomeAxisClicked += OnHomeAxis;
			settingsPage.RapidHomeClicked += OnRapidHome;
			settingsPage.JogAxisClicked += OnJogAxis;
			settingsPage.GoHomeAllClicked += OnGoHomeAll;
			settingsPage.GoVerticalClicked += OnGoVertical;
			settingsPage.InstallTips(tips);
			ApplyJointRanges();
			j1.StepSource = GetJogStep;
			j2.StepSource = GetJogStep;
			j3.StepSource = GetJogStep;
			j4.StepSource = GetJogStep;
			grip.StepSource = GetJogStep;

			Panel tabBar = MakePanel(DockStyle.Top, 56, Color.FromArgb(40, 52, 66));
			movementTabButton = MakePopupTab("Movement", 8, true);
			settingsTabButton = MakePopupTab("Settings", 236, false);
			cameraTabButton = MakePopupTab("Camera", 464, false);
			movementTabButton.Click += delegate { ShowMovementPage(); };
			settingsTabButton.Click += delegate { ShowSettingsPage(); };
			cameraTabButton.Click += delegate { ShowCameraPage(); };
			tabBar.Controls.Add(movementTabButton);
			tabBar.Controls.Add(settingsTabButton);
			tabBar.Controls.Add(cameraTabButton);

			cameraPage = new CameraPage();
			cameraPage.Visible = false;
			cameraPage.SendLine = robot.EnqueueLine;
			cameraPage.RobotIsOpen = delegate { return robot.IsOpen; };
			cameraPage.RobotIsBusy = delegate { return robot.IsBusy; };

			Panel pages = new Panel();
			pages.Dock = DockStyle.Fill;
			pages.Controls.Add(teachPage);
			pages.Controls.Add(settingsPage);
			pages.Controls.Add(cameraPage);

			MenuStrip menu = new MenuStrip();
			menu.Dock = DockStyle.Top;
			menu.GripStyle = ToolStripGripStyle.Hidden;
			menu.Padding = new Padding(6, 2, 0, 2);
			ToolStripMenuItem fileMenu = new ToolStripMenuItem("&File");
			fileMenu.DropDownItems.Add("&Load Settings from File...", null, OnLoadSettingsFile);
			fileMenu.DropDownItems.Add("&Save Settings to File...", null, OnSaveSettingsFile);
			fileMenu.DropDownItems.Add(new ToolStripSeparator());
			fileMenu.DropDownItems.Add("&Apply Settings to 743 (RAM)", null, delegate { ApplySettingsAndServos(); });
			fileMenu.DropDownItems.Add("Flash &Motion Settings", null, delegate { ShowSettingsPage(); SaveAxisSettingsToFlash(); });
			fileMenu.DropDownItems.Add("Flash>>&Log (read soap)", null, delegate { DumpFlashToLog(); });
			fileMenu.DropDownItems.Add(new ToolStripSeparator());
			fileMenu.DropDownItems.Add("Update &Firmware", null, OpenRoboFlash);
			menu.Items.Add(fileMenu);
			MainMenuStrip = menu;
			Controls.Add(pages);
			Controls.Add(tabBar);
			Controls.Add(top);
			Controls.Add(strip);
			Controls.Add(menu);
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
			ApplyJointRanges();
			settingsPage.Visible = false;
			cameraPage.Visible = false;
			teachPage.Visible = true;
			teachPage.BringToFront();
			view.Invalidate();
			StylePopupTab(movementTabButton, true);
			StylePopupTab(settingsTabButton, false);
			StylePopupTab(cameraTabButton, false);
			statusQueue.Text = "Movement";
		}

		private void ShowSettingsPage()
		{
			settingsPage.LoadFromConfig();
			ApplyJointRanges();
			teachPage.Visible = false;
			cameraPage.Visible = false;
			settingsPage.Visible = true;
			settingsPage.BringToFront();
			StylePopupTab(movementTabButton, false);
			StylePopupTab(settingsTabButton, true);
			StylePopupTab(cameraTabButton, false);
			statusQueue.Text = "Settings";
		}

		private void ShowCameraPage()
		{
			settingsPage.StoreToConfig();
			AxisConfig.Save(axes);
			teachPage.Visible = false;
			settingsPage.Visible = false;
			cameraPage.Visible = true;
			cameraPage.BringToFront();
			StylePopupTab(movementTabButton, false);
			StylePopupTab(settingsTabButton, false);
			StylePopupTab(cameraTabButton, true);
			statusQueue.Text = "Camera";
		}

		private Panel BuildPulsePanel()
		{
			Panel pulseHost = new Panel();
			Panel topBar = new Panel();
			Label title;
			Button zero;
			TableLayoutPanel grid;
			int row;
			int col;
			string[] heads = new string[] { "axis", "743 pulses", "407 CNT", "err", "PWM µs" };
			string[] names = new string[] { "X J1", "Y J2", "Z J3", "A J4", "B J5", "C J6" };

			pulseHost.Dock = DockStyle.Fill;
			pulseHost.BackColor = Color.FromArgb(28, 36, 48);
			pulseHost.Padding = new Padding(8, 6, 8, 6);
			topBar.Dock = DockStyle.Top;
			topBar.Height = 48;
			title = new Label();
			title.Text = "Pulses, and PWM µs measured by the 407 on DIR";
			title.ForeColor = Color.FromArgb(200, 210, 220);
			title.Font = UiStyle.FaceBold;
			title.AutoSize = false;
			title.Location = new Point(4, 8);
			title.Size = new Size(430, 32);
			zero = MakeButton("M218", 440, 4, 100);
			zero.Click += delegate { robot.EnqueueLine("M218"); };
			Tip(zero, "Zero 743 pulse count and 407 timer on all axes. Also runs 100 ms after TIM1 idle following G28.");
			topBar.Controls.Add(title);
			topBar.Controls.Add(zero);
			pulseFoot = new Label();
			pulseFoot.Dock = DockStyle.Bottom;
			pulseFoot.Height = 32;
			pulseFoot.ForeColor = Color.FromArgb(180, 200, 160);
			pulseFoot.Font = UiStyle.Mono;
			pulseFoot.TextAlign = ContentAlignment.MiddleLeft;
			pulseFoot.Text = "waiting for >PC:";
			grid = new TableLayoutPanel();
			grid.Dock = DockStyle.Fill;
			grid.ColumnCount = 5;
			grid.RowCount = 7;
			grid.BackColor = Color.FromArgb(28, 36, 48);
			for (col = 0; col < 5; col++)
				grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 20.0f));
			grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 24.0f));
			for (row = 0; row < 6; row++)
				grid.RowStyles.Add(new RowStyle(SizeType.Percent, 16.6f));
			for (col = 0; col < 5; col++)
			{
				Label head = PulseCell(heads[col], Color.FromArgb(160, 180, 200), UiStyle.Face);
				grid.Controls.Add(head, col, 0);
			}
			pulse743 = new Label[6];
			pulse407 = new Label[6];
			pulseErr = new Label[6];
			pulsePwm = new Label[6];
			for (row = 0; row < 6; row++)
			{
				Label name = PulseCell(names[row], Color.FromArgb(200, 210, 220), UiStyle.FaceBold);
				pulse743[row] = PulseCell("—", Color.White, UiStyle.Mono);
				pulse407[row] = PulseCell("—", Color.White, UiStyle.Mono);
				pulseErr[row] = PulseCell("—", Color.FromArgb(120, 220, 140), UiStyle.FaceBold);
				pulsePwm[row] = PulseCell("—", Color.FromArgb(140, 190, 230), UiStyle.Mono);
				grid.Controls.Add(name, 0, row + 1);
				grid.Controls.Add(pulse743[row], 1, row + 1);
				grid.Controls.Add(pulse407[row], 2, row + 1);
				grid.Controls.Add(pulseErr[row], 3, row + 1);
				grid.Controls.Add(pulsePwm[row], 4, row + 1);
			}
			pulseHost.Controls.Add(grid);
			pulseHost.Controls.Add(pulseFoot);
			pulseHost.Controls.Add(topBar);
			return pulseHost;
		}

		private static Label PulseCell(string text, Color color, Font font)
		{
			Label lab = new Label();
			lab.Text = text;
			lab.ForeColor = color;
			lab.Font = font;
			lab.Dock = DockStyle.Fill;
			lab.TextAlign = ContentAlignment.MiddleLeft;
			lab.AutoSize = false;
			return lab;
		}

		private void ApplyPulseLine(string line)
		{
			char[] letters = new char[] { 'X', 'Y', 'Z', 'A', 'B', 'C' };
			int axis;
			if (pulse743 == null)
				return;
			for (axis = 0; axis < 6; axis++)
			{
				string key = letters[axis].ToString() + "=";
				int at = line.IndexOf(key, StringComparison.Ordinal);
				int slash1;
				int slash2;
				int end;
				string body;
				string[] parts;
				long p743;
				long p407;
				long err;
				if (at < 0)
					continue;
				at += key.Length;
				end = line.IndexOf(' ', at);
				if (end < 0)
					end = line.Length;
				body = line.Substring(at, end - at);
				slash1 = body.IndexOf('/');
				slash2 = body.LastIndexOf('/');
				if ((slash1 < 1) || (slash2 <= slash1))
					continue;
				parts = body.Split('/');
				if (parts.Length < 3)
					continue;
				if (!long.TryParse(parts[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out p743))
					continue;
				if (!long.TryParse(parts[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out p407))
					continue;
				if (!long.TryParse(parts[2], NumberStyles.Integer, CultureInfo.InvariantCulture, out err))
					continue;
				pulse743[axis].Text = p743.ToString(CultureInfo.InvariantCulture);
				pulse407[axis].Text = p407.ToString(CultureInfo.InvariantCulture);
				pulseErr[axis].Text = err.ToString(CultureInfo.InvariantCulture);
				if ((err > 4) || (err < -4))
					pulseErr[axis].ForeColor = Color.FromArgb(255, 90, 90);
				else
					pulseErr[axis].ForeColor = Color.FromArgb(120, 220, 140);
			}
			if (pulseFoot != null)
				pulseFoot.Text = DateTime.Now.ToString("HH:mm:ss", CultureInfo.InvariantCulture)
					+ "  " + line;
			try
			{
				File.WriteAllText(Path.Combine(Path.GetTempPath(), "RoboSharpPulse.txt"),
					line + Environment.NewLine);
			}
			catch
			{
			}
			if ((pulseFoot != null) && (line.IndexOf("ZERO", StringComparison.OrdinalIgnoreCase) >= 0))
				pulseFoot.Text = line;
		}

		private void ApplyPwmLine(string line)
		{
			char[] letters = new char[] { 'X', 'Y', 'Z', 'A', 'B', 'C' };
			int axis;
			if (pulsePwm == null)
				return;
			for (axis = 0; axis < 6; axis++)
			{
				string key = letters[axis].ToString() + "=";
				int at = line.IndexOf(key, StringComparison.Ordinal);
				int end;
				long pulseUs;
				string body;
				if (at < 0)
					continue;
				at += key.Length;
				end = at;
				while ((end < line.Length) && (line[end] != ' '))
					end++;
				body = line.Substring(at, end - at);
				if (!long.TryParse(body, NumberStyles.Integer, CultureInfo.InvariantCulture, out pulseUs))
					continue;
				if (pulseUs <= 0)
				{
					pulsePwm[axis].Text = "—";
					pulsePwm[axis].ForeColor = Color.FromArgb(140, 190, 230);
					continue;
				}
				pulsePwm[axis].Text = pulseUs.ToString(CultureInfo.InvariantCulture);
				if ((pulseUs >= 400) && (pulseUs <= 2600))
					pulsePwm[axis].ForeColor = Color.FromArgb(120, 200, 255);
				else
					pulsePwm[axis].ForeColor = Color.FromArgb(255, 90, 90);
				if (pulseErr != null)
				{
					pulseErr[axis].Text = "pwm";
					pulseErr[axis].ForeColor = Color.FromArgb(120, 200, 255);
				}
			}
		}

		private void ApplyPoJoint(string line, char letter, JointSlider slider)
		{
			string body;
			string[] parts;
			int partIndex;
			float deg;
			int mark;
			if ((slider == null) || string.IsNullOrEmpty(line))
				return;
			mark = line.IndexOf("PO:", StringComparison.Ordinal);
			if (mark < 0)
				return;
			body = line.Substring(mark + 3);
			parts = body.Split(':');
			for (partIndex = 0; partIndex < parts.Length; partIndex++)
			{
				string token = parts[partIndex].Trim();
				if ((token.Length < 2) || (token[0] != letter))
					continue;
				if (!float.TryParse(token.Substring(1), NumberStyles.Float, CultureInfo.InvariantCulture, out deg))
					return;
				slider.SetLiveDeg(deg);
				if ((playIndex >= 0) || (posePlayIndex >= 0) || (linePlayIndex >= 0))
					return;
				if ((DateTime.UtcNow - lastUserMove).TotalMilliseconds < 900.0)
					return;
				applyingFeedback = true;
				slider.ValueDeg = deg;
				applyingFeedback = false;
				return;
			}
		}

		private void ApplySettingsAndServos()
		{
			SendAxisSettings();
			ApplyJointRanges();
			RecommandServos();
		}

		/* MODE, DIR, and the three servo boxes. No G0 on connect. */
		private void ApplyLiveMap()
		{
			string[] lines;
			int lineIndex;
			lines = settingsPage.ServoMapLines();
			ApplyJointRanges();
			if (!robot.IsOpen)
			{
				statusQueue.Text = "Axis map saved — connect Robot743 to send it";
				return;
			}
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
				robot.EnqueueLine(lines[lineIndex]);
			RecommandServos();
			statusQueue.Text = "Axis map sent";
		}

		private void ApplyJointRanges()
		{
			int axisIndex;
			JointSlider slider;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				slider = SliderFor(axes[axisIndex].Letter);
				if (slider == null) continue;
				slider.SetRange(axes[axisIndex].SliderMinDeg, axes[axisIndex].SliderMaxDeg);
				if (axes[axisIndex].IsServo)
				{
					slider.FastJogLowDeg = axes[axisIndex].SliderMinDeg; /* minus half of Rot deg */
					slider.FastJogHighDeg = axes[axisIndex].SliderMaxDeg; /* plus half of Rot deg */
					slider.SetJogTip(tips, "Jog by the settings Jog step, through the full plus and minus servo range. Hold Shift for 10 times that step. Shift stays inside plus and minus half of Rot deg.");
				}
				else
				{
					slider.FastJogLowDeg = 0.0f;
					slider.FastJogHighDeg = axes[axisIndex].TravelDeg;
					slider.SetJogTip(tips, "Jog by the settings Jog step. Hold Shift for 10 times that step. A Shift jog stops at 0 degrees and at the Rot deg travel limit.");
				}
			}
		}

		private void RecommandServos()
		{
			int axisIndex;
			float feedRate;
			char letter;
			if (!robot.IsOpen)
				return;
			feedRate = feed.ValueDeg;
			if (feedRate < 1.0f)
				feedRate = 1.0f; /* deg/s floor */
			robot.EnqueueLine("M211 S0");
			jointMode.Checked = true;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				if (!axes[axisIndex].IsServo) continue;
				letter = axes[axisIndex].Letter;
				robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
					"G0 {0}{1:0.###} F{2:0.###}", letter, ProgrammedDeg(letter), feedRate));
			}
		}

		private AxisConfig AxisByLetter(char letter)
		{
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				if (axes[axisIndex].Letter == letter)
					return axes[axisIndex];
			}
			return null;
		}

		private JointSlider SliderFor(char letter)
		{
			if (letter == 'X')
				return j1;
			if (letter == 'Y')
				return j2;
			if (letter == 'Z')
				return j3;
			if (letter == 'A')
				return j4;
			if (letter == 'B')
				return j5;
			if (letter == 'C')
				return j6;
			return null;
		}

		private void SetSliderQuiet(char letter, float deg)
		{
			JointSlider slider;
			slider = SliderFor(letter);
			if (slider == null)
				return;
			applyingFeedback = true;
			slider.ValueDeg = deg;
			applyingFeedback = false;
			UpdateViewFromSliders();
		}

		private void EnqueueAxisHome(char letter)
		{
			AxisConfig axis;
			axis = AxisByLetter(letter);
			if ((axis != null) && axis.IsServo)
			{
				robot.EnqueueLine("G0 " + letter + "0");
				SetSliderQuiet(letter, 0.0f);
				return;
			}
			robot.EnqueueLine("G28 S1 " + letter + "0");
			SetProgrammedToHomeOffset(letter);
		}

		private void EnqueueGroupHome(string letters)
		{
			StringBuilder g28;
			int index;
			int stepperCount;
			char letter;
			AxisConfig axis;
			g28 = new StringBuilder("G28 S1");
			stepperCount = 0;
			for (index = 0; index < letters.Length; index++)
			{
				letter = letters[index];
				axis = AxisByLetter(letter);
				if ((axis != null) && axis.IsServo)
				{
					robot.EnqueueLine("G0 " + letter + "0");
					SetSliderQuiet(letter, 0.0f);
					continue;
				}
				g28.Append(' ');
				g28.Append(letter);
				g28.Append('0');
				stepperCount++;
				SetProgrammedToHomeOffset(letter);
			}
			if (stepperCount > 0) robot.EnqueueLine(g28.ToString());
		}

		private void SendAxisSettings()
		{
			string[] lines = settingsPage.BuildMcodes();
			int lineIndex;
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
				robot.EnqueueLine(lines[lineIndex]);
			AxisConfig.Save(axes);
		}

		private void SaveAxisSettingsToFlash()
		{
			string[] lines;
			int lineIndex;
			DialogResult answer;

			if (!robot.IsOpen)
			{
				statusQueue.Text = "Open COM14 first";
				return;
			}
			answer = MessageBox.Show(
				"Write settings to 743 flash? They will load at power-up.",
				"Save to Flash",
				MessageBoxButtons.YesNo,
				MessageBoxIcon.Question);
			if (answer != DialogResult.Yes)
				return;
			SendAxisSettings();
			Log("SOAP TX: M762 P666 S0  (erase collection)");
			robot.EnqueueLine("M762 P666 S0");
			Log("SOAP TX: ;RoboSharpControl settings");
			robot.EnqueueLine("M762 P666 S1;RoboSharpControl settings");
			lines = settingsPage.BuildMcodes();
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
			{
				Log("SOAP TX: *" + lines[lineIndex]);
				robot.EnqueueLine("M762 P666 S1;*" + lines[lineIndex]);
			}
			Log("SOAP TX: " + lines.Length.ToString(CultureInfo.InvariantCulture) + " star records queued");
			statusQueue.Text = "Flash Motion Settings queued (M762 soap)";
		}

		private void DumpFlashToLog()
		{
			if (!robot.IsOpen)
			{
				statusQueue.Text = "Open COM14 first";
				return;
			}
			Log("SOAP RX: M761 dump ---");
			robot.EnqueueLine("M761");
			statusQueue.Text = "Flash>>Log (M761)";
		}

		private void OpenRoboFlash(object sender, EventArgs e)
		{
			ReleasePortForFlash();
			RoboFlashMaster.FlashWindow.Show();
			statusQueue.Text = "RoboFlashMaster";
			Log("Opened RoboFlashMaster");
		}

		private void ReleasePortForFlash()
		{
			if (playTimer != null)
				playTimer.Stop();
			playIndex = -1;
			posePlayIndex = -1;
			linePlayIndex = -1;
			if (!robot.IsOpen)
				return;
			robot.Close();
			connectButton.Text = "Connect";
			identLabel.Text = "Disconnected";
			statusLink.Text = "Link down";
			Log("COM closed so RoboFlashMaster can use the VCP");
		}

		private void OnLoadSettingsFile(object sender, EventArgs e)
		{
			OpenFileDialog dlg = new OpenFileDialog();
			dlg.Filter = "Settings (*.txt)|*.txt|All files (*.*)|*.*";
			dlg.Title = "Load Settings from File";
			if (!string.IsNullOrEmpty(lastSettingsFile))
				dlg.FileName = lastSettingsFile;
			else
				dlg.InitialDirectory = Path.GetDirectoryName(AxisConfig.FilePath());
			if (dlg.ShowDialog(this) != DialogResult.OK)
				return;
			if (MessageBox.Show(this,
				"Load settings from this file into the Settings page?",
				"Load Settings from File",
				MessageBoxButtons.YesNo, MessageBoxIcon.Question) != DialogResult.Yes)
				return;
			lastSettingsFile = dlg.FileName;
			settingsPage.SettingsFilePath = lastSettingsFile;
			AxisConfig.Load(axes, dlg.FileName);
			settingsPage.LoadFromConfig();
			ShowSettingsPage();
			statusQueue.Text = "Loaded " + Path.GetFileName(dlg.FileName);
		}

		private void OnSaveSettingsFile(object sender, EventArgs e)
		{
			SaveFileDialog dlg = new SaveFileDialog();
			dlg.Filter = "Settings (*.txt)|*.txt|All files (*.*)|*.*";
			dlg.Title = "Save Settings to File";
			dlg.DefaultExt = "txt";
			if (!string.IsNullOrEmpty(lastSettingsFile))
				dlg.FileName = lastSettingsFile;
			else
			{
				dlg.InitialDirectory = Path.GetDirectoryName(AxisConfig.FilePath());
				dlg.FileName = "axis.txt";
			}
			if (dlg.ShowDialog(this) != DialogResult.OK)
				return;
			settingsPage.StoreToConfig();
			lastSettingsFile = dlg.FileName;
			settingsPage.SettingsFilePath = lastSettingsFile;
			AxisConfig.Save(axes, dlg.FileName);
			statusQueue.Text = "Saved " + Path.GetFileName(dlg.FileName);
		}

		private static void AddJointRow(FlowLayoutPanel column, Control row)
		{
			row.Dock = DockStyle.None;
			row.Margin = new Padding(0, 0, 0, 2);
			row.Width = 600;
			column.Controls.Add(row);
		}

		private static void FitJointRows(FlowLayoutPanel column)
		{
			int width;
			int rowIndex;
			if (column == null)
				return;
			width = column.ClientSize.Width - 4;
			if (column.VerticalScroll.Visible)
				width = width - SystemInformation.VerticalScrollBarWidth;
			if (width < 320)
				width = 320;
			for (rowIndex = 0; rowIndex < column.Controls.Count; rowIndex++)
				column.Controls[rowIndex].Width = width;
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

		private void Tip(Control c, string text)
		{
			if ((tips == null) || (c == null))
				return;
			tips.SetToolTip(c, text);
		}

		private void InstallJointJogTips()
		{
			string jointTip;
			string otherTip;
			jointTip = "Jog by the settings Jog step. Hold Shift for 10 times that step. A Shift jog stops at 0 degrees and at the Rot deg travel limit.";
			otherTip = "Jog by the settings Jog step. Hold Shift for 10 times that step. A Shift jog stays inside this slider.";
			j1.SetJogTip(tips, jointTip);
			j2.SetJogTip(tips, jointTip);
			j3.SetJogTip(tips, jointTip);
			j4.SetJogTip(tips, jointTip);
			j5.SetJogTip(tips, jointTip);
			j6.SetJogTip(tips, jointTip);
			grip.SetJogTip(tips, otherTip);
			feed.SetJogTip(tips, otherTip);
		}

		private bool capsTips;

		protected override void OnKeyUp(KeyEventArgs e)
		{
			base.OnKeyUp(e);
			if (e.KeyCode == Keys.CapsLock)
				ApplyTipLock();
		}

		protected override void OnActivated(EventArgs e)
		{
			base.OnActivated(e);
			ApplyTipLock(); /* Caps Lock may have changed while another window was focused */
		}

		private void ApplyTipLock()
		{
			bool capsOn;
			if (tips == null)
				return;
			capsOn = Control.IsKeyLocked(Keys.CapsLock);
			tips.Active = capsOn;
			if (capsOn && !capsTips && Visible)
				ShowTipUnderPointer();
			capsTips = capsOn;
		}

		private void ShowTipUnderPointer()
		{
			Control found;
			string text;
			Point local;
			if (tips == null)
				return;
			found = DeepestControlAt(this, PointToClient(Cursor.Position));
			if (found == null)
				return;
			text = tips.GetToolTip(found);
			if (string.IsNullOrEmpty(text))
				return;
			local = found.PointToClient(Cursor.Position);
			tips.Show(text, found, local.X, local.Y + 24, tips.AutoPopDelay);
		}

		private static Control DeepestControlAt(Control parent, Point clientPoint)
		{
			Control child;
			Point nested;
			child = parent.GetChildAtPoint(clientPoint, GetChildAtPointSkip.Invisible);
			if (child == null)
				return parent;
			nested = child.PointToClient(parent.PointToScreen(clientPoint));
			return DeepestControlAt(child, nested);
		}

		private void OnTipPopup(object sender, PopupEventArgs e)
		{
			string text;
			Size size;
			if (e.AssociatedControl == null)
				return;
			text = tips.GetToolTip(e.AssociatedControl);
			if (string.IsNullOrEmpty(text))
				return;
			size = TextRenderer.MeasureText(text, UiStyle.Face, new Size(520, 0),
				TextFormatFlags.WordBreak);
			e.ToolTipSize = new Size(size.Width + 20, size.Height + 14);
		}

		private void OnTipDraw(object sender, DrawToolTipEventArgs e)
		{
			e.DrawBackground();
			e.DrawBorder();
			TextRenderer.DrawText(e.Graphics, e.ToolTipText, UiStyle.Face, e.Bounds,
				Color.FromArgb(16, 28, 40),
				TextFormatFlags.WordBreak | TextFormatFlags.VerticalCenter |
				TextFormatFlags.Left | TextFormatFlags.EndEllipsis);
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

		private bool refreshingPorts;

		/* Clearing the list while it is opening closes it. Reopen after the scan. */
		private void OnPortDropDown(object sender, EventArgs e)
		{
			if (refreshingPorts)
				return;
			refreshingPorts = true;
			RefreshPorts();
			BeginInvoke(new Action(delegate
			{
				portBox.DroppedDown = true;
				refreshingPorts = false;
			}));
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
			WindowState = FormWindowState.Maximized;
			ApplySplitterDistances();
			RefreshPorts();
			TryOpenPort(true);
			if (sweepOnStart)
				ScheduleAngleSweep();
		}

		private static bool HasSweepArg(string[] args)
		{
			int index;
			if (args == null)
				return false;
			for (index = 0; index < args.Length; index++)
			{
				if (string.Compare(args[index], "--sweep-j6", StringComparison.OrdinalIgnoreCase) == 0)
					return true;
			}
			return false;
		}

		private void ScheduleAngleSweep()
		{
			Timer waitReady = new Timer();
			waitReady.Interval = 2500;
			waitReady.Tick += async delegate
			{
				waitReady.Stop();
				waitReady.Dispose();
				ShowCameraPage();
				cameraPage.StartVideo();
				try
				{
					await cameraPage.RunSweepAsync();
				}
				catch (Exception exception)
				{
					CloseLog.Write("angle sweep", exception);
				}
			};
			waitReady.Start();
		}

		private void SaveSplitterDistances()
		{
			List<SplitContainer> found = new List<SplitContainer>();
			List<string> parts = new List<string>();
			int i;
			CollectSplitters(this, found);
			for (i = 0; i < found.Count; i++)
				parts.Add(found[i].SplitterDistance.ToString(CultureInfo.InvariantCulture));
			settings.SplitDistances = string.Join(",", parts.ToArray());
		}

		private void ApplySplitterDistances()
		{
			List<SplitContainer> found = new List<SplitContainer>();
			string[] parts;
			int i;
			int distance;
			CollectSplitters(this, found);
			if (string.IsNullOrEmpty(settings.SplitDistances))
				return;
			parts = settings.SplitDistances.Split(',');
			for (i = 0; i < found.Count; i++)
			{
				if (i >= parts.Length)
					break;
				if (!int.TryParse(parts[i].Trim(), NumberStyles.Integer,
					CultureInfo.InvariantCulture, out distance))
					continue;
				ApplyOneSplitter(found[i], distance);
			}
		}

		private static void ApplyOneSplitter(SplitContainer split, int distance)
		{
			int minPx;
			int maxPx;
			if ((split == null) || (split.Width < 50) || (split.Height < 50))
				return;
			minPx = split.Panel1MinSize;
			if (split.Orientation == Orientation.Vertical)
				maxPx = split.Width - split.SplitterWidth - split.Panel2MinSize;
			else
				maxPx = split.Height - split.SplitterWidth - split.Panel2MinSize;
			if (maxPx < minPx)
				return;
			if (distance < minPx)
				distance = minPx;
			if (distance > maxPx)
				distance = maxPx;
			try
			{
				split.SplitterDistance = distance;
			}
			catch
			{
			}
		}

		private static void CollectSplitters(Control root, List<SplitContainer> found)
		{
			SplitContainer split;
			int childIndex;
			if (root == null)
				return;
			split = root as SplitContainer;
			if (split != null)
				found.Add(split);
			for (childIndex = 0; childIndex < root.Controls.Count; childIndex++)
				CollectSplitters(root.Controls[childIndex], found);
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
			EnqueueGroupHome("XYZ");
			jointMode.Checked = true;
		}

		private void OnHomeAxis(char letter)
		{
			AxisConfig axis;
			SendAxisSettings();
			robot.EnqueueLine("M211 S0");
			jointMode.Checked = true;
			axis = AxisByLetter(letter);
			EnqueueAxisHome(letter);
			if ((axis != null) && axis.IsServo)
				Log("HOME " + letter + " servo 0 deg");
			else
				Log("HOME " + letter);
		}

		private void OnHome231Erect(object sender, EventArgs e)
		{
			if (!robot.IsOpen)
			{
				Log("H2>H3>H1>ERECT: not connected");
				return;
			}
			SendAxisSettings();
			robot.EnqueueLine("M211 S0");
			jointMode.Checked = true;
			EnqueueAxisHome('Y');
			EnqueueAxisHome('Z');
			EnqueueAxisHome('X');
			OnGoVertical();
			Log("H2>H3>H1>ERECT queued");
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

		/* Sliders / >PO: are work units: pulses/PPU + M216 + G54.
		   G90 word is that same frame (743 subtracts M216+G54 to get pulses). */
		private float JointWordFromMachine(char letter, float workDeg)
		{
			return workDeg;
		}

		private void SetProgrammedToHomeOffset(char letter)
		{
			SetSliderQuiet(letter, HomeOffsetOf(letter));
		}

		private void OnRapidHome(char letter)
		{
			AxisConfig axis;
			float feedRate;
			float word;
			string[] lines;
			int lineIndex;
			axis = AxisByLetter(letter);
			feedRate = RapidFeed();
			if ((axis != null) && (axis.VelocityDegPerSec >= 1.0f))
				feedRate = axis.VelocityDegPerSec;
			if ((axis != null) && axis.IsServo)
			{
				lines = settingsPage.ServoMapLines();
				for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
					robot.EnqueueLine(lines[lineIndex]);
				word = axis.NegativeLimitDeg(); /* 500 µs CW, 2500 µs CCW; may sit outside ±travel/2 */
				robot.EnqueueLine("M211 S0");
				robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
					"G0 {0}{1:0.###} F{2:0.###}", letter, word, feedRate));
				jointMode.Checked = true;
				SetSliderQuiet(letter, word);
				if (axis.DirInvert == 0)
					Log("G0 H " + letter + " servo 500 us");
				else
					Log("G0 H " + letter + " servo 2500 us");
				return;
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
			float feedRate = RapidFeed();
			int axisIndex;
			float word;
			settingsPage.StoreToConfig();
			robot.EnqueueLine("M211 S0");
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				if (axes[axisIndex].IsServo)
					word = 0.0f; /* servo home-off pulse */
				else
					word = axes[axisIndex].HomeOffsetDeg;
				robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
					"G0 {0}{1:0.###} F{2:0.###}",
					axes[axisIndex].Letter, word, feedRate));
				if (axes[axisIndex].IsServo)
					SetSliderQuiet(axes[axisIndex].Letter, 0.0f);
				else
					SetProgrammedToHomeOffset(axes[axisIndex].Letter);
			}
			jointMode.Checked = true;
			Log("G0 HOME ALL");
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
			float f = 40.0f; /* ERECT path speed, deg/s */
			StringBuilder line = new StringBuilder("G0");
			int axisIndex;
			float[] machine = new float[6];
			robot.EnqueueLine("G90");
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
			j5.ValueDeg = machine[4];
			j6.ValueDeg = machine[5];
			applyingFeedback = false;
			UpdateViewFromSliders();
			Log("ERECT F40");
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
			if (letter == 'B')
				return j5.ValueDeg;
			if (letter == 'C')
				return j6.ValueDeg;
			return 0.0f;
		}

		private void OnEstop(object sender, EventArgs e)
		{
			StopPosePlay(true);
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
			SyncSequenceFromBox();
			item.Name = "P" + (sequence.Count + 1).ToString();
			item.Pose = CurrentPose();
			item.Feed = feed.ValueDeg;
			if ((poseBox.TextLength > 0) && !poseBox.Text.EndsWith("\n"))
				poseBox.AppendText(Environment.NewLine);
			poseBox.AppendText(FormatPoseLine(item) + Environment.NewLine);
			SyncSequenceFromBox();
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

		private void RememberPoseMark()
		{
			if ((poseBox == null) || poseColoring)
				return;
			/* Clicking >>Line steals focus and can collapse SelectionLength to 0.
			   Keep the last non-empty mark so a two-line drag still counts. */
			if (!poseBox.Focused && (poseBox.SelectionLength < 1))
				return;
			poseMarkStart = poseBox.SelectionStart;
			poseMarkLen = poseBox.SelectionLength;
		}

		private int[] SelectedPoseOrder()
		{
			List<int> order = new List<int>();
			int startLine;
			int endLine;
			int lineIndex;
			int poseIndex;
			int markStart;
			int markLen;
			string[] raw;

			SyncSequenceFromBox();
			if (poseBox.TextLength < 1)
				return order.ToArray();
			markStart = poseBox.SelectionStart;
			markLen = poseBox.SelectionLength;
			if ((markLen < 1) && (poseMarkLen > 0))
			{
				markStart = poseMarkStart;
				markLen = poseMarkLen;
			}
			startLine = poseBox.GetLineFromCharIndex(markStart);
			endLine = poseBox.GetLineFromCharIndex(markStart + markLen);
			if (endLine < startLine)
				endLine = startLine;
			raw = poseBox.Lines;
			poseIndex = -1;
			for (lineIndex = 0; lineIndex < raw.Length; lineIndex++)
			{
				NamedPose parsed;
				if (!TryParsePoseLine(raw[lineIndex], out parsed))
					continue;
				poseIndex++;
				if ((lineIndex >= startLine) && (lineIndex <= endLine))
					order.Add(poseIndex);
			}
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
			block.AppendLine("M0");
			block.AppendLine(FormatCartG0(endMm, feedRate));
			block.AppendLine("M0");
			block.AppendLine("M211 S0");
			gcodeBox.AppendText(block.ToString());
			EnsureM0AfterMoves();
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

		private static string FormatCartG0S1(ArmKinematics.Point3 mm, float feedRate)
		{
			return string.Format(CultureInfo.InvariantCulture,
				"G0 X{0:0.000} Y{1:0.000} Z{2:0.000} F{3:0.000} S1",
				mm.X, mm.Y, mm.Z, feedRate);
		}

		private void OnPointToGcode(object sender, EventArgs e)
		{
			int[] picked;
			NamedPose item;
			ArmKinematics.StickFigure fig;
			float feedRate;
			StringBuilder block;
			picked = SelectedPoseOrder();
			if (picked.Length < 1)
			{
				Log("P>Gcode: click a point line first");
				return;
			}
			item = sequence[picked[0]];
			fig = ArmKinematics.Forward(item.Pose);
			feedRate = item.Feed;
			if (feedRate < 1.0f)
				feedRate = feed.ValueDeg;
			if (feedRate < 1.0f)
				feedRate = 1.0f;
			block = new StringBuilder();
			if ((gcodeBox.TextLength > 0) && !gcodeBox.Text.EndsWith("\n"))
				block.AppendLine();
			block.Append("; ");
			block.Append(item.Name);
			block.AppendLine(" Cartesian mm (G0 S1, no M211)");
			block.AppendLine("G90");
			block.AppendLine(FormatCartG0S1(fig.Wrist, feedRate));
			block.AppendLine("M0");
			gcodeBox.AppendText(block.ToString());
			EnsureM0AfterMoves();
			gcodeBox.SelectionStart = gcodeBox.TextLength;
			gcodeBox.ScrollToCaret();
			SaveGcode();
			Log("P>Gcode " + item.Name + "  XYZ "
				+ fig.Wrist.X.ToString("0.0", CultureInfo.InvariantCulture) + " "
				+ fig.Wrist.Y.ToString("0.0", CultureInfo.InvariantCulture) + " "
				+ fig.Wrist.Z.ToString("0.0", CultureInfo.InvariantCulture));
		}

		private void OnDeletePose(object sender, EventArgs e)
		{
			int startLine;
			int endLine;
			int lineIndex;
			string[] raw;
			StringBuilder keep;

			if (poseBox.TextLength < 1)
				return;
			startLine = poseBox.GetLineFromCharIndex(poseBox.SelectionStart);
			endLine = poseBox.GetLineFromCharIndex(poseBox.SelectionStart + poseBox.SelectionLength);
			if (endLine < startLine)
				endLine = startLine;
			raw = poseBox.Lines;
			keep = new StringBuilder();
			for (lineIndex = 0; lineIndex < raw.Length; lineIndex++)
			{
				if ((lineIndex >= startLine) && (lineIndex <= endLine))
					continue;
				keep.AppendLine(raw[lineIndex]);
			}
			poseBox.Text = keep.ToString();
			SyncSequenceFromBox();
			SaveSequence();
		}

		private void OnGoPoint(object sender, EventArgs e)
		{
			int[] picked = SelectedPoseOrder();
			if (picked.Length < 1)
			{
				Log(">>Point: click a point line first");
				return;
			}
			ApplySelectedPose(true);
		}

		private void ApplySelectedPose(bool send)
		{
			int[] picked = SelectedPoseOrder();
			if (picked.Length < 1)
				return;
			GoToPoseIndex(picked[0], send);
		}

		private void GoToPoseIndex(int idx, bool send)
		{
			NamedPose item;
			if ((idx < 0) || (idx >= sequence.Count))
				return;
			item = sequence[idx];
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
				SendAbsJointG0(item);
		}

		private void SendAbsJointG0(NamedPose item)
		{
			string line;
			float f = item.Feed;
			if (f < 1.0f)
				f = feed.ValueDeg;
			if (f < 1.0f)
				f = 1.0f;
			jointMode.Checked = true;
			line = string.Format(CultureInfo.InvariantCulture,
				"G0 X{0:0.000} Y{1:0.000} Z{2:0.000} A{3:0.000} F{4:0.000}",
				JointWordFromMachine('X', item.Pose.J1Deg),
				JointWordFromMachine('Y', item.Pose.J2Deg),
				JointWordFromMachine('Z', item.Pose.J3Deg),
				JointWordFromMachine('A', item.Pose.J4Deg), f);
			/* Same FIFO as G-code RUN: EnqueueLine. Do not Abort or Start
			   a new coordinated move that would flush a >>Line in progress. */
			robot.EnqueueLine("G90");
			robot.EnqueueLine("M211 S0");
			robot.EnqueueLine(line);
			Log(">>Point queued " + item.Name + "  Qhost=" +
				robot.QueuedCount.ToString(CultureInfo.InvariantCulture) + "  J1=" +
				item.Pose.J1Deg.ToString("0.0", CultureInfo.InvariantCulture) +
				" J2=" + item.Pose.J2Deg.ToString("0.0", CultureInfo.InvariantCulture) +
				" J3=" + item.Pose.J3Deg.ToString("0.0", CultureInfo.InvariantCulture) +
				" J4=" + item.Pose.J4Deg.ToString("0.0", CultureInfo.InvariantCulture));
		}

		private void OnGoPointLine(object sender, EventArgs e)
		{
			int[] picked;
			int indexA;
			int indexB;
			NamedPose poseA;
			NamedPose poseB;
			if (!robot.IsOpen)
			{
				Log(">>Line: not connected");
				return;
			}
			picked = SelectedPoseOrder();
			indexA = -1;
			indexB = -1;
			if (picked.Length >= 2)
			{
				indexA = picked[0];
				indexB = picked[1];
			}
			else if ((picked.Length == 1) && ((picked[0] + 1) < sequence.Count))
			{
				indexA = picked[0];
				indexB = picked[0] + 1;
			}
			if ((indexA < 0) || (indexB < 0) || (indexA >= sequence.Count) ||
				(indexB >= sequence.Count))
			{
				Log(">>Line: highlight P1 and P2 (two point lines), or click P1 then >>Line");
				return;
			}
			poseA = sequence[indexA];
			poseB = sequence[indexB];
			Log(">>Line pick " + poseA.Name + " -> " + poseB.Name
				+ "  (sel=" + picked.Length.ToString(CultureInfo.InvariantCulture)
				+ " lines, idx " + indexA.ToString(CultureInfo.InvariantCulture)
				+ "+" + indexB.ToString(CultureInfo.InvariantCulture) + ")");
			GoToPoseIndex(indexA, false);
			StartJointLinePlay(poseA, poseB);
		}

		private void StartJointLinePlay(NamedPose poseA, NamedPose poseB)
		{
			float feedRate = poseA.Feed;
			ArmKinematics.StickFigure figA = ArmKinematics.Forward(poseA.Pose);
			ArmKinematics.StickFigure figB = ArmKinematics.Forward(poseB.Pose);
			float dx = figB.Wrist.X - figA.Wrist.X;
			float dy = figB.Wrist.Y - figA.Wrist.Y;
			float dz = figB.Wrist.Z - figA.Wrist.Z;
			float lenMm = (float)Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));

			if (feedRate < 1.0f)
				feedRate = feed.ValueDeg;
			if (feedRate < 1.0f)
				feedRate = 40.0f;
			StopPosePlay(false);
			StopGcodePlay(false);
			StopLinePlay(false);
			jointMode.Checked = true;
			robot.EnqueueLine("G90");
			robot.EnqueueLine("M211 S0");
			robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
				"G0 X{0:0.000} Y{1:0.000} Z{2:0.000} A{3:0.000} F{4:0.000}",
				JointWordFromMachine('X', poseA.Pose.J1Deg),
				JointWordFromMachine('Y', poseA.Pose.J2Deg),
				JointWordFromMachine('Z', poseA.Pose.J3Deg),
				JointWordFromMachine('A', poseA.Pose.J4Deg), feedRate));
			/* One Cartesian G0: 743 interpolates 1 mm wrist chords on-board.
			   Do not send a G0 per millimetre (those were dropped). */
			robot.EnqueueLine(FormatCartG0S1(figB.Wrist, feedRate));
			{
				applyingFeedback = true;
				j1.ValueDeg = poseB.Pose.J1Deg;
				j2.ValueDeg = poseB.Pose.J2Deg;
				j3.ValueDeg = poseB.Pose.J3Deg;
				j4.ValueDeg = poseB.Pose.J4Deg;
				applyingFeedback = false;
				UpdateViewFromSliders();
			}
			try
			{
				File.WriteAllText(segLogPath,
					">>Line " + poseA.Name + " -> " + poseB.Name + Environment.NewLine);
			}
			catch
			{
			}
			Log(">>Line " + poseA.Name + " -> " + poseB.Name
				+ "  " + lenMm.ToString("0.0", CultureInfo.InvariantCulture)
				+ " mm wrist  743 CART 1 mm chords  to X="
				+ figB.Wrist.X.ToString("0.0", CultureInfo.InvariantCulture)
				+ " Y=" + figB.Wrist.Y.ToString("0.0", CultureInfo.InvariantCulture)
				+ " Z=" + figB.Wrist.Z.ToString("0.0", CultureInfo.InvariantCulture));
		}

		private void OnLinePlayTick()
		{
			/* Line G0s are dumped in StartJointLinePlay so the 743 can splice. */
		}

		private void StopLinePlay(bool abortMotion)
		{
			linePlayIndex = -1;
			linePlay.Clear();
			if ((playIndex < 0) && (posePlayIndex < 0))
				playTimer.Stop();
			if (abortMotion)
				robot.Abort();
		}

		private void HighlightPoseIndex(int poseIndex)
		{
			string[] raw;
			int lineIndex;
			int poseAt;
			int start;
			int length;
			ColorizePoseBox();
			raw = poseBox.Lines;
			poseAt = -1;
			for (lineIndex = 0; lineIndex < raw.Length; lineIndex++)
			{
				NamedPose parsed;
				if (!TryParsePoseLine(raw[lineIndex], out parsed))
					continue;
				poseAt++;
				if (poseAt != poseIndex)
					continue;
				start = poseBox.GetFirstCharIndexFromLine(lineIndex);
				if (start < 0)
					return;
				length = raw[lineIndex].Length;
				if (length < 1)
					length = 1;
				poseBox.Select(start, length);
				poseBox.SelectionBackColor = Color.FromArgb(255, 220, 120);
				poseBox.ScrollToCaret();
				return;
			}
		}

		private void OnPlayPoses(object sender, EventArgs e)
		{
			if ((posePlayIndex >= 0) || (playIndex >= 0) || (linePlayIndex >= 0))
				return;
			if (!robot.IsOpen)
			{
				Log("Point Play: not connected");
				return;
			}
			SyncSequenceFromBox();
			if (sequence.Count < 1)
			{
				Log("Point Play: no points");
				return;
			}
			if (posePlayButton != null)
				posePlayButton.Enabled = false;
			poseBox.ReadOnly = true;
			posePlayIndex = 0;
			playSentAt = DateTime.MinValue;
			playTimer.Start();
			Log("Point Play " + sequence.Count.ToString(CultureInfo.InvariantCulture) + " points");
		}

		private void OnStopPoses(object sender, EventArgs e)
		{
			StopLinePlay(false);
			StopPosePlay(true);
		}

		private void StopPosePlay(bool abortMotion)
		{
			posePlayIndex = -1;
			if (poseBox != null)
				poseBox.ReadOnly = false;
			if (posePlayButton != null)
				posePlayButton.Enabled = true;
			ColorizePoseBox();
			if ((playIndex < 0) && (linePlayIndex < 0))
				playTimer.Stop();
			if (abortMotion)
				robot.Abort();
		}

		private void OnGoGcodeLine(object sender, EventArgs e)
		{
			int lineIndex;
			string word;
			if (!robot.IsOpen)
			{
				Log(">>Line: not connected");
				return;
			}
			if (gcodeBox.Lines.Length < 1)
				return;
			lineIndex = gcodeBox.GetLineFromCharIndex(gcodeBox.SelectionStart);
			if ((lineIndex < 0) || (lineIndex >= gcodeBox.Lines.Length))
				return;
			word = StripGcodeComment(gcodeBox.Lines[lineIndex]);
			if (word.Length < 1)
			{
				Log(">>Line: empty / comment");
				return;
			}
			HighlightGcodeRawLine(lineIndex);
			robot.EnqueueLine(word);
			Log(">>Line " + word);
		}

		private void OnPlay(object sender, EventArgs e)
		{
			if ((playIndex >= 0) || (posePlayIndex >= 0) || (linePlayIndex >= 0))
				return;
			if (!robot.IsOpen)
			{
				Log("G-code Play: not connected");
				return;
			}
			EnsureM0AfterMoves();
			if (BuildGcodePlay() == 0)
			{
				Log("G-code Play: no commands");
				return;
			}
			robot.Resume(); /* clear a leftover M0 so the first G0 can run */
			gcodeHostPaused = false;
			gcodeWaitHome = false;
			gcodeBox.ReadOnly = true;
			if (gcodeRunButton != null)
				gcodeRunButton.Enabled = false;
			playIndex = 0;
			playSentAt = DateTime.MinValue;
			HighlightGcodeRawLine(gcodePlayRawIndex[0]);
			playTimer.Start();
			Log("G-code Run " + gcodePlayWords.Length.ToString(CultureInfo.InvariantCulture)
				+ " lines — M0 holds; Resume 0x01 to continue");
		}

		private void OnStopPlay(object sender, EventArgs e)
		{
			StopLinePlay(false);
			StopGcodePlay(true);
		}

		private void StopGcodePlay(bool abortMotion)
		{
			playIndex = -1;
			gcodeHostPaused = false;
			gcodeWaitHome = false;
			if (gcodeBox != null)
				gcodeBox.ReadOnly = false;
			if (gcodeRunButton != null)
				gcodeRunButton.Enabled = true;
			ClearGcodeHighlight();
			if ((posePlayIndex < 0) && (linePlayIndex < 0))
				playTimer.Stop();
			if (abortMotion)
				robot.Abort();
		}

		private static bool GcodeLineIsMove(string line)
		{
			string t;
			if (string.IsNullOrEmpty(line))
				return false;
			t = line.TrimStart();
			if (t.Length < 2)
				return false;
			if ((t[0] != 'G') && (t[0] != 'g'))
				return false;
			return (t[1] == '0') || (t[1] == '1');
		}

		private static bool IsG28Line(string line)
		{
			string n;
			if (string.IsNullOrEmpty(line))
				return false;
			n = line.TrimStart();
			if (n.Length < 3)
				return false;
			if ((n[0] != 'G') && (n[0] != 'g'))
				return false;
			return n.StartsWith("G28", StringComparison.OrdinalIgnoreCase);
		}

		private static bool IsM0Line(string line)
		{
			string n;
			if (string.IsNullOrEmpty(line))
				return false;
			n = line.TrimStart();
			if (n.Length < 2)
				return false;
			if ((n[0] != 'M') && (n[0] != 'm'))
				return false;
			if (n[1] != '0')
				return false;
			if ((n.Length > 2) && char.IsDigit(n[2]))
				return false;
			return true;
		}

		private bool NextGcodePlayIsM0(int index)
		{
			if ((gcodePlayWords == null) || ((index + 1) >= gcodePlayWords.Length))
				return false;
			return IsM0Line(gcodePlayWords[index + 1]);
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
			gcodeHlStart = start;
			gcodeHlLen = length;
			gcodeBox.ScrollToCaret();
		}

		private void ClearGcodeHighlight()
		{
			if (gcodeBox == null)
				return;
			if ((gcodeHlStart >= 0) && (gcodeHlStart < gcodeBox.TextLength))
			{
				int n = gcodeHlLen;
				if ((gcodeHlStart + n) > gcodeBox.TextLength)
					n = gcodeBox.TextLength - gcodeHlStart;
				gcodeBox.Select(gcodeHlStart, n);
				gcodeBox.SelectionBackColor = gcodeBox.BackColor;
			}
			gcodeHlStart = -1;
			gcodeHlLen = 0;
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
			if (linePlayIndex >= 0)
			{
				OnLinePlayTick();
				return;
			}
			if (posePlayIndex >= 0)
			{
				OnPosePlayTick();
				return;
			}
			if ((gcodePlayWords == null) || (playIndex < 0) ||
				(playIndex >= gcodePlayWords.Length))
			{
				if (playIndex >= 0)
				{
					StopGcodePlay(false);
					statusQueue.Text = "G-code done";
				}
				return;
			}
			if (gcodeHostPaused || gcodeWaitHome)
				return;
			if (robot.IsBusy)
				return;
			HighlightGcodeRawLine(gcodePlayRawIndex[playIndex]);
			robot.EnqueueLine(gcodePlayWords[playIndex]);
			playSentAt = DateTime.UtcNow;
			if (IsG28Line(gcodePlayWords[playIndex]))
			{
				playIndex++;
				gcodeWaitHome = true;
				playTimer.Stop();
				statusQueue.Text = "G28 — holding G-code";
				Log("G28 running — later G-code waits for HOME DONE");
				return;
			}
			if (IsM0Line(gcodePlayWords[playIndex]))
			{
				playIndex++;
				PauseHostAtM0();
				return;
			}
			if (GcodeLineIsMove(gcodePlayWords[playIndex]) &&
				!NextGcodePlayIsM0(playIndex))
			{
				robot.EnqueueLine("M0");
				playIndex++;
				PauseHostAtM0();
				return;
			}
			playIndex++;
		}

		private void PauseHostAtM0()
		{
			gcodeHostPaused = true;
			playTimer.Stop();
			statusQueue.Text = "M0 pause — Resume 0x01";
			Log("M0 pause — press Resume 0x01");
		}

		private void OnResumeGcode(object sender, EventArgs e)
		{
			robot.Resume();
			if (!gcodeHostPaused || (playIndex < 0))
				return;
			gcodeHostPaused = false;
			playTimer.Start();
			Log("Resume G-code");
		}

		private void OnPosePlayTick()
		{
			int dwellMs;
			if (posePlayIndex >= sequence.Count)
			{
				StopPosePlay(false);
				statusQueue.Text = "Points done";
				return;
			}
			if (robot.IsBusy)
				return;
			GoToPoseIndex(posePlayIndex, true);
			HighlightPoseIndex(posePlayIndex);
			/* G4 waits for the G0 to finish on the 743, then dwells.
			   Host ACK is not motion-done; without G4, P2 spliced onto P1. */
			dwellMs = (int)((double)dwellBox.Value * 1000.0);
			if (dwellMs < 1)
				dwellMs = 1;
			robot.EnqueueLine(string.Format(CultureInfo.InvariantCulture,
				"G4 P{0}", dwellMs));
			playSentAt = DateTime.UtcNow;
			posePlayIndex++;
		}

		private void OnPumpThread(object state)
		{
			try
			{
				robot.Pump();
				File.WriteAllText(Path.Combine(Path.GetTempPath(), "RoboSharpControl.heartbeat"),
					DateTime.UtcNow.ToString("o", CultureInfo.InvariantCulture));
			}
			catch (Exception)
			{
				/* UI tick writes the same file */
			}
		}

		private void OnPumpTick(object sender, EventArgs e)
		{
			try
			{
				string jogPath = Path.Combine(Path.GetTempPath(), "RoboSharpJog.txt");
				if (File.Exists(jogPath))
				{
					string jog = File.ReadAllText(jogPath);
					File.Delete(jogPath);
					string[] jogLines = jog.Split(new char[] { '\r', '\n' },
						StringSplitOptions.RemoveEmptyEntries);
					int jogIndex;
					for (jogIndex = 0; jogIndex < jogLines.Length; jogIndex++)
						robot.EnqueueLine(jogLines[jogIndex].Trim());
					Log("jog-file " + jog.Replace("\r", " ").Replace("\n", " "));
				}
				robot.Pump();
				if (linePlayIndex >= 0)
					statusQueue.Text = "Line " + linePlayIndex.ToString(CultureInfo.InvariantCulture)
						+ "/" + linePlay.Count.ToString(CultureInfo.InvariantCulture)
						+ " Q " + robot.QueuedCount.ToString(CultureInfo.InvariantCulture);
				else if (posePlayIndex >= 0)
					statusQueue.Text = "Points " + posePlayIndex.ToString(CultureInfo.InvariantCulture)
						+ "/" + sequence.Count.ToString(CultureInfo.InvariantCulture)
						+ " Q " + robot.QueuedCount.ToString(CultureInfo.InvariantCulture);
				else if ((playIndex >= 0) && (gcodePlayWords != null))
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
			SafeInvoke(delegate
			{
				if (!string.IsNullOrEmpty(line) && line.StartsWith(">PC:", StringComparison.Ordinal))
				{
					ApplyPulseLine(line);
					if (line.IndexOf("ZERO", StringComparison.OrdinalIgnoreCase) < 0
						&& line.IndexOf("TXFAIL", StringComparison.OrdinalIgnoreCase) < 0)
						return;
				}
				if (!string.IsNullOrEmpty(line) && line.StartsWith(">PW:", StringComparison.Ordinal))
				{
					ApplyPwmLine(line);
					return;
				}
				if (!string.IsNullOrEmpty(line) && line.StartsWith(">PO:", StringComparison.Ordinal))
				{
					ApplyPoJoint(line, 'B', j5);
					ApplyPoJoint(line, 'C', j6);
				}
				if (!string.IsNullOrEmpty(line) && line.IndexOf("COMPARE", StringComparison.Ordinal) >= 0
					&& (pulseFoot != null))
					pulseFoot.Text = line;
				Log(line);
				if ((line.IndexOf(">HOME:", StringComparison.OrdinalIgnoreCase) >= 0) &&
					(line.IndexOf("DONE", StringComparison.OrdinalIgnoreCase) >= 0))
					OnHomeDoneFromRobot();
			});
		}

		private void OnHomeDoneFromRobot()
		{
			if (!gcodeWaitHome || (playIndex < 0))
				return;
			gcodeWaitHome = false;
			playTimer.Start();
			Log("HOME DONE — G-code continues");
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
				if ((playIndex >= 0) || (posePlayIndex >= 0) || (linePlayIndex >= 0))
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
			if (!string.IsNullOrEmpty(text)
				&& (text.StartsWith(">SEG:", StringComparison.Ordinal)
					|| text.StartsWith(">CART:", StringComparison.Ordinal)
					|| text.StartsWith(">LN:", StringComparison.Ordinal)
					|| text.StartsWith(">CAN:", StringComparison.Ordinal)
					|| text.StartsWith(">>Line", StringComparison.Ordinal)))
			{
				try
				{
					File.AppendAllText(segLogPath, text + Environment.NewLine);
				}
				catch
				{
				}
			}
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
			if (text.StartsWith("SOAP TX:", StringComparison.Ordinal)
				|| text.StartsWith(">SOAP:", StringComparison.Ordinal)
				|| text.StartsWith("SOAP RX:", StringComparison.Ordinal))
				return Color.FromArgb(180, 220, 90);
			if (text.StartsWith(">CAN:", StringComparison.Ordinal)
				|| text.StartsWith(">LN:", StringComparison.Ordinal)
				|| text.StartsWith(">SEG:", StringComparison.Ordinal)
				|| text.StartsWith(">CART:", StringComparison.Ordinal))
				return Color.FromArgb(255, 180, 60);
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
			StringBuilder shown;
			string[] lines;
			int lineIndex;
			if (poseBox == null)
				return;
			if (!File.Exists(sequencePath))
			{
				poseBox.Text = "; Saved points. Save pose appends a line. Edit freely."
					+ Environment.NewLine;
				ColorizePoseBox();
				return;
			}
			lines = File.ReadAllLines(sequencePath);
			shown = new StringBuilder();
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
			{
				NamedPose item;
				string raw = lines[lineIndex];
				if (TryParsePoseLine(raw, out item))
					shown.AppendLine(FormatPoseLine(item));
				else
					shown.AppendLine(raw);
			}
			poseBox.Text = shown.ToString();
			SyncSequenceFromBox();
			ColorizePoseBox();
		}

		private static string DefaultGcode()
		{
			return
				"; Home first. Cartesian mm = straight line. Joint G0 is an arc." + Environment.NewLine +
				"; Comments start with ; and are not sent." + Environment.NewLine +
				"M211 S1" + Environment.NewLine +
				"G90" + Environment.NewLine +
				"G0 X0 Y250 Z0 F30" + Environment.NewLine +
				"M0" + Environment.NewLine +
				"G0 X80 Y250 Z0 F30" + Environment.NewLine +
				"M0" + Environment.NewLine +
				"M211 S0" + Environment.NewLine;
		}

		private void LoadGcode()
		{
			if (File.Exists(gcodePath))
				gcodeBox.Text = File.ReadAllText(gcodePath);
			else
				gcodeBox.Text = DefaultGcode();
			EnsureM0AfterMoves();
			ColorizeGcode();
		}

		private void EnsureM0AfterMoves()
		{
			string[] raw;
			StringBuilder sb;
			int lineIndex;
			int caret;
			if (gcodeBox == null)
				return;
			raw = gcodeBox.Lines;
			sb = new StringBuilder();
			for (lineIndex = 0; lineIndex < raw.Length; lineIndex++)
			{
				string stripped;
				sb.AppendLine(raw[lineIndex]);
				stripped = StripGcodeComment(raw[lineIndex]);
				if (!GcodeLineIsMove(stripped))
					continue;
				if (NextVisibleGcodeIsM0(raw, lineIndex))
					continue;
				sb.AppendLine("M0");
			}
			caret = gcodeBox.SelectionStart;
			gcodeBox.Text = sb.ToString();
			if (caret > gcodeBox.TextLength)
				caret = gcodeBox.TextLength;
			gcodeBox.SelectionStart = caret;
			ColorizeGcode();
		}

		private static bool NextVisibleGcodeIsM0(string[] raw, int afterIndex)
		{
			int look;
			string n;
			for (look = afterIndex + 1; look < raw.Length; look++)
			{
				n = StripGcodeComment(raw[look]).TrimStart();
				if (n.Length < 1)
					continue;
				if ((n[0] != 'M') && (n[0] != 'm'))
					return false;
				if ((n.Length < 2) || (n[1] != '0'))
					return false;
				if ((n.Length > 2) && char.IsDigit(n[2]))
					return false;
				return true;
			}
			return false;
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

		private void OnSavePoseFile(object sender, EventArgs e)
		{
			SaveFileDialog dlg = new SaveFileDialog();
			dlg.Title = "Save points";
			dlg.Filter = "Points (*.txt;*.pts)|*.txt;*.pts|All files (*.*)|*.*";
			dlg.DefaultExt = "txt";
			dlg.FileName = Path.GetFileName(lastPoseFile);
			dlg.InitialDirectory = Path.GetDirectoryName(lastPoseFile);
			if (dlg.ShowDialog(this) != DialogResult.OK)
				return;
			SyncSequenceFromBox();
			File.WriteAllText(dlg.FileName, poseBox.Text);
			lastPoseFile = dlg.FileName;
			SaveSequence();
			Log("Points saved " + dlg.FileName);
		}

		private void OnLoadPoseFile(object sender, EventArgs e)
		{
			OpenFileDialog dlg = new OpenFileDialog();
			dlg.Title = "Load points";
			dlg.Filter = "Points (*.txt;*.pts)|*.txt;*.pts|All files (*.*)|*.*";
			dlg.FileName = Path.GetFileName(lastPoseFile);
			dlg.InitialDirectory = Path.GetDirectoryName(lastPoseFile);
			if (dlg.ShowDialog(this) != DialogResult.OK)
				return;
			poseBox.Text = File.ReadAllText(dlg.FileName);
			lastPoseFile = dlg.FileName;
			SyncSequenceFromBox();
			ColorizePoseBox();
			SaveSequence();
			Log("Points loaded " + dlg.FileName);
		}

		private void SaveSequence()
		{
			if (poseBox == null)
				return;
			SyncSequenceFromBox();
			File.WriteAllText(sequencePath, poseBox.Text);
		}

		private static string FormatPoseLine(NamedPose item)
		{
			return string.Format(CultureInfo.InvariantCulture,
				"{0}  J1={1:0.000}  J2={2:0.000}  J3={3:0.000}  J4={4:0.000}  G={5:0.000}  F={6:0.000}",
				item.Name, item.Pose.J1Deg, item.Pose.J2Deg, item.Pose.J3Deg,
				item.Pose.J4Deg, item.Pose.Grip, item.Feed);
		}

		private void SyncSequenceFromBox()
		{
			string[] raw;
			int lineIndex;
			sequence.Clear();
			if (poseBox == null)
				return;
			raw = poseBox.Lines;
			for (lineIndex = 0; lineIndex < raw.Length; lineIndex++)
			{
				NamedPose item;
				if (!TryParsePoseLine(raw[lineIndex], out item))
					continue;
				sequence.Add(item);
			}
		}

		private static bool TryParsePoseLine(string raw, out NamedPose item)
		{
			string[] parts;
			item = default(NamedPose);
			item.Name = "P";
			item.Feed = 40.0f;
			if (string.IsNullOrEmpty(raw))
				return false;
			raw = raw.Trim();
			if (raw.StartsWith(";", StringComparison.Ordinal))
				return false;
			if (raw.IndexOf(',') >= 0)
			{
				parts = raw.Split(',');
				if (parts.Length < 6)
					return false;
				item.Name = parts[0].Trim();
				item.Pose.J1Deg = ParseF(parts[1]);
				item.Pose.J2Deg = ParseF(parts[2]);
				item.Pose.J3Deg = ParseF(parts[3]);
				item.Pose.J4Deg = ParseF(parts[4]);
				item.Pose.Grip = ParseF(parts[5]);
				if (parts.Length > 6)
					item.Feed = ParseF(parts[6]);
				return item.Name.Length > 0;
			}
			parts = raw.Split(new char[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
			if (parts.Length < 2)
				return false;
			item.Name = parts[0];
			int tokenIndex;
			for (tokenIndex = 1; tokenIndex < parts.Length; tokenIndex++)
			{
				string token = parts[tokenIndex];
				int eq = token.IndexOf('=');
				string key;
				string val;
				if (eq <= 0)
					continue;
				key = token.Substring(0, eq).Trim().ToUpperInvariant();
				val = token.Substring(eq + 1).Trim();
				if (key == "J1")
					item.Pose.J1Deg = ParseF(val);
				else if (key == "J2")
					item.Pose.J2Deg = ParseF(val);
				else if (key == "J3")
					item.Pose.J3Deg = ParseF(val);
				else if (key == "J4")
					item.Pose.J4Deg = ParseF(val);
				else if ((key == "G") || (key == "GRIP"))
					item.Pose.Grip = ParseF(val);
				else if (key == "F")
					item.Feed = ParseF(val);
			}
			return true;
		}

		private void OnPoseTextChanged(object sender, EventArgs e)
		{
			if (poseColoring)
				return;
			ColorizePoseBox();
		}

		private void ColorizePoseBox()
		{
			int caret;
			int selLen;
			int pos;
			string text;
			if ((poseBox == null) || poseColoring)
				return;
			poseColoring = true;
			caret = poseBox.SelectionStart;
			selLen = poseBox.SelectionLength;
			text = poseBox.Text;
			poseBox.SelectAll();
			poseBox.SelectionColor = Color.FromArgb(230, 230, 230);
			poseBox.SelectionBackColor = Color.Black;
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
					poseBox.Select(pos, endAt - pos);
					poseBox.SelectionColor = Color.FromArgb(110, 190, 110);
					pos = endAt;
					continue;
				}
				if (!GcodeWordStartsHere(text, pos) || !char.IsLetter(ch))
				{
					pos++;
					continue;
				}
				endAt = GcodeWordEnd(text, pos);
				if ((ch == 'P') || (ch == 'p'))
					ink = Color.FromArgb(80, 210, 255);
				else if ((ch == 'J') || (ch == 'j') || IsGcodeAxisLetter(ch) ||
					(ch == 'G') || (ch == 'g') || (ch == 'F') || (ch == 'f'))
					ink = Color.FromArgb(180, 230, 120);
				else
					ink = Color.FromArgb(230, 230, 230);
				poseBox.Select(pos, endAt - pos);
				poseBox.SelectionColor = ink;
				pos = endAt;
			}
			if (caret > poseBox.TextLength)
				caret = poseBox.TextLength;
			poseBox.Select(caret, selLen);
			poseColoring = false;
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
			if (pumpThread != null)
				pumpThread.Dispose();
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
