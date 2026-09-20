using System;
using System.Drawing;
using System.Globalization;
using System.Windows.Forms;

namespace RoboSc01
{
	internal sealed class SettingsPage : Panel
	{
		private readonly AxisConfig[] axes;
		private readonly NumericUpDown[] ppuBox;
		private readonly PolarityButton[] driveBox;
		private readonly PolarityButton[] dirBox;
		private readonly PolarityButton[] home1Box;
		private readonly PolarityButton[] home2Box;

		public event Action ApplyClicked;

		public SettingsPage(AxisConfig[] axisList)
		{
			axes = axisList;
			ppuBox = new NumericUpDown[axes.Length];
			driveBox = new PolarityButton[axes.Length];
			dirBox = new PolarityButton[axes.Length];
			home1Box = new PolarityButton[axes.Length];
			home2Box = new PolarityButton[axes.Length];
			Dock = DockStyle.Fill;
			BackColor = Color.FromArgb(245, 247, 250);
			Build();
			LoadFromConfig();
		}

		public void LoadFromConfig()
		{
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				ppuBox[axisIndex].Value = ClampDec((decimal)axes[axisIndex].PulsesPerUnit, ppuBox[axisIndex]);
				driveBox[axisIndex].Mode = axes[axisIndex].DriveMode;
				dirBox[axisIndex].Mode = axes[axisIndex].DirInvert;
				home1Box[axisIndex].Mode = axes[axisIndex].Home1Mode;
				home2Box[axisIndex].Mode = axes[axisIndex].Home2Mode;
			}
		}

		public void StoreToConfig()
		{
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				axes[axisIndex].PulsesPerUnit = (float)ppuBox[axisIndex].Value;
				axes[axisIndex].DriveMode = driveBox[axisIndex].Mode;
				axes[axisIndex].DirInvert = dirBox[axisIndex].Mode;
				axes[axisIndex].Home1Mode = home1Box[axisIndex].Mode;
				axes[axisIndex].Home2Mode = home2Box[axisIndex].Mode;
			}
		}

		public string[] BuildMcodes()
		{
			StoreToConfig();
			return new string[]
			{
				WordLine("M92", delegate(AxisConfig a) { return a.PulsesPerUnit.ToString("0.###", CultureInfo.InvariantCulture); }),
				WordLine("M212", delegate(AxisConfig a) { return a.DriveMode.ToString(CultureInfo.InvariantCulture); }),
				WordLine("M94", delegate(AxisConfig a) { return a.DirInvert.ToString(CultureInfo.InvariantCulture); }),
				WordLine("M93", delegate(AxisConfig a) { return a.Home1Mode.ToString(CultureInfo.InvariantCulture); }),
				WordLine("M98", delegate(AxisConfig a) { return a.Home2Mode.ToString(CultureInfo.InvariantCulture); })
			};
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
			Panel bottom = new Panel();
			bottom.Dock = DockStyle.Bottom;
			bottom.Height = 52;
			bottom.Padding = new Padding(12, 8, 12, 8);
			Button apply = new Button();
			apply.Text = "Apply to 743";
			apply.Font = UiStyle.Face;
			apply.Width = 140;
			apply.Height = 28;
			apply.Location = new Point(12, 8);
			apply.Click += delegate
			{
				StoreToConfig();
				AxisConfig.Save(axes);
				if (ApplyClicked != null)
					ApplyClicked();
			};
			Label hint = new Label();
			hint.Text = "MODE: Stepper=STEP+DIR, SERVO=PWM.  DIR: CW/CCW.  Home: Low/High/None.";
			hint.Font = UiStyle.Face;
			hint.AutoSize = false;
			hint.Location = new Point(160, 10);
			hint.Size = new Size(620, 32);
			bottom.Controls.Add(apply);
			bottom.Controls.Add(hint);

			TableLayoutPanel grid = new TableLayoutPanel();
			grid.Dock = DockStyle.Fill;
			grid.ColumnCount = 6;
			grid.RowCount = axes.Length + 1;
			grid.Padding = new Padding(12, 8, 12, 8);
			grid.AutoScroll = true;
			grid.GrowStyle = TableLayoutPanelGrowStyle.FixedSize;
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 110f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 110f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 110f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 110f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 110f));
			grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100f));
			grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 28f));
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
				grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 36f));

			grid.Controls.Add(Head("Axis"), 0, 0);
			grid.Controls.Add(Head("MODE"), 1, 0);
			grid.Controls.Add(Head("Pulses/deg"), 2, 0);
			grid.Controls.Add(Head("DIR"), 3, 0);
			grid.Controls.Add(Head("Home1"), 4, 0);
			grid.Controls.Add(Head("Home2"), 5, 0);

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
				ppu.Width = 96;
				ppu.Anchor = AnchorStyles.Left | AnchorStyles.Top;
				ppu.Margin = new Padding(2, 4, 2, 4);
				ppuBox[axisIndex] = ppu;

				PolarityButton drive = PolarityButton.MakeDrive();
				drive.Margin = new Padding(2, 4, 2, 4);
				driveBox[axisIndex] = drive;

				PolarityButton dir = new PolarityButton(false);
				dir.Margin = new Padding(2, 4, 2, 4);
				dirBox[axisIndex] = dir;

				PolarityButton h1 = new PolarityButton(true);
				h1.Margin = new Padding(2, 4, 2, 4);
				home1Box[axisIndex] = h1;

				PolarityButton h2 = new PolarityButton(true);
				h2.Margin = new Padding(2, 4, 2, 4);
				home2Box[axisIndex] = h2;

				grid.Controls.Add(name, 0, row);
				grid.Controls.Add(drive, 1, row);
				grid.Controls.Add(ppu, 2, row);
				grid.Controls.Add(dir, 3, row);
				grid.Controls.Add(h1, 4, row);
				grid.Controls.Add(h2, 5, row);
			}

			Controls.Add(grid);
			Controls.Add(bottom);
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
