using System;
using System.Globalization;
using System.IO;
using System.Text;

namespace RoboSharpControl
{
	internal sealed class AxisConfig
	{
		public char Letter;
		public string Title;
		public float PulsesPerUnit = 80.0f;
		public float VelocityDegPerSec = 100.0f; /* M203 units/s */
		public float AccelDegPerSec2 = 500.0f; /* M208 units/s^2 */
		public float MaxPulsePerSec = 8000.0f; /* max STEP rate; M210 = this / PPU */
		public float HomeOffsetDeg; /* home switch vs vertical; X typically -120 */
		public float TravelDeg = 300.0f; /* M91 degrees of rotation allowed */
		public float ServoUsPerDeg = 10.0f; /* servo M92: microseconds of PWM per degree */
		public float ServoZeroUs = 1500.0f; /* servo M216: PWM microseconds at 0 degrees */
		public float ServoTravelDeg = 191.0f; /* servo M91: full travel; slider is ± half */
		public int DirInvert; /* M94 0=CW 1=CCW */
		public int Home1Mode = 2; /* M93 0=act LOW 1=act HIGH 2=ignore */
		public int Home2Mode = 2; /* M98 same */
		public int DriveMode; /* M212 0=Stepper 1=Servo */

		public static AxisConfig[] Defaults()
		{
			return new AxisConfig[]
			{
				Make('X', "X  Base"),
				Make('Y', "Y  Shoulder"),
				Make('Z', "Z  Elbow"),
				Make('A', "A  Wrist"),
				Make('B', "B  J5"),
				Make('C', "C  J6")
			};
		}

		private static AxisConfig Make(char letter, string title)
		{
			AxisConfig a = new AxisConfig();
			a.Letter = letter;
			a.Title = title;
			if (letter == 'X')
				a.HomeOffsetDeg = -120.0f;
			return a;
		}

		public static string FilePath()
		{
			string dir = Path.Combine(
				Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData),
				"RoboSharpControl");
			Directory.CreateDirectory(dir);
			return Path.Combine(dir, "axis.txt");
		}

		public static void Load(AxisConfig[] axes)
		{
			Load(axes, FilePath());
			KinConfig.Load();
		}

		public static void Load(AxisConfig[] axes, string path)
		{
			if (!File.Exists(path))
				return;
			string[] lines = File.ReadAllLines(path);
			int lineIndex;
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
			{
				string line = lines[lineIndex].Trim();
				int dot = line.IndexOf('.');
				int eq = line.IndexOf('=');
				if ((dot <= 0) || (eq <= dot))
					continue;
				char letter = line[0];
				string key = line.Substring(dot + 1, eq - dot - 1);
				string val = line.Substring(eq + 1);
				AxisConfig axis = Find(axes, letter);
				if (axis == null)
					continue;
				if (key == "ppu")
					axis.PulsesPerUnit = ParseF(val, axis.PulsesPerUnit, true);
				if (key == "dir")
					axis.DirInvert = ParseI(val, 0, 1);
				if (key == "h1")
					axis.Home1Mode = ParseI(val, 0, 2);
				if (key == "h2")
					axis.Home2Mode = ParseI(val, 0, 2);
				if (key == "drv")
					axis.DriveMode = ParseI(val, 0, 1);
				if (key == "vel")
					axis.VelocityDegPerSec = ParseF(val, axis.VelocityDegPerSec, true);
				if (key == "acc")
					axis.AccelDegPerSec2 = ParseF(val, axis.AccelDegPerSec2, true);
				if (key == "pps")
					axis.MaxPulsePerSec = ParseF(val, axis.MaxPulsePerSec, true);
				if (key == "hoff")
					axis.HomeOffsetDeg = ParseF(val, axis.HomeOffsetDeg, false);
				if (key == "trav")
					axis.TravelDeg = ParseF(val, axis.TravelDeg, true);
				if (key == "sus")
					axis.ServoUsPerDeg = ParseF(val, axis.ServoUsPerDeg, true);
				if (key == "szero")
					axis.ServoZeroUs = ParseF(val, axis.ServoZeroUs, true);
				if (key == "strav")
					axis.ServoTravelDeg = ParseF(val, axis.ServoTravelDeg, true);
			}
			KinConfig.LoadFromLines(lines);
		}

		public static void Save(AxisConfig[] axes)
		{
			Save(axes, FilePath());
			KinConfig.Save();
		}

		public static void Save(AxisConfig[] axes, string path)
		{
			StringBuilder sb = new StringBuilder();
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				AxisConfig a = axes[axisIndex];
				sb.Append(a.Letter);
				sb.Append(".ppu=");
				sb.AppendLine(a.PulsesPerUnit.ToString("0.###", CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".dir=");
				sb.AppendLine(a.DirInvert.ToString(CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".h1=");
				sb.AppendLine(a.Home1Mode.ToString(CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".h2=");
				sb.AppendLine(a.Home2Mode.ToString(CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".drv=");
				sb.AppendLine(a.DriveMode.ToString(CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".vel=");
				sb.AppendLine(a.VelocityDegPerSec.ToString("0.###", CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".acc=");
				sb.AppendLine(a.AccelDegPerSec2.ToString("0.###", CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".pps=");
				sb.AppendLine(a.MaxPulsePerSec.ToString("0.###", CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".hoff=");
				sb.AppendLine(a.HomeOffsetDeg.ToString("0.###", CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".trav=");
				sb.AppendLine(a.TravelDeg.ToString("0.###", CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".sus=");
				sb.AppendLine(a.ServoUsPerDeg.ToString("0.###", CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".szero=");
				sb.AppendLine(a.ServoZeroUs.ToString("0.###", CultureInfo.InvariantCulture));
				sb.Append(a.Letter);
				sb.Append(".strav=");
				sb.AppendLine(a.ServoTravelDeg.ToString("0.###", CultureInfo.InvariantCulture));
			}
			KinConfig k = KinConfig.Current;
			sb.Append("erect=");
			sb.AppendLine(k.ErectLengthMm.ToString("0.###", CultureInfo.InvariantCulture));
			sb.Append("shoulderZ=");
			sb.AppendLine(k.ShoulderZMm.ToString("0.###", CultureInfo.InvariantCulture));
			sb.Append("upperArm=");
			sb.AppendLine(k.UpperArmMm.ToString("0.###", CultureInfo.InvariantCulture));
			sb.Append("forearm=");
			sb.AppendLine(k.ForearmMm.ToString("0.###", CultureInfo.InvariantCulture));
			sb.Append("wrist=");
			sb.AppendLine(k.WristMm.ToString("0.###", CultureInfo.InvariantCulture));
			File.WriteAllText(path, sb.ToString());
		}

		public bool IsServo
		{
			get { return DriveMode != 0; }
		}

		public float SliderMinDeg
		{
			get
			{
				float halfTravel;
				if (!IsServo)
					return -180.0f;
				halfTravel = ServoTravelDeg * 0.5f;
				if (halfTravel < 0.5f)
					halfTravel = 0.5f;
				return -halfTravel;
			}
		}

		public float SliderMaxDeg
		{
			get { return IsServo ? -SliderMinDeg : 180.0f; }
		}

		/* Angle whose PWM is the negative end: 500 µs CW, 2500 µs CCW. */
		public float NegativeLimitDeg()
		{
			float usPerDeg;
			float pulseSign;
			float negativePulse;

			usPerDeg = ServoUsPerDeg;
			if (usPerDeg < 0.01f)
				usPerDeg = 10.0f;
			pulseSign = (DirInvert == 0) ? 1.0f : -1.0f;
			negativePulse = (DirInvert == 0) ? 500.0f : 2500.0f;
			return (negativePulse - ServoZeroUs) / (pulseSign * usPerDeg);
		}

		private static AxisConfig Find(AxisConfig[] axes, char letter)
		{
			int axisIndex;
			for (axisIndex = 0; axisIndex < axes.Length; axisIndex++)
			{
				if (axes[axisIndex].Letter == letter)
					return axes[axisIndex];
			}
			return null;
		}

		private static float ParseF(string s, float fallback, bool positiveOnly)
		{
			float v;
			if (!float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out v))
				return fallback;
			if (positiveOnly && (v <= 0.0f))
				return fallback;
			return v;
		}

		private static int ParseI(string s, int lo, int hi)
		{
			int v;
			if (!int.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out v))
				return lo;
			if (v < lo)
				return lo;
			if (v > hi)
				return hi;
			return v;
		}
	}

	internal sealed class KinConfig
	{
		public float ErectLengthMm = 780.0f;
		public float ShoulderZMm = 190.0f;
		public float UpperArmMm = 320.0f;
		public float ForearmMm = 230.0f;
		public float WristMm = 40.0f;

		public static readonly KinConfig Current = new KinConfig();

		public static string FilePath()
		{
			string dir = Path.Combine(
				Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData),
				"RoboSharpControl");
			Directory.CreateDirectory(dir);
			return Path.Combine(dir, "kin.txt");
		}

		public static void Load()
		{
			string path = FilePath();
			if (!File.Exists(path))
			{
				ArmKinematics.ApplyLengths(Current.ErectLengthMm, Current.ShoulderZMm,
					Current.UpperArmMm, Current.ForearmMm, Current.WristMm);
				return;
			}
			LoadFromLines(File.ReadAllLines(path));
		}

		public static void LoadFromLines(string[] lines)
		{
			KinConfig k = Current;
			int lineIndex;
			if (lines == null)
				return;
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
			{
				string line = lines[lineIndex];
				int eq = line.IndexOf('=');
				if (eq <= 0)
					continue;
				string key = line.Substring(0, eq).Trim();
				string val = line.Substring(eq + 1).Trim();
				if (key == "erect")
					k.ErectLengthMm = ParseMm(val, k.ErectLengthMm);
				if (key == "shoulderZ")
					k.ShoulderZMm = ParseMm(val, k.ShoulderZMm);
				if (key == "upperArm")
					k.UpperArmMm = ParseMm(val, k.UpperArmMm);
				if (key == "forearm")
					k.ForearmMm = ParseMm(val, k.ForearmMm);
				if (key == "wrist")
					k.WristMm = ParseMm(val, k.WristMm);
			}
			ArmKinematics.ApplyLengths(k.ErectLengthMm, k.ShoulderZMm,
				k.UpperArmMm, k.ForearmMm, k.WristMm);
		}

		public static void Save()
		{
			KinConfig k = Current;
			File.WriteAllText(FilePath(),
				"erect=" + k.ErectLengthMm.ToString("0.###", CultureInfo.InvariantCulture) + "\r\n" +
				"shoulderZ=" + k.ShoulderZMm.ToString("0.###", CultureInfo.InvariantCulture) + "\r\n" +
				"upperArm=" + k.UpperArmMm.ToString("0.###", CultureInfo.InvariantCulture) + "\r\n" +
				"forearm=" + k.ForearmMm.ToString("0.###", CultureInfo.InvariantCulture) + "\r\n" +
				"wrist=" + k.WristMm.ToString("0.###", CultureInfo.InvariantCulture) + "\r\n");
		}

		private static float ParseMm(string s, float fallback)
		{
			float v;
			if (!float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out v))
				return fallback;
			if (v < 1.0f)
				return fallback;
			return v;
		}
	}
}
