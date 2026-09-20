using System;
using System.Globalization;
using System.IO;

namespace RoboSharpControl
{
	internal sealed class AppSettings
	{
		public string LastPort = "";
		public float PlayDwellSec = 1.5f;
		public int WindowX = int.MinValue;
		public int WindowY;
		public int WindowW;
		public int WindowH;
		public int WindowMaximized;
		public string SplitDistances = "";

		private static string PathName()
		{
			string dir = System.IO.Path.Combine(
				Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData),
				"RoboSharpControl");
			Directory.CreateDirectory(dir);
			return System.IO.Path.Combine(dir, "settings.txt");
		}

		public static AppSettings Load()
		{
			AppSettings s = new AppSettings();
			string path = PathName();
			if (!File.Exists(path))
				return s;
			string[] lines = File.ReadAllLines(path);
			int i;
			for (i = 0; i < lines.Length; i++)
			{
				string line = lines[i];
				int eq = line.IndexOf('=');
				if (eq <= 0)
					continue;
				string key = line.Substring(0, eq).Trim();
				string val = line.Substring(eq + 1).Trim();
				if (key == "LastPort")
					s.LastPort = val;
				if (key == "PlayDwellSec")
				{
					float dwell;
					if (float.TryParse(val, NumberStyles.Float, CultureInfo.InvariantCulture, out dwell))
						s.PlayDwellSec = dwell;
				}
				if (key == "WindowX")
					s.WindowX = ParseI(val, s.WindowX);
				if (key == "WindowY")
					s.WindowY = ParseI(val, s.WindowY);
				if (key == "WindowW")
					s.WindowW = ParseI(val, s.WindowW);
				if (key == "WindowH")
					s.WindowH = ParseI(val, s.WindowH);
				if (key == "WindowMaximized")
					s.WindowMaximized = ParseI(val, 0);
				if (key == "SplitDistances")
					s.SplitDistances = val;
			}
			return s;
		}

		public void Save()
		{
			File.WriteAllText(PathName(),
				"LastPort=" + LastPort + "\r\n" +
				"PlayDwellSec=" + PlayDwellSec.ToString("0.000", CultureInfo.InvariantCulture) + "\r\n" +
				"WindowX=" + WindowX.ToString(CultureInfo.InvariantCulture) + "\r\n" +
				"WindowY=" + WindowY.ToString(CultureInfo.InvariantCulture) + "\r\n" +
				"WindowW=" + WindowW.ToString(CultureInfo.InvariantCulture) + "\r\n" +
				"WindowH=" + WindowH.ToString(CultureInfo.InvariantCulture) + "\r\n" +
				"WindowMaximized=" + WindowMaximized.ToString(CultureInfo.InvariantCulture) + "\r\n" +
				"SplitDistances=" + SplitDistances + "\r\n");
		}

		private static int ParseI(string val, int fallback)
		{
			int n;
			if (!int.TryParse(val, NumberStyles.Integer, CultureInfo.InvariantCulture, out n))
				return fallback;
			return n;
		}
	}
}
