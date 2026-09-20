using System;
using System.Globalization;
using System.IO;

namespace RoboSc01
{
	internal sealed class AppSettings
	{
		public string LastPort = "";
		public float PlayDwellSec = 1.5f;

		private static string PathName()
		{
			string dir = System.IO.Path.Combine(
				Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData),
				"RoboSc01");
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
			}
			return s;
		}

		public void Save()
		{
			File.WriteAllText(PathName(),
				"LastPort=" + LastPort + "\r\n" +
				"PlayDwellSec=" + PlayDwellSec.ToString("0.000", CultureInfo.InvariantCulture) + "\r\n");
		}
	}
}
