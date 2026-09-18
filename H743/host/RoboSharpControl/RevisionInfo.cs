using System;
using System.IO;
using System.Text.RegularExpressions;

namespace RoboSharpControl
{
	internal static class RevisionInfo
	{
		public static string Title = "RoboSharpControl";
		public static string Revision = "V1.000";

		public static string Caption
		{
			get { return Title + " " + Revision; }
		}

		public static void Load()
		{
			string[] candidates = new string[]
			{
				Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "revisionHistory.h"),
				Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "revisionHistory.h")
			};
			int pathIndex;
			for (pathIndex = 0; pathIndex < candidates.Length; pathIndex++)
			{
				string path = Path.GetFullPath(candidates[pathIndex]);
				if (!File.Exists(path))
					continue;
				string[] lines = File.ReadAllLines(path);
				int lineIndex;
				for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
				{
					Match title = Regex.Match(lines[lineIndex], "#define\\s+APP_TITLE\\s+\"([^\"]+)\"");
					if (title.Success)
						Title = title.Groups[1].Value;
					Match rev = Regex.Match(lines[lineIndex], "#define\\s+APP_REVISION\\s+\"([^\"]+)\"");
					if (rev.Success)
						Revision = rev.Groups[1].Value;
				}
				return;
			}
		}
	}
}
