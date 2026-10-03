using System;
using System.IO;
using System.Text.RegularExpressions;

namespace RoboFlashMaster
{
	internal static class RevisionInfo
	{
		public static string Title = "RoboFlashMaster";
		public static string Revision = "V1.000";

		public static string Caption
		{
			get { return Title + " " + Revision; }
		}

		public static void Load()
		{
			string assemblyDir = Path.GetDirectoryName(typeof(RevisionInfo).Assembly.Location);
			string[] candidates = new string[]
			{
				Path.Combine(assemblyDir, "RoboFlashMaster.revisionHistory.h"),
				Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "RoboFlashMaster.revisionHistory.h"),
				Path.Combine(assemblyDir, "revisionHistory.h"),
				Path.Combine(assemblyDir, "..", "..", "revisionHistory.h")
			};
			int pathIndex;
			for (pathIndex = 0; pathIndex < candidates.Length; pathIndex++)
			{
				string path = Path.GetFullPath(candidates[pathIndex]);
				if (!File.Exists(path))
					continue;
				string title;
				string revision;
				if (!TryRead(path, out title, out revision))
					continue;
				if (title != "RoboFlashMaster")
					continue; /* RoboSharp's header sits in the same folder when this UI is hosted */
				Title = title;
				Revision = revision;
				return;
			}
		}

		private static bool TryRead(string path, out string title, out string revision)
		{
			title = "";
			revision = "";
			string[] lines = File.ReadAllLines(path);
			int lineIndex;
			for (lineIndex = 0; lineIndex < lines.Length; lineIndex++)
			{
				Match titleMatch = Regex.Match(lines[lineIndex], "#define\\s+APP_TITLE\\s+\"([^\"]+)\"");
				if (titleMatch.Success)
					title = titleMatch.Groups[1].Value;
				Match revisionMatch = Regex.Match(lines[lineIndex], "#define\\s+APP_REVISION\\s+\"([^\"]+)\"");
				if (revisionMatch.Success)
					revision = revisionMatch.Groups[1].Value;
			}
			return title.Length > 0 && revision.Length > 0;
		}
	}
}
