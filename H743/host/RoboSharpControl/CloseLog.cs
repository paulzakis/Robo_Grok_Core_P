using System;
using System.Diagnostics;
using System.IO;
using System.Text;
using System.Windows.Forms;

namespace RoboSharpControl
{
	internal static class CloseLog
	{
		public static readonly string PathName = Path.Combine(Path.GetTempPath(), "RoboSharpControl.close.log");

		public static void Write(string title, Exception ex)
		{
			StringBuilder sb = new StringBuilder();
			sb.Append(DateTime.Now.ToString("o"));
			sb.Append(" ");
			sb.Append(title);
			sb.Append(" pid=");
			sb.Append(Process.GetCurrentProcess().Id);
			if (ex != null)
			{
				sb.AppendLine();
				sb.Append(ex.GetType().FullName);
				sb.Append(": ");
				sb.AppendLine(ex.Message);
				sb.AppendLine(ex.StackTrace);
				if (ex.InnerException != null)
				{
					sb.Append("inner ");
					sb.Append(ex.InnerException.GetType().FullName);
					sb.Append(": ");
					sb.AppendLine(ex.InnerException.Message);
					sb.AppendLine(ex.InnerException.StackTrace);
				}
			}
			else
				sb.AppendLine();
			try
			{
				File.AppendAllText(PathName, sb.ToString());
			}
			catch
			{
			}
		}

		public static void WriteClosing(CloseReason reason, bool userClickedX, bool cancel)
		{
			Write("FormClosing reason=" + reason.ToString()
				+ " userX=" + userClickedX.ToString()
				+ " cancel=" + cancel.ToString()
				+ Environment.NewLine + Environment.StackTrace, null);
		}
	}
}
