using System;
using System.Threading;
using System.Windows.Forms;

namespace RoboSharpControl
{
	internal static class Program
	{
		[STAThread]
		private static void Main(string[] args)
		{
			if ((args != null) && (args.Length > 0)
				&& (string.Compare(args[0], "--line-sim", StringComparison.OrdinalIgnoreCase) == 0))
			{
				Environment.ExitCode = LineSim.Run() ? 0 : 1;
				return;
			}
			Application.SetUnhandledExceptionMode(UnhandledExceptionMode.CatchException);
			Application.ThreadException += OnUiException;
			AppDomain.CurrentDomain.UnhandledException += OnDomainException;
			Application.ApplicationExit += OnAppExit;
			Application.EnableVisualStyles();
			Application.SetCompatibleTextRenderingDefault(false);
			CloseLog.Write("Main start", null);
			try
			{
				Application.Run(new MainForm(args));
				CloseLog.Write("Application.Run returned", null);
			}
			catch (Exception ex)
			{
				CloseLog.Write("Main catch", ex);
			}
		}

		private static void OnUiException(object sender, ThreadExceptionEventArgs e)
		{
			CloseLog.Write("UI ThreadException (kept alive)", e.Exception);
		}

		private static void OnDomainException(object sender, UnhandledExceptionEventArgs e)
		{
			CloseLog.Write("Domain UnhandledException isTerminating=" + e.IsTerminating.ToString(),
				e.ExceptionObject as Exception);
		}

		private static void OnAppExit(object sender, EventArgs e)
		{
			CloseLog.Write("ApplicationExit", null);
		}
	}
}
