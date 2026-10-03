using System;
using System.Windows.Forms;

namespace RoboFlashMaster
{
	internal static class Program
	{
		[STAThread]
		private static void Main(string[] args)
		{
			bool prove = false;
			int argIndex;
			for (argIndex = 0; argIndex < args.Length; argIndex++)
			{
				if (string.Equals(args[argIndex], "--prove", StringComparison.OrdinalIgnoreCase))
					prove = true;
			}
			Application.EnableVisualStyles();
			Application.SetCompatibleTextRenderingDefault(false);
			Application.Run(new MainForm(prove));
		}
	}
}
