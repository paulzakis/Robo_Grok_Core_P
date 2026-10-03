using System.Windows.Forms;

namespace RoboFlashMaster
{
	public static class FlashWindow
	{
		private static MainForm openForm;

		public static void Show()
		{
			if (openForm != null && !openForm.IsDisposed)
			{
				if (openForm.WindowState == FormWindowState.Minimized)
					openForm.WindowState = FormWindowState.Normal;
				openForm.Activate();
				return;
			}
			openForm = new MainForm(false);
			openForm.FormClosed += delegate { openForm = null; };
			openForm.Show();
		}
	}
}
