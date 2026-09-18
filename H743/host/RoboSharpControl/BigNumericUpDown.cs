using System;
using System.Drawing;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace RoboSharpControl
{
	/* NumericUpDown keeps a nested edit that ignores Font. Force 18 pt. */
	internal sealed class BigNumericUpDown : NumericUpDown
	{
		private const int WmSetFont = 0x0030;
		private static IntPtr cachedFontHandle;

		public BigNumericUpDown()
		{
			Font = UiStyle.Face;
			AutoSize = false;
			MinimumSize = new Size(80, 48);
			Height = 48;
		}

		protected override void OnHandleCreated(EventArgs e)
		{
			base.OnHandleCreated(e);
			ForceInnerFont();
		}

		protected override void OnFontChanged(EventArgs e)
		{
			base.OnFontChanged(e);
			ForceInnerFont();
		}

		protected override void OnParentChanged(EventArgs e)
		{
			base.OnParentChanged(e);
			ForceInnerFont();
		}

		protected override void OnLayout(LayoutEventArgs levent)
		{
			base.OnLayout(levent);
			ForceInnerFont();
		}

		private void ForceInnerFont()
		{
			Font = UiStyle.Face;
			int childIndex;
			for (childIndex = 0; childIndex < Controls.Count; childIndex++)
			{
				Control child = Controls[childIndex];
				child.Font = UiStyle.Face;
				if (child.IsHandleCreated)
					SendMessage(child.Handle, WmSetFont, FontHandle(), (IntPtr)1);
			}
		}

		private static IntPtr FontHandle()
		{
			if (cachedFontHandle == IntPtr.Zero)
				cachedFontHandle = UiStyle.Face.ToHfont();
			return cachedFontHandle;
		}

		[DllImport("user32.dll", CharSet = CharSet.Auto)]
		private static extern IntPtr SendMessage(IntPtr hWnd, int msg, IntPtr wParam, IntPtr lParam);
	}
}
