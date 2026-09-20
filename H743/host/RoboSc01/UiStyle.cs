using System;
using System.Drawing;
using System.Windows.Forms;

namespace RoboSc01
{
	internal static class UiStyle
	{
		public const float PointSize = 11.0f;
		public static readonly Font Face = new Font("Segoe UI", PointSize);
		public static readonly Font FaceBold = new Font("Segoe UI", PointSize, FontStyle.Bold);
		public static readonly Font Mono = new Font("Consolas", PointSize);

		public static void ApplyToNud(NumericUpDown box)
		{
			if (box == null)
				return;
			ApplyToNudNow(box);
			box.HandleCreated -= OnNudHandleCreated;
			box.HandleCreated += OnNudHandleCreated;
		}

		public static void ApplyNudsIn(Control root)
		{
			NumericUpDown box = root as NumericUpDown;
			if (box != null)
				ApplyToNud(box);
			int childIndex;
			for (childIndex = 0; childIndex < root.Controls.Count; childIndex++)
				ApplyNudsIn(root.Controls[childIndex]);
		}

		private static void OnNudHandleCreated(object sender, EventArgs e)
		{
			ApplyToNudNow(sender as NumericUpDown);
		}

		private static void ApplyToNudNow(NumericUpDown box)
		{
			if (box == null)
				return;
			box.Font = Face;
			box.AutoSize = false;
			if (box.Height < 26)
				box.Height = 26;
			int childIndex;
			for (childIndex = 0; childIndex < box.Controls.Count; childIndex++)
				box.Controls[childIndex].Font = Face;
		}
	}
}
