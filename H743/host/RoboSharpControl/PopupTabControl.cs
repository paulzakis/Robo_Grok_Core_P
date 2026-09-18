using System.Drawing;
using System.Windows.Forms;

namespace RoboSharpControl
{
	internal sealed class PopupTabControl : TabControl
	{
		public PopupTabControl()
		{
			DrawMode = TabDrawMode.OwnerDrawFixed;
			SizeMode = TabSizeMode.Fixed;
			ItemSize = new Size(220, 48);
			Padding = new Point(18, 10);
			Appearance = TabAppearance.Normal;
			Font = UiStyle.FaceBold;
			BackColor = Color.FromArgb(40, 52, 66);
		}

		protected override void OnDrawItem(DrawItemEventArgs e)
		{
			Rectangle tab = GetTabRect(e.Index);
			tab.Inflate(-2, -2);
			bool selected = (e.Index == SelectedIndex);
			Color face;
			Color ink;
			if (selected)
			{
				face = Color.FromArgb(236, 240, 248);
				ink = Color.FromArgb(16, 28, 40);
			}
			else
			{
				face = Color.FromArgb(72, 92, 114);
				ink = Color.FromArgb(230, 236, 242);
			}
			using (SolidBrush fill = new SolidBrush(face))
				e.Graphics.FillRectangle(fill, tab);
			if (selected)
				ControlPaint.DrawBorder3D(e.Graphics, tab, Border3DStyle.Raised);
			else
				ControlPaint.DrawBorder3D(e.Graphics, tab, Border3DStyle.RaisedInner);
			TextRenderer.DrawText(e.Graphics, TabPages[e.Index].Text, Font, tab, ink,
				TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter
				| TextFormatFlags.NoPadding);
		}
	}
}
