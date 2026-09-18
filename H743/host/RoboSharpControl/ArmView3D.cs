using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Windows.Forms;

namespace RoboSharpControl
{
	internal sealed class ArmView3D : Control
	{
		private ArmKinematics.Pose pose;
		private float yawDeg = 38.0f;
		private float pitchDeg = 24.0f;
		private float zoom = 0.58f;
		private bool dragging;
		private Point lastMouse;
		private string tipText = "";

		public ArmView3D()
		{
			DoubleBuffered = true;
			BackColor = Color.FromArgb(250, 251, 253);
			pose.J2Deg = 20.0f;
			pose.J3Deg = 50.0f;
		}

		public ArmKinematics.Pose Pose
		{
			get { return pose; }
			set
			{
				pose = value;
				ArmKinematics.StickFigure fig = ArmKinematics.Forward(pose);
				tipText = string.Format(CultureInfo.InvariantCulture,
					"TCP  X {0:0.0}   Y {1:0.0}   Z {2:0.0} mm",
					fig.Wrist.X, fig.Wrist.Y, fig.Wrist.Z);
				Invalidate();
			}
		}

		protected override void OnMouseDown(MouseEventArgs e)
		{
			base.OnMouseDown(e);
			if (e.Button == MouseButtons.Left)
			{
				dragging = true;
				lastMouse = e.Location;
				Capture = true;
			}
		}

		protected override void OnMouseUp(MouseEventArgs e)
		{
			base.OnMouseUp(e);
			dragging = false;
			Capture = false;
		}

		protected override void OnMouseMove(MouseEventArgs e)
		{
			base.OnMouseMove(e);
			if (!dragging)
				return;
			yawDeg += (e.X - lastMouse.X) * 0.4f;
			pitchDeg += (e.Y - lastMouse.Y) * 0.4f;
			if (pitchDeg > 80.0f)
				pitchDeg = 80.0f;
			if (pitchDeg < -10.0f)
				pitchDeg = -10.0f;
			lastMouse = e.Location;
			Invalidate();
		}

		protected override void OnMouseWheel(MouseEventArgs e)
		{
			base.OnMouseWheel(e);
			if (e.Delta > 0)
				zoom *= 1.1f;
			else
				zoom /= 1.1f;
			if (zoom < 0.2f)
				zoom = 0.2f;
			if (zoom > 2.0f)
				zoom = 2.0f;
			Invalidate();
		}

		protected override void OnPaint(PaintEventArgs e)
		{
			base.OnPaint(e);
			Graphics g = e.Graphics;
			g.SmoothingMode = SmoothingMode.AntiAlias;
			g.Clear(BackColor);

			int width = ClientSize.Width;
			int height = ClientSize.Height;
			if ((width < 8) || (height < 8))
				return;

			try
			{
				ArmKinematics.StickFigure fig = ArmKinematics.ForwardForDraw(pose);
				DrawGrid(g, width, height);
				DrawLink(g, width, height, fig.Floor, fig.Shoulder, Color.FromArgb(88, 98, 108), 20.0f);
				DrawJoint(g, width, height, fig.Floor, Color.FromArgb(60, 70, 80), 18.0f);
				DrawLink(g, width, height, fig.Shoulder, fig.Elbow, Color.FromArgb(168, 176, 184), 24.0f);
				DrawJoint(g, width, height, fig.Shoulder, Color.FromArgb(64, 158, 164), 22.0f);
				DrawLink(g, width, height, fig.Elbow, fig.Wrist, Color.FromArgb(168, 176, 184), 20.0f);
				DrawJoint(g, width, height, fig.Elbow, Color.FromArgb(64, 158, 164), 20.0f);
				DrawLink(g, width, height, fig.Wrist, fig.Tip, Color.FromArgb(92, 112, 122), 11.0f);
				DrawJoint(g, width, height, fig.Wrist, Color.FromArgb(64, 158, 164), 15.0f);
				DrawJoint(g, width, height, fig.Tip, Color.FromArgb(214, 86, 68), 8.0f);

				using (Brush brush = new SolidBrush(Color.FromArgb(50, 60, 70)))
				{
					g.DrawString("drag to orbit    wheel to zoom", UiStyle.Face, brush, 12, 10);
					g.DrawString(tipText, UiStyle.Face, brush, 12, height - 36);
				}
			}
			catch (Exception)
			{
				using (Brush brush = new SolidBrush(Color.FromArgb(50, 60, 70)))
					g.DrawString("arm view", SystemFonts.DefaultFont, brush, 12, 10);
			}
		}

		private void DrawGrid(Graphics g, int width, int height)
		{
			using (Pen pen = new Pen(Color.FromArgb(214, 220, 228)))
			{
				int row;
				int col;
				for (row = -4; row <= 4; row++)
				{
					ArmKinematics.Point3 a = new ArmKinematics.Point3(-400.0f, row * 100.0f, -ArmKinematics.ShoulderHeightMm);
					ArmKinematics.Point3 b = new ArmKinematics.Point3(400.0f, row * 100.0f, -ArmKinematics.ShoulderHeightMm);
					g.DrawLine(pen, Project(a, width, height), Project(b, width, height));
				}
				for (col = -4; col <= 4; col++)
				{
					ArmKinematics.Point3 a = new ArmKinematics.Point3(col * 100.0f, -400.0f, -ArmKinematics.ShoulderHeightMm);
					ArmKinematics.Point3 b = new ArmKinematics.Point3(col * 100.0f, 400.0f, -ArmKinematics.ShoulderHeightMm);
					g.DrawLine(pen, Project(a, width, height), Project(b, width, height));
				}
			}
			using (Pen axisX = new Pen(Color.FromArgb(200, 80, 80), 2.0f))
			using (Pen axisY = new Pen(Color.FromArgb(70, 160, 90), 2.0f))
			using (Pen axisZ = new Pen(Color.FromArgb(70, 100, 200), 2.0f))
			{
				ArmKinematics.Point3 origin = new ArmKinematics.Point3(0, 0, -ArmKinematics.ShoulderHeightMm);
				g.DrawLine(axisX, Project(origin, width, height),
					Project(new ArmKinematics.Point3(120, 0, -ArmKinematics.ShoulderHeightMm), width, height));
				g.DrawLine(axisY, Project(origin, width, height),
					Project(new ArmKinematics.Point3(0, 120, -ArmKinematics.ShoulderHeightMm), width, height));
				g.DrawLine(axisZ, Project(origin, width, height),
					Project(new ArmKinematics.Point3(0, 0, -ArmKinematics.ShoulderHeightMm + 120), width, height));
			}
		}

		private void DrawLink(Graphics g, int width, int height,
			ArmKinematics.Point3 a, ArmKinematics.Point3 b, Color color, float thickness)
		{
			Point pa = Project(a, width, height);
			Point pb = Project(b, width, height);
			using (Pen pen = new Pen(color, thickness * zoom))
			{
				pen.StartCap = LineCap.Round;
				pen.EndCap = LineCap.Round;
				g.DrawLine(pen, pa, pb);
			}
		}

		private void DrawJoint(Graphics g, int width, int height, ArmKinematics.Point3 p, Color color, float radius)
		{
			Point c = Project(p, width, height);
			float r = radius * zoom;
			RectangleF box = new RectangleF(c.X - r, c.Y - r, r * 2.0f, r * 2.0f);
			using (SolidBrush brush = new SolidBrush(color))
				g.FillEllipse(brush, box);
			using (Pen pen = new Pen(Color.FromArgb(40, 50, 55), 1.5f))
				g.DrawEllipse(pen, box);
		}

		private Point Project(ArmKinematics.Point3 p, int width, int height)
		{
			float yaw = yawDeg * ArmKinematics.Deg2Rad;
			float pitch = pitchDeg * ArmKinematics.Deg2Rad;
			float cosYaw = (float)Math.Cos(yaw);
			float sinYaw = (float)Math.Sin(yaw);
			float cosPitch = (float)Math.Cos(pitch);
			float sinPitch = (float)Math.Sin(pitch);
			float x1 = p.X * cosYaw - p.Y * sinYaw;
			float y1 = p.X * sinYaw + p.Y * cosYaw;
			float z1 = p.Z;
			float y2 = y1 * cosPitch - z1 * sinPitch;
			float z2 = y1 * sinPitch + z1 * cosPitch;
			float scale = zoom * Math.Min(width, height) / 900.0f;
			int screenX = (int)(width * 0.52f + x1 * scale);
			int screenY = (int)(height * 0.62f - z2 * scale + y2 * 0.08f * scale);
			return new Point(screenX, screenY);
		}
	}
}
