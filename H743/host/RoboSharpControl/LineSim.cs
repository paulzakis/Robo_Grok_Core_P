using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace RoboSharpControl
{
	/* Headless check of P1→P2 millimetre line used by >>Line. */
	internal static class LineSim
	{
		public static bool Run()
		{
			ArmKinematics.Pose p1;
			ArmKinematics.Pose p2;
			List<ArmKinematics.Pose> joints = new List<ArmKinematics.Pose>();
			StringBuilder report = new StringBuilder();
			string fail;
			string reportPath;
			int wpIndex;
			bool ok;
			float maxStep = 0.0f;
			float lenMm;

			p1.J1Deg = 0.0f;
			p1.J2Deg = 143.997f;
			p1.J3Deg = 87.0f;
			p1.J4Deg = 0.0f;
			p1.Grip = 0.0f;
			p2.J1Deg = 0.0f;
			p2.J2Deg = 131.997f;
			p2.J3Deg = 162.0f;
			p2.J4Deg = 0.0f;
			p2.Grip = 0.0f;
			ok = ArmKinematics.TryBuildWristLine(p1, p2, 12.0f, 8, 24, joints, out fail);
			if (!ok)
			{
				report.AppendLine("FAIL " + fail);
				WriteReport(report);
				return false;
			}
			{
				ArmKinematics.StickFigure a = ArmKinematics.Forward(p1);
				ArmKinematics.StickFigure b = ArmKinematics.Forward(p2);
				float dx = b.Wrist.X - a.Wrist.X;
				float dy = b.Wrist.Y - a.Wrist.Y;
				float dz = b.Wrist.Z - a.Wrist.Z;
				lenMm = (float)Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
			}
			report.AppendLine("waypoints " + joints.Count.ToString(CultureInfo.InvariantCulture)
				+ "  len " + lenMm.ToString("0.00", CultureInfo.InvariantCulture) + " mm");
			for (wpIndex = 0; wpIndex < joints.Count; wpIndex++)
			{
				ArmKinematics.StickFigure fig = ArmKinematics.Forward(joints[wpIndex]);
				if (wpIndex > 0)
				{
					float dj2 = joints[wpIndex].J2Deg - joints[wpIndex - 1].J2Deg;
					float dj3 = joints[wpIndex].J3Deg - joints[wpIndex - 1].J3Deg;
					if (dj2 < 0.0f)
						dj2 = -dj2;
					if (dj3 < 0.0f)
						dj3 = -dj3;
					if (dj2 > maxStep)
						maxStep = dj2;
					if (dj3 > maxStep)
						maxStep = dj3;
				}
				report.AppendLine(string.Format(CultureInfo.InvariantCulture,
					"{0,2}  J2={1,7:0.00} J3={2,7:0.00}  Y={3,7:0.0} Z={4,6:0.0}",
					wpIndex + 1, joints[wpIndex].J2Deg, joints[wpIndex].J3Deg,
					fig.Wrist.Y, fig.Wrist.Z));
			}
			if (Math.Abs(joints[0].J2Deg - p1.J2Deg) > 0.05f
				|| Math.Abs(joints[0].J3Deg - p1.J3Deg) > 0.05f)
			{
				report.AppendLine("FAIL start is not P1");
				WriteReport(report);
				return false;
			}
			if (Math.Abs(joints[joints.Count - 1].J2Deg - p2.J2Deg) > 0.05f
				|| Math.Abs(joints[joints.Count - 1].J3Deg - p2.J3Deg) > 0.05f)
			{
				report.AppendLine("FAIL end is not P2");
				WriteReport(report);
				return false;
			}
			if (maxStep > 20.0f)
			{
				report.AppendLine("FAIL joint step " + maxStep.ToString("0.00", CultureInfo.InvariantCulture));
				WriteReport(report);
				return false;
			}
			report.AppendLine("PASS max joint step "
				+ maxStep.ToString("0.00", CultureInfo.InvariantCulture) + " deg");
			reportPath = WriteReport(report);
			Console.WriteLine(report.ToString());
			Console.WriteLine("wrote " + reportPath);
			return true;
		}

		private static string WriteReport(StringBuilder report)
		{
			string reportPath = Path.Combine(Path.GetTempPath(), "RoboSharpLineSim.txt");
			File.WriteAllText(reportPath, report.ToString());
			Console.WriteLine(report.ToString());
			return reportPath;
		}
	}
}
