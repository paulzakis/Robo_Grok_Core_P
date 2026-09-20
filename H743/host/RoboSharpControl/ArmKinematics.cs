using System;
using System.Collections.Generic;

namespace RoboSharpControl
{
	/* Same numbers and frame as H743/firmware/kinematics.c */
	internal static class ArmKinematics
	{
		public static float ShoulderHeightMm = 190.0f;
		public static float UpperArmMm = 320.0f;
		public static float ForearmMm = 230.0f;
		public static float ToolMm = 40.0f;
		public static float ErectLengthMm = 780.0f;

		public static void ApplyLengths(float erectMm, float shoulderZMm,
			float upperArmMm, float forearmMm, float wristMm)
		{
			if (erectMm > 1.0f)
				ErectLengthMm = erectMm;
			if (shoulderZMm > 1.0f)
				ShoulderHeightMm = shoulderZMm;
			if (upperArmMm > 1.0f)
				UpperArmMm = upperArmMm;
			if (forearmMm > 1.0f)
				ForearmMm = forearmMm;
			if (wristMm > 0.0f)
				ToolMm = wristMm;
		}
		public const float Deg2Rad = 0.01745329252f;
		public const float Rad2Deg = 57.29577951f;

		public struct Pose
		{
			public float J1Deg;
			public float J2Deg;
			public float J3Deg;
			public float J4Deg;
			public float Grip;
		}

		public struct Point3
		{
			public float X;
			public float Y;
			public float Z;

			public Point3(float x, float y, float z)
			{
				X = x;
				Y = y;
				Z = z;
			}
		}

		public struct StickFigure
		{
			public Point3 Floor;
			public Point3 Shoulder;
			public Point3 Elbow;
			public Point3 Wrist;
			public Point3 Tip;
		}

		/* Joint sliders / ERECT / saved points: J2=90 is erect (up).
		   Mechanical FK uses J2=0 up, so subtract 90 for XYZ. */
		public const float DrawJ2OffsetDeg = 90.0f;

		public static StickFigure Forward(Pose pose)
		{
			return ForwardWithJ2(pose, DrawJ2OffsetDeg);
		}

		public static StickFigure ForwardForDraw(Pose pose)
		{
			return ForwardWithJ2(pose, DrawJ2OffsetDeg);
		}

		private static StickFigure ForwardWithJ2(Pose pose, float j2OffsetDeg)
		{
			float j1 = pose.J1Deg * Deg2Rad;
			float j2 = (pose.J2Deg - j2OffsetDeg) * Deg2Rad;
			float j3 = pose.J3Deg * Deg2Rad;
			float j4 = pose.J4Deg * Deg2Rad;
			float s1 = (float)Math.Sin(j1);
			float c1 = (float)Math.Cos(j1);
			float radialElbow = UpperArmMm * (float)Math.Sin(j2);
			float heightElbow = UpperArmMm * (float)Math.Cos(j2);
			float radialWrist = radialElbow + ForearmMm * (float)Math.Sin(j2 + j3);
			float heightWrist = heightElbow + ForearmMm * (float)Math.Cos(j2 + j3);
			float radialTip = radialWrist + ToolMm * (float)Math.Sin(j2 + j3 + j4);
			float heightTip = heightWrist + ToolMm * (float)Math.Cos(j2 + j3 + j4);

			StickFigure fig;
			fig.Floor = new Point3(0.0f, 0.0f, -ShoulderHeightMm);
			fig.Shoulder = new Point3(0.0f, 0.0f, 0.0f);
			fig.Elbow = new Point3(radialElbow * s1, radialElbow * c1, heightElbow);
			fig.Wrist = new Point3(radialWrist * s1, radialWrist * c1, heightWrist);
			fig.Tip = new Point3(radialTip * s1, radialTip * c1, heightTip);
			return fig;
		}

		public static bool Inverse(float x, float y, float z, Pose seed, out Pose result)
		{
			return InverseNearest(x, y, z, seed, out result);
		}

		/* Millimetre-straight wrist path as joint poses. Endpoints stay the
		   recorded angles (same as >>Point). Interior is InverseNearest of
		   the Wrist lerp, seeded from the previous solution so the elbow
		   cannot flip. Fails closed if IK misses or a joint jumps. */
		public static bool TryBuildWristLine(Pose start, Pose end, float stepMm,
			int minInterior, int maxInterior, List<Pose> outPoses, out string fail)
		{
			StickFigure figA;
			StickFigure figB;
			Point3 a;
			Point3 b;
			float dx;
			float dy;
			float dz;
			float lenMm;
			int steps;
			int stepIndex;
			Pose seed;
			Pose solved;

			fail = "";
			if (outPoses == null)
			{
				fail = "no list";
				return false;
			}
			outPoses.Clear();
			figA = Forward(start);
			figB = Forward(end);
			a = figA.Wrist;
			b = figB.Wrist;
			dx = b.X - a.X;
			dy = b.Y - a.Y;
			dz = b.Z - a.Z;
			lenMm = (float)Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
			outPoses.Add(start);
			if (lenMm < 0.5f)
			{
				if (AbsWrap(end.J1Deg - start.J1Deg) + AbsWrap(end.J2Deg - start.J2Deg)
					+ AbsWrap(end.J3Deg - start.J3Deg) > 0.05f)
					outPoses.Add(end);
				return true;
			}
			if (stepMm < 1.0f)
				stepMm = 1.0f;
			if (minInterior < 4)
				minInterior = 4;
			if (maxInterior < minInterior)
				maxInterior = minInterior;
			if (maxInterior > 400)
				maxInterior = 400;
			steps = (int)(lenMm / stepMm);
			if (steps < minInterior)
				steps = minInterior;
			if (steps > maxInterior)
				steps = maxInterior;
			seed = start;
			for (stepIndex = 1; stepIndex < steps; stepIndex++)
			{
				float u = (float)stepIndex / (float)steps;
				float x = a.X + u * dx;
				float y = a.Y + u * dy;
				float z = a.Z + u * dz;
				StickFigure chk;
				float ex;
				float ey;
				float ez;
				float errMm;
				if (!InverseNearest(x, y, z, seed, out solved))
				{
					fail = "IK miss at " + (u * 100.0f).ToString("0") + "% of line";
					outPoses.Clear();
					return false;
				}
				solved.J4Deg = start.J4Deg + u * (end.J4Deg - start.J4Deg);
				solved.Grip = start.Grip;
				chk = Forward(solved);
				ex = chk.Wrist.X - x;
				ey = chk.Wrist.Y - y;
				ez = chk.Wrist.Z - z;
				errMm = (float)Math.Sqrt((ex * ex) + (ey * ey) + (ez * ez));
				if (errMm > 2.0f)
				{
					fail = "FK miss " + errMm.ToString("0.0") + " mm";
					outPoses.Clear();
					return false;
				}
				if ((AbsWrap(solved.J1Deg - seed.J1Deg) > 35.0f)
					|| (AbsWrap(solved.J2Deg - seed.J2Deg) > 35.0f)
					|| (AbsWrap(solved.J3Deg - seed.J3Deg) > 35.0f))
				{
					fail = "joint jump J2=" + solved.J2Deg.ToString("0.0")
						+ " J3=" + solved.J3Deg.ToString("0.0");
					outPoses.Clear();
					return false;
				}
				outPoses.Add(solved);
				seed = solved;
			}
			outPoses.Add(end);
			return true;
		}

		public static bool InverseNearest(float x, float y, float z, Pose seed, out Pose result)
		{
			float hypotXy = (float)Math.Sqrt(x * x + y * y);
			float j2p, j3p, j2m, j3m;
			float j1Front;
			float bestErr;
			float err;
			int i;
			float[] j1c = new float[4];
			float[] j2c = new float[4];
			float[] j3c = new float[4];
			int n = 0;
			int best = 0;

			result = seed;
			if (hypotXy < 0.5f)
			{
				if (!IkBothElbows(0.0f, z, out j2p, out j3p, out j2m, out j3m))
					return false;
				j1c[0] = seed.J1Deg;
				j2c[0] = j2p;
				j3c[0] = j3p;
				j1c[1] = seed.J1Deg;
				j2c[1] = j2m;
				j3c[1] = j3m;
				n = 2;
			}
			else
			{
				if (!IkBothElbows(hypotXy, z, out j2p, out j3p, out j2m, out j3m))
					return false;
				j1Front = (float)Math.Atan2(x, y) * Rad2Deg;
				j1c[0] = j1Front;
				j2c[0] = j2p;
				j3c[0] = j3p;
				j1c[1] = j1Front;
				j2c[1] = j2m;
				j3c[1] = j3m;
				n = 2;
				if (IkBothElbows(-hypotXy, z, out j2p, out j3p, out j2m, out j3m))
				{
					j1c[2] = WrapDeg(j1Front + 180.0f);
					j2c[2] = j2p;
					j3c[2] = j3p;
					j1c[3] = j1c[2];
					j2c[3] = j2m;
					j3c[3] = j3m;
					n = 4;
				}
			}
			bestErr = 1.0e9f;
			for (i = 0; i < n; i++)
			{
				err = AbsWrap(j1c[i] - seed.J1Deg)
					+ AbsWrap(j2c[i] - seed.J2Deg)
					+ AbsWrap(j3c[i] - seed.J3Deg);
				if (err < bestErr)
				{
					bestErr = err;
					best = i;
				}
			}
			result.J1Deg = j1c[best];
			result.J2Deg = j2c[best];
			result.J3Deg = j3c[best];
			return true;
		}

		private static float WrapDeg(float a)
		{
			while (a > 180.0f)
				a -= 360.0f;
			while (a < -180.0f)
				a += 360.0f;
			return a;
		}

		private static float AbsWrap(float a)
		{
			float e = WrapDeg(a);
			if (e < 0.0f)
				e = -e;
			return e;
		}

		private static bool IkBothElbows(float radialMm, float heightFromShoulderMm,
			out float j2Plus, out float j3Plus, out float j2Minus, out float j3Minus)
		{
			float reachMmSq = radialMm * radialMm + heightFromShoulderMm * heightFromShoulderMm;
			float reachMm = (float)Math.Sqrt(reachMmSq);
			float minFoldMm = Math.Abs(UpperArmMm - ForearmMm);
			float cosElbow;
			float j3;
			float alpha;
			float beta;

			j2Plus = 0.0f;
			j3Plus = 0.0f;
			j2Minus = 0.0f;
			j3Minus = 0.0f;
			if (reachMm > (UpperArmMm + ForearmMm - 0.5f))
				return false;
			if (reachMm < (minFoldMm + 0.5f))
				return false;
			cosElbow = (reachMmSq - UpperArmMm * UpperArmMm - ForearmMm * ForearmMm) /
				(2.0f * UpperArmMm * ForearmMm);
			if (cosElbow > 1.0f)
				cosElbow = 1.0f;
			if (cosElbow < -1.0f)
				cosElbow = -1.0f;
			j3 = (float)Math.Acos(cosElbow);
			alpha = (float)Math.Atan2(radialMm, heightFromShoulderMm);
			beta = (float)Math.Atan2(ForearmMm * (float)Math.Sin(j3),
				UpperArmMm + ForearmMm * (float)Math.Cos(j3));
			j3Plus = j3 * Rad2Deg;
			j2Plus = (alpha - beta) * Rad2Deg + DrawJ2OffsetDeg;
			j3Minus = -j3Plus;
			j2Minus = (alpha + beta) * Rad2Deg + DrawJ2OffsetDeg;
			return true;
		}

		private static bool IkPlanar(float radialMm, float heightFromShoulderMm, out float j2d, out float j3d)
		{
			float j2m;
			float j3m;
			return IkBothElbows(radialMm, heightFromShoulderMm, out j2d, out j3d, out j2m, out j3m);
		}
	}
}
