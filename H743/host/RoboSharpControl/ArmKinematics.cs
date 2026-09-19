using System;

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

		/* Stick-figure only: this FK has J2=0 up, J2=90 horizontal.
		   ERECT uses J2=90 as up (common robot zero). Draw J2-90 so 90 looks vertical. */
		public const float DrawJ2OffsetDeg = 90.0f;

		public static StickFigure Forward(Pose pose)
		{
			return ForwardWithJ2(pose, 0.0f);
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
			float hypotXy = (float)Math.Sqrt(x * x + y * y);
			float j1;
			float j2;
			float j3;

			result = seed;
			if (hypotXy < 0.5f)
				j1 = seed.J1Deg;
			else
				j1 = (float)Math.Atan2(x, y) * Rad2Deg;
			if (!IkPlanar(hypotXy, z, out j2, out j3))
				return false;
			result.J1Deg = j1;
			result.J2Deg = j2;
			result.J3Deg = j3;
			return true;
		}

		private static bool IkPlanar(float radialMm, float heightFromShoulderMm, out float j2d, out float j3d)
		{
			float reachMmSq = radialMm * radialMm + heightFromShoulderMm * heightFromShoulderMm;
			float reachMm = (float)Math.Sqrt(reachMmSq);
			float minFoldMm = Math.Abs(UpperArmMm - ForearmMm);
			float cosElbow;
			float j3;
			float alpha;
			float beta;

			j2d = 0.0f;
			j3d = 0.0f;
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
			j2d = (alpha - beta) * Rad2Deg;
			j3d = j3 * Rad2Deg;
			return true;
		}
	}
}
