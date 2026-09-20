using System;
using System.Collections.Generic;
using System.IO.Ports;
using System.Management;
using System.Text.RegularExpressions;

namespace RoboSc01
{
	internal sealed class PortChoice
	{
		public string PortName;
		public string Caption;

		public override string ToString()
		{
			return Caption;
		}

		public static List<PortChoice> List()
		{
			Dictionary<string, string> captionByPort = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
			try
			{
				using (ManagementObjectSearcher searcher = new ManagementObjectSearcher(
					"SELECT Name FROM Win32_PnPEntity WHERE Name LIKE '%(COM%'"))
				{
					foreach (ManagementObject obj in searcher.Get())
					{
						string name = obj["Name"] as string;
						if (string.IsNullOrEmpty(name))
							continue;
						Match match = Regex.Match(name, @"\((COM\d+)\)");
						if (!match.Success)
							continue;
						captionByPort[match.Groups[1].Value] = name;
					}
				}
			}
			catch
			{
			}

			List<PortChoice> list = new List<PortChoice>();
			string[] ports = SerialPort.GetPortNames();
			Array.Sort(ports, StringComparer.OrdinalIgnoreCase);
			int i;
			for (i = 0; i < ports.Length; i++)
			{
				PortChoice item = new PortChoice();
				item.PortName = ports[i];
				if (captionByPort.ContainsKey(ports[i]))
					item.Caption = captionByPort[ports[i]];
				else
					item.Caption = ports[i];
				list.Add(item);
			}
			list.Sort(CompareRobotFirst);
			return list;
		}

		public static int Score(PortChoice item)
		{
			string cap = item.Caption;
			if (cap.IndexOf("Robot743", StringComparison.OrdinalIgnoreCase) >= 0)
				return 0;
			if (cap.IndexOf("A743", StringComparison.OrdinalIgnoreCase) >= 0)
				return 1;
			if (string.Equals(item.PortName, "COM14", StringComparison.OrdinalIgnoreCase))
				return 2;
			if (cap.IndexOf("Robot407", StringComparison.OrdinalIgnoreCase) >= 0)
				return 80;
			return 50;
		}

		private static int CompareRobotFirst(PortChoice a, PortChoice b)
		{
			int cmp = Score(a).CompareTo(Score(b));
			if (cmp != 0)
				return cmp;
			return string.Compare(a.PortName, b.PortName, StringComparison.OrdinalIgnoreCase);
		}
	}
}
