using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO.Ports;
using System.Text;

namespace RoboSharpControl
{
	internal sealed class RobotSerial : IDisposable
	{
		public const byte PingChar = 0x07;
		public const byte AckChar = 0x06;
		public const byte AbortChar = 0x08;
		public const byte ResumeChar = 0x01;

		private readonly object gate = new object();
		private SerialPort port;
		private readonly StringBuilder rxLine = new StringBuilder();
		private readonly Queue<string> txQueue = new Queue<string>();
		private bool waitingAck;
		private DateTime ackWaitStarted;
		private string lastIdent = "";
		private ArmKinematics.Pose lastLivePose;

		public event Action<string> LineReceived;
		public event Action<string> StatusChanged;
		public event Action<ArmKinematics.Pose> PositionReceived;

		public bool IsOpen
		{
			get
			{
				lock (gate)
					return (port != null) && port.IsOpen;
			}
		}

		public int QueuedCount
		{
			get
			{
				lock (gate)
					return txQueue.Count;
			}
		}

		public bool IsBusy
		{
			get
			{
				lock (gate)
					return waitingAck || (txQueue.Count > 0);
			}
		}

		public string LastIdent
		{
			get { return lastIdent; }
		}

		public void Open(string portName)
		{
			Close();
			SerialPort opened = new SerialPort(portName, 115200, Parity.None, 8, StopBits.One);
			opened.NewLine = "\n";
			opened.ReadTimeout = 200;
			opened.WriteTimeout = 500;
			opened.DtrEnable = true;
			opened.RtsEnable = true;
			opened.DataReceived += OnDataReceived;
			opened.Open();
			lock (gate)
			{
				port = opened;
				waitingAck = false;
				txQueue.Clear();
			}
			RaiseStatus("Opened " + portName);
			SendRaw(new byte[] { PingChar });
			EnqueueLine("M211 S0");
			EnqueueLine("G90");
			EnqueueLine("M780 S1");
		}

		public void Close()
		{
			SerialPort old;
			lock (gate)
			{
				old = port;
				port = null;
				txQueue.Clear();
				waitingAck = false;
			}
			if (old == null)
				return;
			try
			{
				old.DataReceived -= OnDataReceived;
				old.Close();
				old.Dispose();
			}
			catch
			{
			}
			RaiseStatus("Closed");
		}

		public void EnqueueLine(string line)
		{
			if (string.IsNullOrEmpty(line))
				return;
			lock (gate)
			{
				if ((port == null) || !port.IsOpen)
					return;
				txQueue.Enqueue(line);
			}
			Pump();
		}

		public void SendImmediate(string line)
		{
			lock (gate)
			{
				txQueue.Clear();
				waitingAck = false;
			}
			WriteLine(line);
		}

		public void Abort()
		{
			lock (gate)
			{
				txQueue.Clear();
				waitingAck = false;
			}
			SendRaw(new byte[] { AbortChar });
		}

		public void Resume()
		{
			SendRaw(new byte[] { ResumeChar });
		}

		public void Ping()
		{
			SendRaw(new byte[] { PingChar });
		}

		public void Pump()
		{
			string next = null;
			lock (gate)
			{
				if ((port == null) || !port.IsOpen)
					return;
				if (waitingAck)
				{
					/* Firmware withholds 0x06 when the command queue is full.
					   Do not send the next line on a short timeout — that drops
					   G0s and is what made >>Line lose J3. */
					if ((DateTime.UtcNow - ackWaitStarted).TotalMilliseconds < 120000.0)
						return;
					waitingAck = false;
				}
				if (txQueue.Count == 0)
					return;
				next = txQueue.Dequeue();
				waitingAck = true;
				ackWaitStarted = DateTime.UtcNow;
			}
			WriteLine(next);
		}

		public void Dispose()
		{
			Close();
		}

		private void WriteLine(string line)
		{
			SerialPort p;
			lock (gate)
				p = port;
			if ((p == null) || !p.IsOpen)
				return;
			try
			{
				p.Write(line);
				if (!line.EndsWith("\n"))
					p.Write("\n");
				RaiseStatus("> " + line.TrimEnd());
			}
			catch (Exception ex)
			{
				RaiseStatus("TX " + ex.Message);
			}
		}

		private void SendRaw(byte[] bytes)
		{
			SerialPort p;
			lock (gate)
				p = port;
			if ((p == null) || !p.IsOpen)
				return;
			try
			{
				p.Write(bytes, 0, bytes.Length);
			}
			catch (Exception ex)
			{
				RaiseStatus("TX " + ex.Message);
			}
		}

		private void OnDataReceived(object sender, SerialDataReceivedEventArgs e)
		{
			try
			{
				OnDataReceivedCore(sender);
			}
			catch (Exception ex)
			{
				CloseLog.Write("Serial DataReceived", ex);
			}
		}

		private void OnDataReceivedCore(object sender)
		{
			SerialPort p = sender as SerialPort;
			if (p == null)
				return;
			string chunk;
			try
			{
				chunk = p.ReadExisting();
			}
			catch
			{
				return;
			}
			if (string.IsNullOrEmpty(chunk))
				return;
			foreach (char ch in chunk)
			{
				if (ch == (char)AckChar)
				{
					lock (gate)
						waitingAck = false;
					Pump();
					continue;
				}
				if ((ch == '\r') || (ch == '\n'))
				{
					if (rxLine.Length > 0)
					{
						string line = rxLine.ToString();
						rxLine.Length = 0;
						HandleLine(line);
					}
					continue;
				}
				if (ch >= 32)
					rxLine.Append(ch);
			}
		}

		private void HandleLine(string line)
		{
			RaiseLine(line);
			if (line.StartsWith(">Hy:"))
			{
				lastIdent = line;
				RaiseStatus(line);
			}
			if (line.StartsWith(">PO:"))
				ParsePo(line);
		}

		private void ParsePo(string line)
		{
			ArmKinematics.Pose pose = lastLivePose;
			string body = line.Substring(4);
			string[] parts = body.Split(':');
			int partIndex;
			bool sawJoint = false;
			for (partIndex = 0; partIndex < parts.Length; partIndex++)
			{
				string token = parts[partIndex].Trim();
				if (token.Length < 2)
					continue;
				char axis = token[0];
				float value;
				if (!float.TryParse(token.Substring(1), NumberStyles.Float, CultureInfo.InvariantCulture, out value))
					continue;
				if (axis == 'X')
				{
					pose.J1Deg = value;
					sawJoint = true;
				}
				else if (axis == 'Y')
				{
					pose.J2Deg = value;
					sawJoint = true;
				}
				else if (axis == 'Z')
				{
					pose.J3Deg = value;
					sawJoint = true;
				}
				else if (axis == 'A')
				{
					pose.J4Deg = value;
					sawJoint = true;
				}
			}
			if (!sawJoint)
				return;
			lastLivePose = pose;
			Action<ArmKinematics.Pose> handler = PositionReceived;
			if (handler != null)
				handler(pose);
		}

		private void RaiseLine(string line)
		{
			Action<string> handler = LineReceived;
			if (handler != null)
				handler(line);
		}

		private void RaiseStatus(string text)
		{
			Action<string> handler = StatusChanged;
			if (handler != null)
				handler(text);
		}
	}
}
