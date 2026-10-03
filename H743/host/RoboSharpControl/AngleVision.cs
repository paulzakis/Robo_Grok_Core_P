using System;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Net;
using System.Text;
using System.Text.RegularExpressions;

namespace RoboSharpControl
{
	/* One Grok vision call. Same key locations SharpSerialDisplay uses. */
	internal struct AngleRead
	{
		public bool HasAngle;
		public double Degrees;
		public string Error;
	}

	internal static class AngleVision
	{
		private const string ApiUrl = "https://api.x.ai/v1/responses";
		private const string ModelName = "grok-4.7";
		private const int TimeoutMs = 45000;

		public static AngleRead Ask(string jpegPath)
		{
			AngleRead result = new AngleRead();
			string apiKey = LoadApiKey();
			if (string.IsNullOrEmpty(apiKey))
			{
				result.Error = "no API key";
				return result;
			}
			if (string.IsNullOrEmpty(jpegPath) || !File.Exists(jpegPath))
			{
				result.Error = "no picture";
				return result;
			}
			try
			{
				string jpeg = ToJpegDataUrl(jpegPath);
				string body = BuildRequestJson(jpeg);
				string response = PostJson(apiKey, body);
				string text = ExtractOutputText(response);
				double degrees;
				if (!TryParseAngle(text, out degrees))
				{
					result.Error = string.IsNullOrEmpty(text) ? "no angle" : Trim(text, 80);
					return result;
				}
				result.HasAngle = true;
				result.Degrees = degrees;
			}
			catch (Exception exception)
			{
				result.Error = string.IsNullOrEmpty(exception.Message)
					? exception.GetType().Name
					: Trim(exception.Message, 120);
			}
			return result;
		}

		public static string SaveJpeg(Bitmap frame, string path)
		{
			if (frame == null)
				return "";
			Directory.CreateDirectory(Path.GetDirectoryName(path));
			using (Bitmap fitted = FitWidth(frame, 1280))
				fitted.Save(path, ImageFormat.Jpeg);
			return path;
		}

		private static Bitmap FitWidth(Bitmap source, int maxWidth)
		{
			if (source.Width <= maxWidth)
				return (Bitmap)source.Clone();
			int fittedHeight = source.Height * maxWidth / source.Width;
			if (fittedHeight < 1)
				fittedHeight = 1;
			Bitmap sized = new Bitmap(maxWidth, fittedHeight);
			using (Graphics graphics = Graphics.FromImage(sized))
				graphics.DrawImage(source, 0, 0, maxWidth, fittedHeight);
			return sized;
		}

		private static string LoadApiKey()
		{
			string envKey = Environment.GetEnvironmentVariable("XAI_API_KEY");
			if (!string.IsNullOrEmpty(envKey))
				return envKey.Trim();
			string fileKey = ReadFirstLine(Path.Combine(
				Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData),
				"SSD", "xai_api_key.txt"));
			if (!string.IsNullOrEmpty(fileKey))
				return fileKey;
			return ReadGrokAuthToken();
		}

		private static string ToJpegDataUrl(string path)
		{
			byte[] bytes = File.ReadAllBytes(path);
			return "data:image/jpeg;base64," + Convert.ToBase64String(bytes);
		}

		private static string BuildRequestJson(string imageUrl)
		{
			const string prompt = "The photo shows one blue aluminum hobby-servo horn and a metal ruler behind it. Report the direction the long arm points, in degrees. 0 means the arm is parallel to the ruler and the tip points to the right, toward the orange servo cable. Positive is counterclockwise: straight up, tip toward the top of the photo, is +90. Pointing left along the ruler is +180. Past that, toward the table, keep going above 180 up to 270. Do not wrap to a negative angle while the arm is still turning counterclockwise. A tip below the ruler on the right is negative. Ignore the round hub, the servo body, and the vise. Use the ruler as the zero line. Reply with only JSON {\"angle\": number}. If the blue arm is not visible, reply {\"angle\": null}.";
			StringBuilder json = new StringBuilder();
			json.Append("{\"model\":\"").Append(ModelName).Append("\",");
			json.Append("\"reasoning\":{\"effort\":\"low\"},\"store\":false,");
			json.Append("\"input\":[{\"role\":\"user\",\"content\":[");
			json.Append("{\"type\":\"input_image\",\"image_url\":\"").Append(imageUrl).Append("\",\"detail\":\"high\"},");
			json.Append("{\"type\":\"input_text\",\"text\":\"").Append(EscapeJson(prompt)).Append("\"}");
			json.Append("]}]}");
			return json.ToString();
		}

		private static string PostJson(string apiKey, string body)
		{
			ServicePointManager.SecurityProtocol |= SecurityProtocolType.Tls12;
			HttpWebRequest request = (HttpWebRequest)WebRequest.Create(ApiUrl);
			request.Method = "POST";
			request.ContentType = "application/json";
			request.Headers["Authorization"] = "Bearer " + apiKey;
			request.Timeout = TimeoutMs;
			request.ReadWriteTimeout = TimeoutMs;
			byte[] bytes = Encoding.UTF8.GetBytes(body);
			request.ContentLength = bytes.Length;
			using (Stream stream = request.GetRequestStream())
				stream.Write(bytes, 0, bytes.Length);
			using (HttpWebResponse response = (HttpWebResponse)request.GetResponse())
			using (StreamReader reader = new StreamReader(response.GetResponseStream(), Encoding.UTF8))
				return reader.ReadToEnd();
		}

		private static string ExtractOutputText(string response)
		{
			const string marker = "\"type\":\"output_text\"";
			int markerAt;
			int textKey;
			int quote;
			if (string.IsNullOrEmpty(response))
				return "";
			markerAt = response.IndexOf(marker, StringComparison.Ordinal);
			if (markerAt < 0)
				return "";
			textKey = response.IndexOf("\"text\":", markerAt, StringComparison.Ordinal);
			if (textKey < 0)
				return "";
			quote = response.IndexOf('"', textKey + 7);
			if (quote < 0)
				return "";
			return UnescapeJsonString(response, quote + 1);
		}

		private static bool TryParseAngle(string text, out double degrees)
		{
			Match match;
			degrees = 0.0;
			if (string.IsNullOrEmpty(text))
				return false;
			if (text.IndexOf("null", StringComparison.OrdinalIgnoreCase) >= 0
				&& text.IndexOf("angle", StringComparison.OrdinalIgnoreCase) >= 0
				&& !Regex.IsMatch(text, "\"angle\"\\s*:\\s*-?\\d"))
				return false;
			match = Regex.Match(text, "\"angle\"\\s*:\\s*(-?\\d+(?:\\.\\d+)?)");
			if (!match.Success)
				match = Regex.Match(text, "(-?\\d+(?:\\.\\d+)?)");
			if (!match.Success)
				return false;
			return double.TryParse(match.Groups[1].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out degrees);
		}

		private static string EscapeJson(string text)
		{
			return text.Replace("\\", "\\\\").Replace("\"", "\\\"");
		}

		private static string UnescapeJsonString(string json, int start)
		{
			StringBuilder built = new StringBuilder();
			int index;
			for (index = start; index < json.Length; index++)
			{
				char one = json[index];
				if (one == '"')
					break;
				if ((one == '\\') && (index + 1 < json.Length))
				{
					index++;
					one = json[index];
					if (one == 'n')
						built.Append('\n');
					else if ((one == 'u') && (index + 4 < json.Length))
					{
						int code;
						string hex = json.Substring(index + 1, 4);
						if (int.TryParse(hex, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out code))
							built.Append((char)code);
						index += 4;
					}
					else
						built.Append(one);
				}
				else
					built.Append(one);
			}
			return built.ToString();
		}

		private static string ReadFirstLine(string path)
		{
			try
			{
				string[] lines;
				if (!File.Exists(path))
					return "";
				lines = File.ReadAllLines(path);
				if (lines.Length == 0)
					return "";
				return lines[0].Trim();
			}
			catch (Exception)
			{
				return "";
			}
		}

		private static string ReadGrokAuthToken()
		{
			try
			{
				string path = Path.Combine(
					Environment.GetFolderPath(Environment.SpecialFolder.UserProfile),
					".grok", "auth.json");
				string json;
				int keyAt;
				int colon;
				int quote;
				if (!File.Exists(path))
					return "";
				json = File.ReadAllText(path);
				keyAt = json.IndexOf("\"key\"", StringComparison.Ordinal);
				if (keyAt < 0)
					return "";
				colon = json.IndexOf(':', keyAt);
				if (colon < 0)
					return "";
				quote = json.IndexOf('"', colon + 1);
				if (quote < 0)
					return "";
				return UnescapeJsonString(json, quote + 1);
			}
			catch (Exception)
			{
				return "";
			}
		}

		private static string Trim(string text, int max)
		{
			if (string.IsNullOrEmpty(text) || (text.Length <= max))
				return text;
			return text.Substring(0, max);
		}
	}
}
