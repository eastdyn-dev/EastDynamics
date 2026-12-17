// EastDynamics - MoTeC data logs: i2 .ld binary files and MoTeC / generic CSV exports.
//
// .ld layout (little endian), as documented by the open-source ldparser (gotzl/ldparser, GPL) and the MoTeC i2 files
// themselves - this is an independent C# reader of that layout, not a port:
//   header at 0:   u32 marker, 4 pad, u32 channel-meta pointer, u32 channel-data pointer, 20 pad, u32 event pointer,
//                  24 pad, 3 x u16, u32 serial, char[8] device type, u16 device version, u16, u32 channel count, 4 pad,
//                  char[16] date, 16 pad, char[16] time, 16 pad, char[64] driver, char[64] vehicle, 64 pad,
//                  char[64] venue, 64 pad, 1024 pad, u32 pro-logging, 66 pad, char[64] short comment
//   channel meta:  a linked list, each u32 prev, u32 next, u32 data pointer, u32 sample count, u16 counter,
//                  u16 dtype_a, u16 dtype, u16 frequency (Hz), s16 shift, s16 mul, s16 scale, s16 dec, char[32] name,
//                  char[8] short name, char[12] unit, 40 pad
//   samples:       dtype_a 0x07 -> float (dtype 2 = half, 4 = single); 0, 3, 5 -> integer (2 = int16, 4 = int32);
//                  value = (raw / scale * 10^-dec + shift) * mul
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

namespace EastLap.IO
{
    public sealed class LogChannel
    {
        public string Name = "", ShortName = "", Unit = ""; public double Freq; public double[] Data = new double[0];
        /// <summary>Sample times (s); null = uniform at Freq from t = 0.</summary>
        public double[] Time;
        public double T(int i) => Time != null ? Time[i] : i / Math.Max(1e-9, Freq);
        public double Duration => Data.Length == 0 ? 0 : T(Data.Length - 1);
        public override string ToString() => $"{Name} [{Unit}] {Freq:F0} Hz, {Data.Length} samples";
    }

    public sealed class MotecLog
    {
        public string Source = "", Driver = "", Vehicle = "", Venue = "", Date = "", Time = "", Comment = "", Device = "";
        public List<LogChannel> Channels = new List<LogChannel>();
        public List<string> Notes = new List<string>();
        public LogChannel this[string name] => Channels.FirstOrDefault(c => string.Equals(c.Name, name, StringComparison.OrdinalIgnoreCase))
                                             ?? Channels.FirstOrDefault(c => string.Equals(c.ShortName, name, StringComparison.OrdinalIgnoreCase));
        public double Duration => Channels.Count == 0 ? 0 : Channels.Max(c => c.Duration);

        public static MotecLog Load(string path)
        {
            var ext = Path.GetExtension(path).ToLowerInvariant();
            var log = ext == ".ld" ? ReadLd(File.ReadAllBytes(path)) : ReadCsv(File.ReadAllText(path));
            log.Source = Path.GetFileName(path);
            return log;
        }

        // ------------------------------------------------------------------ .ld
        static string Str(byte[] b, int at, int len)
        {
            if (at < 0 || at + len > b.Length) return "";
            int n = 0; while (n < len && b[at + n] != 0) n++;
            return Encoding.ASCII.GetString(b, at, n).Trim();
        }
        static uint U32(byte[] b, int at) => at + 4 <= b.Length ? BitConverter.ToUInt32(b, at) : 0;
        static ushort U16(byte[] b, int at) => at + 2 <= b.Length ? BitConverter.ToUInt16(b, at) : (ushort)0;
        static short S16(byte[] b, int at) => at + 2 <= b.Length ? BitConverter.ToInt16(b, at) : (short)0;

        static double Half(ushort h)
        {
            int s = (h >> 15) & 1, e = (h >> 10) & 0x1f, f = h & 0x3ff; double v;
            if (e == 0) v = f / 1024.0 * Math.Pow(2, -14);
            else if (e == 31) v = f == 0 ? double.PositiveInfinity : double.NaN;
            else v = (1 + f / 1024.0) * Math.Pow(2, e - 15);
            return s == 1 ? -v : v;
        }

        public static MotecLog ReadLd(byte[] b)
        {
            var log = new MotecLog();
            if (b.Length < 0x6e2) throw new InvalidDataException("not a MoTeC .ld file (too short)");
            // header offsets from the layout above
            uint metaPtr = U32(b, 8), dataPtr = U32(b, 12);
            int p = 0;
            p = 4 + 4 + 4 + 4 + 20 + 4 + 24 + 6;      // after u16 x 3
            p += 4;                                   // serial
            log.Device = Str(b, p, 8); p += 8 + 2 + 2;
            uint nch = U32(b, p); p += 4 + 4;
            log.Date = Str(b, p, 16); p += 16 + 16;
            log.Time = Str(b, p, 16); p += 16 + 16;
            log.Driver = Str(b, p, 64); p += 64;
            log.Vehicle = Str(b, p, 64); p += 64 + 64;
            log.Venue = Str(b, p, 64); p += 64 + 64 + 1024 + 4 + 66;
            log.Comment = Str(b, p, 64);
            var seen = new HashSet<uint>(); uint ptr = metaPtr; int guard = 0;
            while (ptr != 0 && ptr + 124 <= b.Length && seen.Add(ptr) && guard++ < 4096)
            {
                int q = (int)ptr;
                uint next = U32(b, q + 4), dptr = U32(b, q + 8), dlen = U32(b, q + 12);
                ushort dtypeA = U16(b, q + 18), dtype = U16(b, q + 20), freq = U16(b, q + 22);
                short shift = S16(b, q + 24), mul = S16(b, q + 26), scale = S16(b, q + 28), dec = S16(b, q + 30);
                var ch = new LogChannel { Name = Str(b, q + 32, 32), ShortName = Str(b, q + 64, 8), Unit = Str(b, q + 72, 12), Freq = Math.Max(1, (int)freq) };
                bool isFloat = dtypeA == 0x07, isInt = dtypeA == 0 || dtypeA == 3 || dtypeA == 5;
                int size = dtype == 2 ? 2 : dtype == 4 ? 4 : 0;
                if ((isFloat || isInt) && size > 0 && dptr + (long)dlen * size <= b.Length)
                {
                    var d = new double[dlen];
                    double sc = scale == 0 ? 1 : scale, m = mul == 0 ? 1 : mul, pw = Math.Pow(10, -dec);
                    for (int i = 0; i < dlen; i++)
                    {
                        int at = (int)dptr + i * size; double raw;
                        if (isFloat) raw = size == 2 ? Half(U16(b, at)) : BitConverter.ToSingle(b, at);
                        else raw = size == 2 ? BitConverter.ToInt16(b, at) : BitConverter.ToInt32(b, at);
                        d[i] = (raw / sc * pw + shift) * m;
                    }
                    ch.Data = d;
                    log.Channels.Add(ch);
                }
                else log.Notes.Add($"channel '{ch.Name}': data type {dtypeA}/{dtype} not read");
                ptr = next;
            }
            if (log.Channels.Count == 0) throw new InvalidDataException("no channels read from the .ld file");
            if (nch > 0 && nch != log.Channels.Count + log.Notes.Count) log.Notes.Add($"header lists {nch} channels, {log.Channels.Count} were read");
            return log;
        }

        // ------------------------------------------------------------------ CSV (MoTeC i2 export, or any "time + channels" table)
        public static MotecLog ReadCsv(string text)
        {
            var log = new MotecLog();
            var lines = text.Replace("\r", "").Split('\n');
            char sep = lines.Take(40).Count(l => l.Contains(';')) > lines.Take(40).Count(l => l.Contains(',')) ? ';' : ',';
            Func<string, string[]> split = l => SplitCsv(l, sep);
            // the header: the first row whose first cell is "Time" (MoTeC) or that is followed by numeric rows
            int head = -1;
            for (int i = 0; i < Math.Min(lines.Length, 200); i++)
            {
                var c = split(lines[i]); if (c.Length < 2) continue;
                if (c[0].Trim().Equals("Time", StringComparison.OrdinalIgnoreCase) || c[0].Trim().StartsWith("Time", StringComparison.OrdinalIgnoreCase)) { head = i; break; }
                // MoTeC metadata rows: "Venue","Calder", etc.
                if (c[0] == "Venue") log.Venue = c[1]; else if (c[0] == "Driver") log.Driver = c[1]; else if (c[0] == "Vehicle") log.Vehicle = c[1]; else if (c[0] == "Log Date") log.Date = c[1];
            }
            if (head < 0)
                for (int i = 0; i < Math.Min(lines.Length - 1, 200); i++)
                {
                    var c = split(lines[i]); var n = split(lines[i + 1]);
                    if (c.Length >= 2 && c.All(x => !IsNum(x)) && n.Length == c.Length && n.All(IsNum)) { head = i; break; }
                }
            if (head < 0) throw new InvalidDataException("no header row (a 'Time' column) found");
            var names = split(lines[head]).Select(s => s.Trim()).ToArray();
            int r = head + 1; string[] units = null;
            // an optional units row, then blank rows (MoTeC writes units, then an empty line)
            if (r < lines.Length) { var u = split(lines[r]); if (u.Length > 0 && !u.Where(x => x.Trim().Length > 0).All(IsNum)) { units = u.Select(s => s.Trim()).ToArray(); r++; } }
            var cols = names.Select(_ => new List<double>()).ToArray();
            for (; r < lines.Length; r++)
            {
                var c = split(lines[r]); if (c.Length < 2 || c.All(x => x.Trim().Length == 0)) continue;
                if (!IsNum(c[0])) continue;
                for (int j = 0; j < names.Length; j++) cols[j].Add(j < c.Length && double.TryParse(c[j], NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : double.NaN);
            }
            if (cols[0].Count < 2) throw new InvalidDataException("no data rows");
            var t = cols[0].ToArray(); double dt = (t[t.Length - 1] - t[0]) / (t.Length - 1); double t0 = t[0];
            for (int j = 1; j < names.Length; j++)
            {
                if (string.IsNullOrWhiteSpace(names[j])) continue;
                log.Channels.Add(new LogChannel { Name = names[j], Unit = units != null && j < units.Length ? units[j] : "", Freq = dt > 0 ? 1 / dt : 1, Data = cols[j].ToArray(), Time = t.Select(x => x - t0).ToArray() });
            }
            return log;
        }

        static bool IsNum(string s) => double.TryParse(s.Trim().Trim('"'), NumberStyles.Float, CultureInfo.InvariantCulture, out _);
        static string[] SplitCsv(string line, char sep)
        {
            var res = new List<string>(); var sb = new StringBuilder(); bool q = false;
            foreach (var ch in line)
            {
                if (ch == '"') { q = !q; continue; }
                if (ch == sep && !q) { res.Add(sb.ToString()); sb.Clear(); continue; }
                sb.Append(ch);
            }
            res.Add(sb.ToString()); return res.ToArray();
        }

        /// <summary>Writes a minimal .ld file (float32 channels, GPS as int32 at 1e-7 deg) - used by the tests and to hand simulated runs to i2.</summary>
        public static byte[] WriteLd(MotecLog log)
        {
            const int headerLen = 0x6e2 + 126, metaLen = 124;
            int n = log.Channels.Count, metaStart = headerLen, dataStart = metaStart + n * metaLen;
            // GPS coordinates are written as int32 at 1e-7 deg (as MoTeC loggers do): float32 would quantise them to ~0.4 m
            Func<LogChannel, bool> gps = c => (c.Unit ?? "").ToLowerInvariant().StartsWith("deg") && c.Data.Length > 0 && c.Data.Max(Math.Abs) > 1 && c.Data.Max(Math.Abs) <= 180
                                            && (c.Name.IndexOf("lat", StringComparison.OrdinalIgnoreCase) >= 0 || c.Name.IndexOf("lon", StringComparison.OrdinalIgnoreCase) >= 0);
            int total = dataStart + log.Channels.Sum(c => c.Data.Length * 4);
            var b = new byte[total];
            void W32(int at, uint v) => BitConverter.GetBytes(v).CopyTo(b, at);
            void W16(int at, ushort v) => BitConverter.GetBytes(v).CopyTo(b, at);
            void WS(int at, string s, int len) { var e = Encoding.ASCII.GetBytes(s ?? ""); Array.Copy(e, 0, b, at, Math.Min(len - 1, e.Length)); }
            W32(0, 0x40); W32(8, (uint)metaStart); W32(12, (uint)dataStart);
            int p = 4 + 4 + 4 + 4 + 20 + 4 + 24 + 6 + 4; WS(p, "ADL", 8); p += 8 + 2 + 2; W32(p, (uint)n); p += 8;
            WS(p, log.Date, 16); p += 32; WS(p, log.Time, 16); p += 32; WS(p, log.Driver, 64); p += 64; WS(p, log.Vehicle, 64); p += 128; WS(p, log.Venue, 64);
            int d = dataStart;
            for (int i = 0; i < n; i++)
            {
                var c = log.Channels[i]; int q = metaStart + i * metaLen;
                W32(q, i == 0 ? 0 : (uint)(q - metaLen)); W32(q + 4, i == n - 1 ? 0 : (uint)(q + metaLen)); W32(q + 8, (uint)d); W32(q + 12, (uint)c.Data.Length);
                bool asInt = gps(c);
                W16(q + 16, (ushort)i); W16(q + 18, (ushort)(asInt ? 0x03 : 0x07)); W16(q + 20, 4); W16(q + 22, (ushort)Math.Max(1, Math.Round(c.Freq)));
                W16(q + 24, 0); W16(q + 26, 1); W16(q + 28, 1); W16(q + 30, (ushort)(asInt ? 7 : 0));
                WS(q + 32, c.Name, 32); WS(q + 64, c.ShortName, 8); WS(q + 72, c.Unit, 12);
                foreach (var v in c.Data)
                {
                    if (asInt) BitConverter.GetBytes((int)Math.Round(v * 1e7)).CopyTo(b, d); else BitConverter.GetBytes((float)v).CopyTo(b, d);
                    d += 4;
                }
            }
            return b;
        }
    }
}
