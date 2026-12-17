// EastDynamics - reader for MATLAB level 5 .mat files (the format tyre test data is often handed out in).
// Reads numeric arrays (any stored integer or float type, as double), char arrays, cell arrays and structs, compressed or
// not. Not supported: v7.3 files (HDF5), sparse and complex arrays, objects; those variables are skipped.
// Written from MathWorks' published "MAT-File Format" document.
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;

namespace EastLap.Tyres.Fitting
{
    public sealed class MatVar
    {
        public string Name = "";
        public int[] Dims = new int[0];
        /// <summary>Numeric data in column-major order (null for char, cell and struct).</summary>
        public double[] Data;
        public string Text;
        public List<MatVar> Cells;
        /// <summary>Struct fields of element 0 (a 1x1 struct is the usual case).</summary>
        public Dictionary<string, MatVar> Fields;
        public override string ToString() => Name + " [" + string.Join("x", Dims) + "]";
    }

    public static class MatFile
    {
        const int miINT8 = 1, miUINT8 = 2, miINT16 = 3, miUINT16 = 4, miINT32 = 5, miUINT32 = 6, miSINGLE = 7, miDOUBLE = 9, miINT64 = 12, miUINT64 = 13,
            miMATRIX = 14, miCOMPRESSED = 15, miUTF8 = 16, miUTF16 = 17, miUTF32 = 18;
        const int mxCELL = 1, mxSTRUCT = 2, mxOBJECT = 3, mxCHAR = 4, mxSPARSE = 5;

        public static Dictionary<string, MatVar> Load(string path) => Read(File.ReadAllBytes(path));

        /// <summary>Largest uncompressed variable read (a guard against damaged or hostile files).</summary>
        const int MaxInflated = 512 << 20;
        const int MaxDepth = 32;

        /// <summary>Reads the variables. A damaged or truncated file gives a FormatException, never a crash.</summary>
        public static Dictionary<string, MatVar> Read(byte[] bytes)
        {
            try { return ReadVars(bytes); }
            catch (Exception ex) when (ex is IndexOutOfRangeException || ex is ArgumentException || ex is OverflowException || ex is InvalidDataException || ex is OutOfMemoryException)
            {
                throw new FormatException("The .mat file is damaged or truncated (" + ex.Message + ").", ex);
            }
        }

        static Dictionary<string, MatVar> ReadVars(byte[] bytes)
        {
            if (bytes.Length < 128) throw new FormatException("Not a .mat file (too short).");
            string head = Encoding.ASCII.GetString(bytes, 0, 116);
            if (head.StartsWith("MATLAB 7.3", StringComparison.Ordinal) || bytes.Length > 512 && Encoding.ASCII.GetString(bytes, 512, 4) == "\x89HDF")
                throw new FormatException("This .mat file is MATLAB v7.3 (HDF5). Save it again in MATLAB with save(..., '-v7') or export the data as text.");
            if (!head.StartsWith("MATLAB 5.0", StringComparison.Ordinal)) throw new FormatException("Not a MATLAB level 5 .mat file.");
            if (bytes[126] != (byte)'I' || bytes[127] != (byte)'M') throw new FormatException("Big-endian .mat files are not supported.");
            var vars = new Dictionary<string, MatVar>(StringComparer.Ordinal);
            int pos = 128;
            while (pos + 8 <= bytes.Length)
            {
                int type = BitConverter.ToInt32(bytes, pos), size = BitConverter.ToInt32(bytes, pos + 4);
                int start = pos + 8;
                if (size < 0 || start + size > bytes.Length) break;
                MatVar v = null;
                try
                {
                    if (type == miCOMPRESSED) { var raw = Inflate(bytes, start, size); v = Element(raw, 0, 0, out _); }
                    else if (type == miMATRIX) v = Matrix(bytes, start, size, 0);
                }
                catch (NotSupportedException) { v = null; }
                if (v != null && v.Name.Length > 0) vars[v.Name] = v;
                pos = start + size; if (type != miCOMPRESSED) pos = Align8(pos);
            }
            return vars;
        }

        static int Align8(int p) => (p + 7) & ~7;

        static byte[] Inflate(byte[] b, int start, int size)
        {
            // zlib stream: 2-byte header, deflate data, 4-byte Adler-32
            if (size < 2) throw new FormatException("Empty compressed block in the .mat file.");
            using (var ms = new MemoryStream(b, start + 2, size - 2))
            using (var z = new DeflateStream(ms, CompressionMode.Decompress))
            using (var o = new MemoryStream())
            {
                var buf = new byte[81920]; int n;
                while (true)
                {
                    try { n = z.Read(buf, 0, buf.Length); }
                    catch (IOException ex) { throw new FormatException("A compressed block in the .mat file is damaged (" + ex.Message + ").", ex); }
                    if (n <= 0) break;
                    if (o.Length + n > MaxInflated) throw new FormatException($"A variable in the .mat file unpacks to more than {MaxInflated >> 20} MB.");
                    o.Write(buf, 0, n);
                }
                return o.ToArray();
            }
        }

        /// <summary>A tagged element at pos (small format or normal); returns its type, the start and the size of its data.</summary>
        static void Tag(byte[] b, int pos, out int type, out int start, out int size, out int next)
        {
            if (pos < 0 || pos + 8 > b.Length) throw new FormatException("The .mat file ends inside a data element.");
            uint w = BitConverter.ToUInt32(b, pos);
            if ((w >> 16) != 0) { type = (int)(w & 0xFFFF); size = (int)(w >> 16); start = pos + 4; next = pos + 8; if (size > 4) throw new FormatException("Bad small data element in the .mat file."); }
            else { type = (int)w; size = BitConverter.ToInt32(b, pos + 4); start = pos + 8; if (size < 0 || size > b.Length - start) throw new FormatException("A data element runs past the end of the .mat file."); next = Align8(start + size); }
        }

        static MatVar Element(byte[] b, int pos, int depth, out int next)
        {
            Tag(b, pos, out int type, out int start, out int size, out next);
            if (type != miMATRIX) return null;
            return Matrix(b, start, size, depth);
        }

        static MatVar Matrix(byte[] b, int start, int size, int depth)
        {
            if (depth > MaxDepth) throw new FormatException($"Cells or structs nested more than {MaxDepth} deep in the .mat file.");
            var v = new MatVar();
            if (size == 0) return v;
            int p = start;
            Tag(b, p, out _, out int fs, out _, out p);
            int cls = b[fs] & 0xFF; bool complex = (b[fs + 1] & 0x08) != 0;
            Tag(b, p, out _, out int ds, out int dsz, out p);
            v.Dims = new int[dsz / 4]; for (int i = 0; i < v.Dims.Length; i++) v.Dims[i] = BitConverter.ToInt32(b, ds + 4 * i);
            Tag(b, p, out _, out int ns, out int nsz, out p);
            v.Name = Encoding.ASCII.GetString(b, ns, nsz).TrimEnd('\0');
            if (v.Dims.Any(x => x < 0)) throw new FormatException("Negative array size in the .mat file.");
            long total = v.Dims.Aggregate(1L, (a, x) => Math.Min(a * x, long.MaxValue / 2));
            // every element takes at least one byte (a cell or struct element at least an 8-byte tag): a larger count is a damaged file
            if (total > size) throw new FormatException($"Variable {v.Name} claims more elements than its data holds.");
            int count = (int)total;
            if (cls == mxCELL)
            {
                v.Cells = new List<MatVar>();
                for (int i = 0; i < count; i++) { v.Cells.Add(Element(b, p, depth + 1, out int nx) ?? new MatVar()); p = nx; }
                return v;
            }
            if (cls == mxSTRUCT)
            {
                Tag(b, p, out _, out int ls, out _, out p); int flen = BitConverter.ToInt32(b, ls);
                if (flen <= 0 || flen > 64) throw new FormatException("Bad struct field name length in the .mat file.");
                Tag(b, p, out _, out int fns, out int fnsz, out p);
                var names = new List<string>();
                for (int i = 0; i + flen <= fnsz; i += flen) names.Add(Encoding.ASCII.GetString(b, fns + i, flen).TrimEnd('\0'));
                v.Fields = new Dictionary<string, MatVar>(StringComparer.Ordinal);
                for (int e = 0; e < count; e++)
                    foreach (var n in names)
                    {
                        var f = Element(b, p, depth + 1, out int nx) ?? new MatVar(); p = nx; f.Name = n;
                        if (e == 0) v.Fields[n] = f;
                    }
                return v;
            }
            if (cls == mxOBJECT || cls == mxSPARSE || complex) throw new NotSupportedException();
            Tag(b, p, out int rt, out int rs, out int rsz, out p);
            if (cls == mxCHAR)
            {
                string s = rt == miUTF16 || rt == miUINT16 ? Encoding.Unicode.GetString(b, rs, rsz) : rt == miUTF32 ? Encoding.UTF32.GetString(b, rs, rsz) : Encoding.UTF8.GetString(b, rs, rsz);
                // a char matrix is stored column-major: for one row that is the string itself
                if (v.Dims.Length == 2 && v.Dims[0] > 1 && v.Dims[1] > 0)
                {
                    int r = v.Dims[0], c = v.Dims[1]; var sb = new StringBuilder();
                    for (int i = 0; i < r; i++) { for (int j = 0; j < c && j * r + i < s.Length; j++) sb.Append(s[j * r + i]); if (i < r - 1) sb.Append('\n'); }
                    s = sb.ToString();
                }
                v.Text = s.TrimEnd('\0', ' ');
                return v;
            }
            v.Data = Numbers(b, rt, rs, rsz, count);
            return v;
        }

        static double[] Numbers(byte[] b, int type, int s, int size, int count)
        {
            int w = type == miINT8 || type == miUINT8 ? 1 : type == miINT16 || type == miUINT16 ? 2 : type == miINT32 || type == miUINT32 || type == miSINGLE ? 4 : 8;
            int n = Math.Min(count, size / w); var d = new double[count];
            for (int i = 0; i < n; i++)
            {
                int o = s + i * w;
                switch (type)
                {
                    case miINT8: d[i] = (sbyte)b[o]; break;
                    case miUINT8: d[i] = b[o]; break;
                    case miINT16: d[i] = BitConverter.ToInt16(b, o); break;
                    case miUINT16: d[i] = BitConverter.ToUInt16(b, o); break;
                    case miINT32: d[i] = BitConverter.ToInt32(b, o); break;
                    case miUINT32: d[i] = BitConverter.ToUInt32(b, o); break;
                    case miSINGLE: d[i] = BitConverter.ToSingle(b, o); break;
                    case miDOUBLE: d[i] = BitConverter.ToDouble(b, o); break;
                    case miINT64: d[i] = BitConverter.ToInt64(b, o); break;
                    case miUINT64: d[i] = BitConverter.ToUInt64(b, o); break;
                    default: throw new NotSupportedException();
                }
            }
            return d;
        }
    }
}
