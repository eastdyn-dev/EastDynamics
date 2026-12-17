// EastDynamics - DaveLap3D vector expression grammar (same as VectorExpression.cs / the HTML builder core.js):
//   literal vectors (x, y, z), scalars, node names, + - * /, unary minus, unit(v), cross(a, b).
using System;
using System.Collections.Generic;
using System.Globalization;
using EastLap.Core;

namespace EastLap.Model
{
    public static class VecExpr
    {
        struct Val { public bool S; public double V; public Vec3 Vec; public static Val Sc(double v) => new Val { S = true, V = v }; public static Val Ve(Vec3 v) => new Val { S = false, Vec = v }; }
        sealed class P
        {
            readonly string s; int i;
            readonly Func<string, Vec3?> look;
            public P(string s, Func<string, Vec3?> look) { this.s = s; this.look = look; }
            void Ws() { while (i < s.Length && char.IsWhiteSpace(s[i])) i++; }
            bool Peek(char c) { Ws(); return i < s.Length && s[i] == c; }
            public Val Expr()
            {
                var l = Term();
                while (true)
                {
                    if (Peek('+')) { i++; l = Bin(l, Term(), '+'); }
                    else if (Peek('-')) { i++; l = Bin(l, Term(), '-'); }
                    else return l;
                }
            }
            Val Term()
            {
                var l = Unary();
                while (true)
                {
                    if (Peek('*')) { i++; l = Bin(l, Unary(), '*'); }
                    else if (Peek('/')) { i++; l = Bin(l, Unary(), '/'); }
                    else return l;
                }
            }
            Val Unary()
            {
                if (Peek('-')) { i++; var a = Unary(); return a.S ? Val.Sc(-a.V) : Val.Ve(-a.Vec); }
                if (Peek('+')) { i++; return Unary(); }
                return Primary();
            }
            Val Primary()
            {
                Ws(); if (i >= s.Length) throw new FormatException("Unexpected end of expression: " + s);
                char c = s[i];
                if (char.IsDigit(c) || c == '.')
                {
                    int st = i; while (i < s.Length && (char.IsDigit(s[i]) || s[i] == '.')) i++;
                    if (i < s.Length && (s[i] == 'e' || s[i] == 'E')) { i++; if (i < s.Length && (s[i] == '+' || s[i] == '-')) i++; while (i < s.Length && char.IsDigit(s[i])) i++; }
                    return Val.Sc(double.Parse(s.Substring(st, i - st), NumberStyles.Float, CultureInfo.InvariantCulture));
                }
                if (char.IsLetter(c) || c == '_')
                {
                    int st = i; while (i < s.Length && (char.IsLetterOrDigit(s[i]) || s[i] == '_')) i++;
                    var name = s.Substring(st, i - st);
                    if (Peek('('))
                    {
                        i++; var args = new List<Val>();
                        if (!Peek(')')) { args.Add(Expr()); while (Peek(',')) { i++; args.Add(Expr()); } }
                        if (!Peek(')')) throw new FormatException("Expected ')' in " + s); i++;
                        // the functions DaveLap3D's VectorExpression supports (validated against it: dlval expr)
                        switch (name) // case-sensitive, as in DaveLap3D
                        {
                            case "unit":
                                Args(name, args, 1);
                                if (args[0].Vec.Norm < 1e-300) throw new FormatException("unit() applied to a zero-length vector: " + s);
                                return Val.Ve(args[0].Vec.Normalized());
                            case "cross": Args(name, args, 2); return Val.Ve(Vec3.Cross(args[0].Vec, args[1].Vec));
                            default: throw new FormatException($"Unknown function '{name}'. Supported: unit, cross.");
                        }
                    }
                    var v = look(name); if (v == null) throw new KeyNotFoundException("Unknown node '" + name + "'");
                    return Val.Ve(v.Value);
                }
                if (c == '(')
                {
                    i++; var a = Expr();
                    if (Peek(','))
                    {
                        i++; var b = Expr(); if (!Peek(',')) throw new FormatException("A vector literal needs three components: " + s); i++;
                        var cc = Expr(); if (!Peek(')')) throw new FormatException("Expected ')' in " + s); i++;
                        return Val.Ve(new Vec3(a.V, b.V, cc.V));
                    }
                    if (!Peek(')')) throw new FormatException("Expected ')' in " + s); i++;
                    return a;
                }
                throw new FormatException($"Unexpected '{c}' in {s}");
            }
            void Args(string name, List<Val> args, int n)
            {
                if (args.Count != n) throw new FormatException($"Function '{name}' expects {n} argument(s) but got {args.Count}: {s}");
                foreach (var a in args) if (a.S) throw new FormatException($"Function '{name}' expects vector arguments: {s}");
            }
            static Val Bin(Val l, Val r, char op)
            {
                switch (op)
                {
                    case '+': if (l.S && r.S) return Val.Sc(l.V + r.V); if (!l.S && !r.S) return Val.Ve(l.Vec + r.Vec); throw new FormatException("Cannot add scalar and vector");
                    case '-': if (l.S && r.S) return Val.Sc(l.V - r.V); if (!l.S && !r.S) return Val.Ve(l.Vec - r.Vec); throw new FormatException("Cannot subtract scalar and vector");
                    case '*': if (l.S && r.S) return Val.Sc(l.V * r.V); if (l.S) return Val.Ve(r.Vec * l.V); if (r.S) return Val.Ve(l.Vec * r.V); throw new FormatException("Vector * vector: use dot() or cross()");
                    default: if (!r.S) throw new FormatException("Division by a vector"); return l.S ? Val.Sc(l.V / r.V) : Val.Ve(l.Vec / r.V);
                }
            }
            public void End() { Ws(); if (i != s.Length) throw new FormatException("Unexpected trailing text in " + s); }
        }

        public static Vec3 EvalVec(string text, Func<string, Vec3?> lookup)
        {
            var p = new P(text, lookup); var v = p.Expr(); p.End();
            if (v.S) throw new FormatException("Expression gives a scalar, a point was expected: " + text);
            return v.Vec;
        }
        public static bool TryEval(string text, Func<string, Vec3?> lookup, out Vec3 v)
        {
            try { v = EvalVec(text, lookup); return true; } catch { v = Vec3.Zero; return false; }
        }
        public static string Literal(Vec3 v) => "(" + Num(v.X) + ", " + Num(v.Y) + ", " + Num(v.Z) + ")";
        public static string Num(double d) => !Stats.Finite(d) || d == 0 ? "0" : d.ToString("R", CultureInfo.InvariantCulture);
    }
}
