// EastDynamics - expression language shared by setup inputs (a spring rate as a function of travel, brake bias as a
// function of speed, aero coefficients as functions of ride height and speed) and by math channels on results.
//
//   numbers 1, 2.5, 1e-3   operators + - * / % ** ^ (power, right associative)   comparisons < <= > >= == !=
//   logic && || ! (or: and or not)   constants pi e   functions sqrt exp log log10 sin cos tan asin acos atan atan2 abs
//   sign min max clamp pow floor ceil round if(c,a,b) ifBetween(v,lo,hi)   conditionals: a when c [otherwise b],
//   if (c) { a } else if (d) { b } else { c }   identifiers may contain dots (chassis.wheelbase), calls f(x),
//   indexed lookups name[value unit] / name[axis = value unit] (used by math channels).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;

namespace EastLap.Core
{
    public sealed class ExprError : Exception
    {
        public readonly int Position;
        public ExprError(string msg, int pos) : base(msg) { Position = pos; }
    }

    public abstract class ExprNode { public int Pos; }
    public sealed class NumNode : ExprNode { public double V; }
    public sealed class IdentNode : ExprNode { public string Name; }
    public sealed class UnaryNode : ExprNode { public string Op; public ExprNode A; }
    public sealed class BinaryNode : ExprNode { public string Op; public ExprNode A, B; }
    public sealed class CallNode : ExprNode { public string Name; public List<ExprNode> Args = new List<ExprNode>(); }
    /// <summary>name[value unit] or name[axis = value unit]: the value of a channel where an axis channel first reaches a value.</summary>
    public sealed class IndexNode : ExprNode { public string Name, Axis, Unit; public ExprNode At; }
    /// <summary>a when c otherwise b; if (c) { a } else { b } (Else may be null: missing value).</summary>
    public sealed class CondNode : ExprNode { public ExprNode Cond, Then, Else; }

    public sealed class Expr
    {
        public readonly string Source; public readonly ExprNode Root;
        Expr(string s, ExprNode r) { Source = s; Root = r; }

        public static readonly string[] Functions = { "sqrt", "exp", "log", "log10", "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "abs", "sign", "min", "max", "clamp", "pow", "floor", "ceil", "round", "if", "ifBetween" };
        public static readonly HashSet<string> Reserved = new HashSet<string>(Functions.Concat(new[] { "pi", "e", "x", "if", "else", "when", "otherwise", "and", "or", "not", "null", "true", "false", "metrics" }), StringComparer.Ordinal);

        public static Expr Parse(string s)
        {
            if (s == null || s.Trim().Length == 0) throw new ExprError("Empty expression", 0);
            if (s.Length > 4000) throw new ExprError("Expression longer than 4000 characters", 4000);
            var p = new Parser(Lex(s)); var r = p.ParseExpr(); p.Expect(TokKind.End);
            return new Expr(s, r);
        }
        public static bool TryParse(string s, out Expr e, out string error)
        {
            try { e = Parse(s); error = null; return true; }
            catch (ExprError ex) { e = null; error = $"{ex.Message} (at {ex.Position + 1})"; return false; }
        }

        /// <summary>Identifiers the expression reads (variables, not functions or constants).</summary>
        public IEnumerable<string> Variables() { var set = new HashSet<string>(); Walk(Root, n => { if (n is IdentNode i && i.Name != "pi" && i.Name != "e" && i.Name != "true" && i.Name != "false") set.Add(i.Name); }); return set; }
        /// <summary>Called functions not in the scalar library (e.g. channel references vCar(x)).</summary>
        public IEnumerable<string> Calls() { var set = new HashSet<string>(); Walk(Root, n => { if (n is CallNode c && !Functions.Contains(c.Name)) set.Add(c.Name); if (n is IndexNode ix) set.Add(ix.Name); }); return set; }
        public static void Walk(ExprNode n, Action<ExprNode> f)
        {
            if (n == null) return; f(n);
            switch (n)
            {
                case UnaryNode u: Walk(u.A, f); break;
                case BinaryNode b: Walk(b.A, f); Walk(b.B, f); break;
                case CallNode c: foreach (var a in c.Args) Walk(a, f); break;
                case IndexNode ix: Walk(ix.At, f); break;
                case CondNode cn: Walk(cn.Cond, f); Walk(cn.Then, f); Walk(cn.Else, f); break;
            }
        }

        /// <summary>Scalar evaluation. vars supplies identifier values (NaN = unknown); fn optionally supplies other calls. Missing values propagate as NaN.</summary>
        public double Eval(Func<string, double> vars, Func<string, double[], double> fn = null) => Ev(Root, vars, fn);
        public double Eval(IDictionary<string, double> vars) => Eval(k => vars != null && vars.TryGetValue(k, out var v) ? v : double.NaN);

        static double Ev(ExprNode n, Func<string, double> vars, Func<string, double[], double> fn)
        {
            switch (n)
            {
                case NumNode k: return k.V;
                case IdentNode id:
                    if (id.Name == "pi") return Math.PI; if (id.Name == "e") return Math.E; if (id.Name == "true") return 1; if (id.Name == "false") return 0;
                    if (vars == null) throw new ExprError($"Unknown name '{id.Name}'", id.Pos);
                    return vars(id.Name);
                case UnaryNode u:
                    { double a = Ev(u.A, vars, fn); return u.Op == "-" ? -a : u.Op == "!" ? (Truth(a) ? 0 : 1) : a; }
                case BinaryNode b:
                    {
                        if (b.Op == "&&") { double l = Ev(b.A, vars, fn); if (double.IsNaN(l)) return double.NaN; return !Truth(l) ? 0 : (Truth(Ev(b.B, vars, fn)) ? 1 : 0); }
                        if (b.Op == "||") { double l = Ev(b.A, vars, fn); if (double.IsNaN(l)) return double.NaN; return Truth(l) ? 1 : (Truth(Ev(b.B, vars, fn)) ? 1 : 0); }
                        return Bin(b.Op, Ev(b.A, vars, fn), Ev(b.B, vars, fn));
                    }
                case CondNode c:
                    { double t = Ev(c.Cond, vars, fn); if (double.IsNaN(t)) return double.NaN; return Truth(t) ? Ev(c.Then, vars, fn) : c.Else != null ? Ev(c.Else, vars, fn) : double.NaN; }
                case CallNode call:
                    {
                        if (call.Name == "if" && call.Args.Count == 3) { double t = Ev(call.Args[0], vars, fn); return double.IsNaN(t) ? double.NaN : Truth(t) ? Ev(call.Args[1], vars, fn) : Ev(call.Args[2], vars, fn); }
                        var a = call.Args.Select(q => Ev(q, vars, fn)).ToArray();
                        if (Functions.Contains(call.Name)) return Fn(call.Name, a, call.Pos);
                        if (fn != null) return fn(call.Name, a);
                        throw new ExprError($"Unknown function '{call.Name}'", call.Pos);
                    }
                case IndexNode ix:
                    if (fn != null) return fn("[]" + ix.Name, new[] { Ev(ix.At, vars, fn) });
                    throw new ExprError($"Indexed lookup '{ix.Name}[...]' is only available in math channels", ix.Pos);
            }
            return double.NaN;
        }
        public static bool Truth(double v) => !double.IsNaN(v) && v != 0;
        public static double Bin(string op, double a, double b)
        {
            switch (op)
            {
                case "+": return a + b; case "-": return a - b; case "*": return a * b; case "/": return a / b; case "%": return a % b;
                case "**": return Math.Pow(a, b);
                case "<": return double.IsNaN(a) || double.IsNaN(b) ? double.NaN : a < b ? 1 : 0;
                case "<=": return double.IsNaN(a) || double.IsNaN(b) ? double.NaN : a <= b ? 1 : 0;
                case ">": return double.IsNaN(a) || double.IsNaN(b) ? double.NaN : a > b ? 1 : 0;
                case ">=": return double.IsNaN(a) || double.IsNaN(b) ? double.NaN : a >= b ? 1 : 0;
                case "==": return double.IsNaN(a) || double.IsNaN(b) ? double.NaN : a == b ? 1 : 0;
                case "!=": return double.IsNaN(a) || double.IsNaN(b) ? double.NaN : a != b ? 1 : 0;
            }
            return double.NaN;
        }
        public static double Fn(string name, double[] a, int pos = 0)
        {
            double A(int i) => i < a.Length ? a[i] : double.NaN;
            void N(int n) { if (a.Length != n) throw new ExprError($"{name}() takes {n} argument{(n == 1 ? "" : "s")}", pos); }
            switch (name)
            {
                case "sqrt": N(1); return Math.Sqrt(A(0)); case "exp": N(1); return Math.Exp(A(0)); case "log": N(1); return Math.Log(A(0)); case "log10": N(1); return Math.Log10(A(0));
                case "sin": N(1); return Math.Sin(A(0)); case "cos": N(1); return Math.Cos(A(0)); case "tan": N(1); return Math.Tan(A(0));
                case "asin": N(1); return Math.Asin(A(0)); case "acos": N(1); return Math.Acos(A(0)); case "atan": N(1); return Math.Atan(A(0)); case "atan2": N(2); return Math.Atan2(A(0), A(1));
                case "abs": N(1); return Math.Abs(A(0)); case "sign": N(1); return Math.Sign(A(0)); case "floor": N(1); return Math.Floor(A(0)); case "ceil": N(1); return Math.Ceiling(A(0)); case "round": N(1); return Math.Round(A(0));
                case "pow": N(2); return Math.Pow(A(0), A(1));
                case "min": if (a.Length < 1) throw new ExprError("min() needs arguments", pos); return a.Min();
                case "max": if (a.Length < 1) throw new ExprError("max() needs arguments", pos); return a.Max();
                case "clamp": N(3); return Math.Max(A(1), Math.Min(A(2), A(0)));
                case "ifBetween": N(3); return double.IsNaN(A(0)) ? double.NaN : (A(0) >= A(1) && A(0) <= A(2) ? 1 : 0);
                case "if": N(3); return Truth(A(0)) ? A(1) : A(2);
            }
            throw new ExprError($"Unknown function '{name}'", pos);
        }

        /// <summary>Normalised text: single spaces around binary operators, no redundant spacing.</summary>
        public string Format() => Fmt(Root, 0);
        static int Prec(string op) => op == "||" ? 1 : op == "&&" ? 2 : (op == "<" || op == "<=" || op == ">" || op == ">=" || op == "==" || op == "!=") ? 3 : (op == "+" || op == "-") ? 4 : (op == "*" || op == "/" || op == "%") ? 5 : op == "**" ? 7 : 0;
        static string Fmt(ExprNode n, int outer)
        {
            switch (n)
            {
                case NumNode k: return k.V.ToString("R", CultureInfo.InvariantCulture);
                case IdentNode i: return i.Name;
                case UnaryNode u: { var s = (u.Op == "!" ? "!" : u.Op) + Fmt(u.A, 6); return outer > 6 ? "(" + s + ")" : s; }
                case BinaryNode b:
                    {
                        int p = Prec(b.Op); var s = b.Op == "**" ? $"{Fmt(b.A, p + 1)}**{Fmt(b.B, p)}" : $"{Fmt(b.A, p)} {b.Op} {Fmt(b.B, p + 1)}";
                        return p < outer ? "(" + s + ")" : s;
                    }
                case CallNode c: return c.Name + "(" + string.Join(", ", c.Args.Select(q => Fmt(q, 0))) + ")";
                case IndexNode ix: return $"{ix.Name}[{(ix.Axis != null ? ix.Axis + " = " : "")}{Fmt(ix.At, 0)}{(ix.Unit != null ? " " + ix.Unit : "")}]";
                case CondNode cn: { var s = $"{Fmt(cn.Then, 1)} when {Fmt(cn.Cond, 1)}" + (cn.Else != null ? $" otherwise {Fmt(cn.Else, 1)}" : ""); return outer > 0 ? "(" + s + ")" : s; }
            }
            return "";
        }

        // ------------------------------------------------------------------ lexer
        enum TokKind { Num, Id, Op, LParen, RParen, LBrace, RBrace, LBrack, RBrack, Comma, End }
        struct Tok { public TokKind K; public string S; public double V; public int Pos; public override string ToString() => K == TokKind.End ? "end" : S; }
        static List<Tok> Lex(string s)
        {
            var t = new List<Tok>(); int i = 0;
            while (i < s.Length)
            {
                char c = s[i];
                if (char.IsWhiteSpace(c)) { i++; continue; }
                if (char.IsDigit(c) || (c == '.' && i + 1 < s.Length && char.IsDigit(s[i + 1])))
                {
                    int j = i; while (j < s.Length && (char.IsDigit(s[j]) || s[j] == '.')) j++;
                    if (j < s.Length && (s[j] == 'e' || s[j] == 'E') && j + 1 < s.Length && (char.IsDigit(s[j + 1]) || ((s[j + 1] == '-' || s[j + 1] == '+') && j + 2 < s.Length && char.IsDigit(s[j + 2]))))
                    { j += 2; while (j < s.Length && char.IsDigit(s[j])) j++; }
                    var txt = s.Substring(i, j - i);
                    if (!double.TryParse(txt, NumberStyles.Float, CultureInfo.InvariantCulture, out double v)) throw new ExprError($"Bad number '{txt}'", i);
                    if (j < s.Length && (char.IsLetter(s[j]) || s[j] == '_')) throw new ExprError("Multiplication must be written explicitly (2*x, not 2x)", j);
                    t.Add(new Tok { K = TokKind.Num, S = txt, V = v, Pos = i }); i = j; continue;
                }
                if (char.IsLetter(c) || c == '_')
                {
                    int j = i; while (j < s.Length && (char.IsLetterOrDigit(s[j]) || s[j] == '_' || (s[j] == '.' && j + 1 < s.Length && (char.IsLetter(s[j + 1]) || s[j + 1] == '_')))) j++;
                    t.Add(new Tok { K = TokKind.Id, S = s.Substring(i, j - i), Pos = i }); i = j; continue;
                }
                string two = i + 1 < s.Length ? s.Substring(i, 2) : "";
                if (two == "**" || two == "<=" || two == ">=" || two == "==" || two == "!=" || two == "&&" || two == "||") { t.Add(new Tok { K = TokKind.Op, S = two, Pos = i }); i += 2; continue; }
                switch (c)
                {
                    case '+': case '-': case '*': case '/': case '%': case '<': case '>': case '!': case '=': t.Add(new Tok { K = TokKind.Op, S = c.ToString(), Pos = i }); break;
                    case '^': t.Add(new Tok { K = TokKind.Op, S = "**", Pos = i }); break;
                    case '(': t.Add(new Tok { K = TokKind.LParen, S = "(", Pos = i }); break;
                    case ')': t.Add(new Tok { K = TokKind.RParen, S = ")", Pos = i }); break;
                    case '{': t.Add(new Tok { K = TokKind.LBrace, S = "{", Pos = i }); break;
                    case '}': t.Add(new Tok { K = TokKind.RBrace, S = "}", Pos = i }); break;
                    case '[': t.Add(new Tok { K = TokKind.LBrack, S = "[", Pos = i }); break;
                    case ']': t.Add(new Tok { K = TokKind.RBrack, S = "]", Pos = i }); break;
                    case ',': t.Add(new Tok { K = TokKind.Comma, S = ",", Pos = i }); break;
                    default: throw new ExprError($"Unexpected character '{c}'", i);
                }
                i++;
            }
            t.Add(new Tok { K = TokKind.End, S = "", Pos = s.Length });
            return t;
        }

        // ------------------------------------------------------------------ parser
        sealed class Parser
        {
            readonly List<Tok> t; int p, depth;
            public Parser(List<Tok> toks) { t = toks; }
            Tok Peek => t[p];
            Tok Next() => t[p++];
            bool IsOp(string s) => Peek.K == TokKind.Op && Peek.S == s;
            bool IsWord(string s) => Peek.K == TokKind.Id && Peek.S == s;
            public void Expect(TokKind k) { if (Peek.K != k) throw new ExprError(k == TokKind.End ? $"Unexpected '{Peek}'" : $"Expected {k} but found '{Peek}'", Peek.Pos); p++; }
            void Enter() { if (++depth > 40) throw new ExprError("Brackets nested too deeply", Peek.Pos); }

            public ExprNode ParseExpr()
            {
                Enter();
                var v = Or();
                if (IsWord("when"))
                {
                    int pos = Next().Pos; var c = Or(); ExprNode els = null;
                    if (IsWord("otherwise")) { Next(); els = Or(); }
                    v = new CondNode { Cond = c, Then = v, Else = els, Pos = pos };
                }
                else if (IsWord("otherwise")) throw new ExprError("'otherwise' must follow 'when'", Peek.Pos);
                depth--; return v;
            }
            ExprNode Or()
            {
                var a = And();
                while (IsOp("||") || IsWord("or")) { int pos = Next().Pos; a = new BinaryNode { Op = "||", A = a, B = And(), Pos = pos }; }
                return a;
            }
            ExprNode And()
            {
                var a = Not();
                while (IsOp("&&") || IsWord("and")) { int pos = Next().Pos; a = new BinaryNode { Op = "&&", A = a, B = Not(), Pos = pos }; }
                return a;
            }
            ExprNode Not()
            {
                if (IsOp("!") || IsWord("not")) { int pos = Next().Pos; return new UnaryNode { Op = "!", A = Not(), Pos = pos }; }
                return Cmp();
            }
            static readonly string[] CmpOps = { "<", "<=", ">", ">=", "==", "!=" };
            ExprNode Cmp()
            {
                var a = Add();
                if (Peek.K == TokKind.Op && CmpOps.Contains(Peek.S))
                {
                    var op = Next(); var b = Add();
                    if (Peek.K == TokKind.Op && CmpOps.Contains(Peek.S)) throw new ExprError("Comparisons cannot be chained: write a > 1 && a < 5", Peek.Pos);
                    return new BinaryNode { Op = op.S, A = a, B = b, Pos = op.Pos };
                }
                if (IsOp("=")) throw new ExprError("Use == to compare", Peek.Pos);
                return a;
            }
            ExprNode Add()
            {
                var a = Mul();
                while (IsOp("+") || IsOp("-")) { var op = Next(); a = new BinaryNode { Op = op.S, A = a, B = Mul(), Pos = op.Pos }; }
                return a;
            }
            ExprNode Mul()
            {
                var a = Unary();
                while (IsOp("*") || IsOp("/") || IsOp("%")) { var op = Next(); a = new BinaryNode { Op = op.S, A = a, B = Unary(), Pos = op.Pos }; }
                return a;
            }
            ExprNode Unary()
            {
                if (IsOp("-") || IsOp("+")) { var op = Next(); var a = Unary(); return op.S == "-" ? (ExprNode)new UnaryNode { Op = "-", A = a, Pos = op.Pos } : a; }
                return Power();
            }
            ExprNode Power()
            {
                var a = Primary();
                if (IsOp("**")) { var op = Next(); return new BinaryNode { Op = "**", A = a, B = Unary(), Pos = op.Pos }; }
                return a;
            }
            ExprNode Primary()
            {
                var k = Peek;
                if (k.K == TokKind.Num) { Next(); return new NumNode { V = k.V, Pos = k.Pos }; }
                if (k.K == TokKind.LParen) { Next(); Enter(); var e = ParseExpr(); depth--; Expect(TokKind.RParen); return e; }
                if (k.K == TokKind.Id)
                {
                    if (k.S == "if" && t[p + 1].K == TokKind.LParen && !IsCallForm()) return IfBlock();
                    if (k.S == "when" || k.S == "otherwise" || k.S == "else" || k.S == "and" || k.S == "or") throw new ExprError($"Unexpected '{k.S}'", k.Pos);
                    Next();
                    if (Peek.K == TokKind.LParen)
                    {
                        Next(); var call = new CallNode { Name = k.S, Pos = k.Pos };
                        if (Peek.K != TokKind.RParen) { call.Args.Add(ParseExpr()); while (Peek.K == TokKind.Comma) { Next(); call.Args.Add(ParseExpr()); } }
                        Expect(TokKind.RParen); return call;
                    }
                    if (Peek.K == TokKind.LBrack) return Index(k);
                    if (k.S == "null") return new CondNode { Cond = new NumNode { V = 0 }, Then = new NumNode { V = 0 }, Pos = k.Pos };
                    return new IdentNode { Name = k.S, Pos = k.Pos };
                }
                if (k.K == TokKind.End) throw new ExprError("Expression ends too early", k.Pos);
                throw new ExprError($"Unexpected '{k}'", k.Pos);
            }
            /// <summary>if(c, a, b) function form (three comma-separated arguments before the closing bracket, no brace after it).</summary>
            bool IsCallForm()
            {
                int d = 0, commas = 0;
                for (int j = p + 1; j < t.Count; j++)
                {
                    var q = t[j];
                    if (q.K == TokKind.LParen || q.K == TokKind.LBrack || q.K == TokKind.LBrace) d++;
                    else if (q.K == TokKind.RParen || q.K == TokKind.RBrack || q.K == TokKind.RBrace) { d--; if (d == 0) return commas > 0 && (j + 1 >= t.Count || t[j + 1].K != TokKind.LBrace); }
                    else if (q.K == TokKind.Comma && d == 1) commas++;
                }
                return false;
            }
            ExprNode IfBlock()
            {
                int pos = Next().Pos; Expect(TokKind.LParen); var c = ParseExpr(); Expect(TokKind.RParen);
                Expect(TokKind.LBrace); var a = ParseExpr(); Expect(TokKind.RBrace);
                ExprNode b = null;
                if (IsWord("else"))
                {
                    Next();
                    if (IsWord("if")) b = IfBlock();
                    else { Expect(TokKind.LBrace); b = ParseExpr(); Expect(TokKind.RBrace); }
                }
                return new CondNode { Cond = c, Then = a, Else = b, Pos = pos };
            }
            ExprNode Index(Tok name)
            {
                Expect(TokKind.LBrack); string axis = null;
                if (Peek.K == TokKind.Id && t[p + 1].K == TokKind.Op && t[p + 1].S == "=") { axis = Next().S; Next(); }
                var at = Add(); var unit = new StringBuilder();
                while (Peek.K != TokKind.RBrack && Peek.K != TokKind.End) { var q = Next(); unit.Append(q.S); }
                Expect(TokKind.RBrack);
                return new IndexNode { Name = name.S, Axis = axis, At = at, Unit = unit.Length > 0 ? unit.ToString() : null, Pos = name.Pos };
            }
        }
    }
}
