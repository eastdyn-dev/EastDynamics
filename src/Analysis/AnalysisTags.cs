// EastDynamics - the tags an analysis result carries (in its notes, so they are saved with it in the results library):
// which analysis made it, on which engine, against which channel it is plotted, and the axle for suspension analyses.
using System;
using System.Linq;
using EastLap.Dynamics;

namespace EastLap.Analysis
{
    public static class AnalysisTags
    {
        const string KindKey = "analysis=", EngineKey = "engine=", XKey = "x=", AxleKey = "axle=", TitleKey = "title=";

        public static SimResult Tag(SimResult r, string kind, string engine, string xChannel, string axle = null, string title = null)
        {
            if (r == null) return null;
            r.Notes.RemoveAll(n => n.StartsWith(KindKey) || n.StartsWith(EngineKey) || n.StartsWith(XKey) || n.StartsWith(AxleKey) || n.StartsWith(TitleKey));
            r.Notes.Insert(0, KindKey + kind); r.Notes.Insert(1, EngineKey + engine); r.Notes.Insert(2, XKey + (xChannel ?? "time"));
            if (!string.IsNullOrEmpty(axle)) r.Notes.Insert(3, AxleKey + axle);
            if (!string.IsNullOrEmpty(title)) r.Notes.Add(TitleKey + title);
            return r;
        }
        static string Get(SimResult r, string key) => r?.Notes.FirstOrDefault(n => n.StartsWith(key))?.Substring(key.Length);
        /// <summary>The analysis key (for example susp.parallel or fv.step_steer); empty for runs made before 4.0 or imported.</summary>
        public static string Kind(SimResult r) => Get(r, KindKey) ?? "";
        public static string Engine(SimResult r) => Get(r, EngineKey) ?? "";
        public static string X(SimResult r) => Get(r, XKey) ?? (r?["time"] != null ? "time" : r?["distance"] != null ? "distance" : r?.Names.FirstOrDefault() ?? "");
        public static string Axle(SimResult r) => Get(r, AxleKey) ?? "";
        /// <summary>The analysis' display title (for example "Parallel wheel travel").</summary>
        public static string Title(SimResult r) => Get(r, TitleKey) ?? "";
        /// <summary>The notes a person would read (without the tags).</summary>
        public static string[] Text(SimResult r) => r?.Notes.Where(n => !(n.StartsWith(KindKey) || n.StartsWith(EngineKey) || n.StartsWith(XKey) || n.StartsWith(AxleKey) || n.StartsWith(TitleKey) || n.StartsWith("track="))).ToArray() ?? new string[0];
    }
}
