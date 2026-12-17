// EastDynamics - the edition. The public build has nothing extra. A team (dev) build is compiled with -define:TEAM from a
// private folder that is not in this repository (./build.sh dev); at start-up it fills these in with its own car, tracks and data.
using System;
using System.Collections.Generic;

namespace EastLap.Model
{
    public static class Edition
    {
        /// <summary>True in a team (dev) build.</summary>
        public static bool Dev;
        /// <summary>Shown after the version number, e.g. " (dev)".</summary>
        public static string Label = "";
        /// <summary>The project a team build starts with, and that File > New project makes; null in the public build.</summary>
        public static Func<Project> TeamProject;
        /// <summary>Name of the team project for the File menu (e.g. "QEV7").</summary>
        public static string TeamProjectName = "";
        /// <summary>Extra tracks for the Track page's New track menu: (menu name, track CSV).</summary>
        public static readonly List<(string name, string csv)> Tracks = new List<(string, string)>();

        /// <summary>The project to start with: the team project in a team build, otherwise an empty one.</summary>
        public static Project StartProject() => TeamProject?.Invoke() ?? Examples.BlankProject();
    }
}
