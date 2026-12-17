// EastDynamics tests. The public tests and the physics validation (on a made-up car, docs/VALIDATION.md) need no car data and
// run in CI; the full validation suite (vehicle models against DaveLap3D, the engines against each other, laps) was written
// against private team data and is compiled in only when the private/tests folder is present (see private/README in a team
// checkout).
using System;

static class TestMain
{
    static int Main(string[] args)
    {
        if (args.Length == 0)
        {
            Console.WriteLine("usage: EastLapTests public                 the public tests (no car data needed)");
            Console.WriteLine("       EastLapTests physics [energy|skidpad|lap|engines]  the physics validation on a made-up car (no car data needed)");
            Console.WriteLine("       EastLapTests tyrefit                the tyre fitter on a made-up tyre (no tyre data needed)");
            Console.WriteLine("       EastLapTests tyrefit-data <dir>     writes the made-up tyre's synthetic test runs (to try the fitter)");
            Console.WriteLine("       EastLapTests guard <EastDynamics.exe> checks the app carries no car or tyre data");
            Console.WriteLine("       EastLapTests examples <dir>           writes the installer's example tracks");
            Console.WriteLine("       EastLapTests <suite> ...              the validation suite (needs private/tests)");
            return 2;
        }
        switch (args[0])
        {
            case "public": return PublicTests.Run(args);
            case "physics": return PhysicsValidation.Run(args);
            case "tyrefit": return TyreFitTests.Run(args);
            case "tyrefit-data": return TyreFitTests.WriteData(args);
            case "guard": return PublicTests.Guard(args);
            case "examples": return PublicTests.Examples(args);
        }
        var suite = Type.GetType("PrivateTestMain");
        if (suite == null)
        {
            Console.Error.WriteLine($"'{args[0]}' is part of the validation suite, which needs the private team data (private/tests) and is not in this build. The public tests: public, physics, tyrefit, guard, examples.");
            return 2;
        }
        return (int)suite.GetMethod("Run").Invoke(null, new object[] { args });
    }
}
