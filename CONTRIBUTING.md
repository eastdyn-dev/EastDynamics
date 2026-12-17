# Contributing to EastDynamics

Bug reports, feature requests, fixes and docs all go through GitHub issues and pull requests.

## Reporting a problem

Open an issue with what you did, what you expected and what happened, the version (Help > About) and, if you can, the message
log (View > Message log, right-click to copy). If it needs a car to show the problem, describe it or share a cut-down `.eastlap`
that you are happy to make public. Never attach car files, tyre fits or logs that belong to someone else.

## Making a change

1. Fork the repository and make a branch.
2. Build with `./build.sh` (Linux) or Visual Studio (Windows). See *Build from source* in the README.
3. Run `mono build/EastLapTests.exe public`, `mono build/EastLapTests.exe physics` and
   `mono build/EastLapTests.exe guard build/EastDynamics.exe`; add a public test for anything you can check without car data
   (`tests/PublicTests.cs`, or `tests/PhysicsValidation.cs` for the physics, see `docs/VALIDATION.md`).
4. Keep the style of the code around your change: the comments say why, units are in names or comments (mm, N, rad), and the UI
   wording is plain English.
5. Open a pull request saying what changed and how you checked it. CI builds and tests it.

## Data

Apart from the example car in `examples/` (QUT Motorsport's QEV7, shared by the team, with a made-up tyre), the repository holds
no car, tyre or competition data and must stay that way. Tire Test Consortium data and anything derived from
it may only be shared with TTC members. QUT Motorsport keeps its own data in a separate private repository, cloned as
`private/` (ignored by git here); other teams can do the same, and `./build.sh dev` builds the app with that folder's data.
Example data is welcome only if you made it yourself or it is clearly free to share,
labelled as an example.

## Licence

By contributing you agree that your contribution is released under the MIT licence of this project.
