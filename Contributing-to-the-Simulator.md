# Contributing to the Simulator

The ACSL Chrono Simulator welcomes new controllers, vehicle models, trajectories, tooling, and documentation. A contribution should let reviewers find the change, reproduce the relevant check, and decide whether the result supports the claim.

## Contribute a controller or UAV

We welcome contributions that expand which control systems researchers can use on each airframe. The table of [outer and inner loops by UAV](UAV-Control-System-Architecture#outer-and-inner-loops-by-uav) shows the currently implemented combinations.

| Contribution | What to include |
|---|---|
| Port an existing controller to another UAV | Name the source and target platforms. Identify what carries over and what changes, such as inertia, coordinate frames, rotor allocation, and actuator limits. Include the target gains and a mission that exercises the port. [Controller integration guide](How-to-Add-a-Controller) |
| Transfer a native controller to ACSL Flight Stack | Prepare the [donor handoff](How-to-Add-a-Controller#prepare-a-controller-for-flight-stack-transfer), then follow [Porting a controller from the Chrono simulator](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Porting-a-Controller-from-the-Chrono-Simulator). Keep the donor and target revisions, adapters and evidence distinct. |
| Add a new control system | Describe the outer and inner laws, or the joint control problem if one controller handles both. Identify the supported airframe, the signals the controller consumes, and the commands it sends to the plant. Include a runnable example. [Controller integration guide](How-to-Add-a-Controller) |
| Add a new UAV platform | Describe the vehicle dynamics, actuator geometry and commands, and the controller used for its first mission. Include the model assets and configuration needed to reproduce that flight in the simulator. [UAV integration guide](How-to-Set-Up-A-New-UAV) |

To propose an idea, open a [project issue](https://github.com/andrealaffly/acsl-chrono-simulator/issues). For a working implementation, open a [pull request](https://github.com/andrealaffly/acsl-chrono-simulator/pulls) with the mission, the evidence described below, and the proposed row for the table.

## Choose where to submit

| What you are submitting | Where to submit it |
|---|---|
| Changes to simulator code, configuration, assets, scripts, or files in the source repository | Fork the source repository, make a branch from upstream `main`, and open a pull request to upstream `main`. Include the summary and evidence described below. [Project pull requests][prs] · [Opening a pull request from a fork][github-fork] |
| A wiki-only correction or addition | Open a project issue titled **Wiki** followed by the page or topic. Link the page and heading, explain what needs to change, and supply the proposed Markdown or a patch. For a patch, give the base commit of the separate wiki checkout. [Project issues][issues] · [Cloning a GitHub wiki][github-wiki] |
| A source change with accompanying wiki updates | Submit the source change as a pull request. Include the proposed wiki Markdown or a separate wiki patch in the PR description so reviewers can consider both together. |
| A bug report, feature proposal, or feedback without a patch | Open a project issue or add the information to the existing issue for that topic. Give the simulator revision, the affected workflow, the expected and observed behavior, and the smallest example that demonstrates it. [Project issues][issues] |

The wiki Git repository is `https://github.com/andrealaffly/acsl-chrono-simulator.wiki.git`. A patch against that checkout gives maintainers the proposed wiki edit independently of the source changes.

## Structure your edits

1. **Give each submission one purpose.** Use a title that names the affected component and the action, such as **Fix QUADM NMPC thrust units in the comparison guide**. Split the work into commits that reviewers can follow. Keep unrelated reformatting, renames, generated build output, and routine flight logs out of the change.
2. **Include the pieces needed to use the change.** For a new controller or UAV, update the applicable implementation, registry, CMake entries, selection keys, gains or model assets, and usage instructions together. If a trajectory or log format changes, update the producer, affected readers, and examples that use it. Explain what happens to existing missions, gain files, and analysis scripts when you change a key or format. [Simulator extension points](Simulator-Architecture-and-Execution-Flow#where-to-make-a-change).
3. **Identify the assumptions at the point of use.** For controller, model, or trajectory edits, name the affected platform, controller, and mode. At a changed interface, document the units, frame, physical reference point, sample time, or motor indexing that the next component relies on. Attribute imported models, calibration data, and published equations. [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing).
4. **Place wiki edits in the relevant workflow.** Put executable steps in the tutorial that uses them and shared definitions in the reference page. State which values belong to the example and how a reader finds the corresponding settings for another platform or controller. If you add a page, include the links through which readers will reach it.

Use these headings in a PR or a wiki edit proposal.

```markdown
## Purpose and scope
Describe the behavior or documentation being changed and who uses it.
Name the affected platform, controller, and mode where applicable.

## Edits
List the relevant paths or wiki sections and what changed in each.
Explain any effect on existing configurations or log readers.

## Reproduce and verify
Identify the base revision or wiki page version and the candidate
commit, patch, or proposed Markdown. For a runnable workflow, give the
environment, exact command or GUI steps, and input files.

## Evidence
Summarize the before and after result or the acceptance check.
Link the data, log excerpt, analysis, or rendered documentation.

| Check or metric | Conditions, units, and window | Baseline | Candidate |
|---|---|---|---|
| [Check] | [Setup and scoring interval, if applicable] | [Result] | [Result] |

## Coverage
List the cases tested and any relevant cases still untested.
```

## Structure your comments

Use one topic per review comment. Put it on the changed line in a pull request, or give the file and line, wiki heading, or evidence filename when commenting elsewhere. Start with **Change requested**, **Suggestion**, or **Question**. State what you observed, why it matters, and the change or check you want. Link the relevant source, run, or plot. When addressing a comment, reply with the change and the commit or evidence that verifies it.

> **Change requested** · Results, “Build the same tracking error.” The QUADM geometric MRAC `Error in x [m]` field measures error to its internal model. QUADM NMPC uses that field for error to the user trajectory. Please compute `Position` minus `User Position` for both runs and report the common scoring interval. [Tracking error definitions](Reading-and-Preserving-Simulation-Results#build-the-same-tracking-error).

In source comments, explain why a convention, parameter, or check is needed at that point. For example, at the state interface, say that position is measured at the chassis auxiliary reference point and linear velocity at the center of mass, both in NED. Update affected comments when the interface changes. [Position and velocity conventions](Coordinate-Frames-Units-and-Timing#position-and-velocity-refer-to-physical-points).

## Submit evidence of improvement

State the claim and how you checked it. A bug fix should reproduce the failure on the base revision and show the same check passing with the fix. A new capability should show its intended use and check an existing workflow it affects. For a performance claim, report the baseline and candidate values, the units, and the conditions under which you measured them. A documentation change can use a source check or a walkthrough of the revised instructions.

For simulation comparisons, identify the baseline and candidate revisions or gain files. Keep the mission, reference, initial condition, payload, disturbances, time step, and scoring window matched where they are outside the scope of the change. Record the differences being tested. Check that both runs cover the intended interval, and distinguish user-trajectory error from internal MRAC reference-model error. For repeated trials, give the run count and preserve any randomly sampled starting positions used for pairing. [Design a comparison](Configuring-Missions-and-Running-Batches#design-a-comparison) · [Run coverage checks](Reading-and-Preserving-Simulation-Results#check-that-the-run-covers-the-intended-interval).

| Type of change | Evidence to include |
|---|---|
| Controller or gains | Show paired runs using the same user reference. For a position-tracking claim, give RMS and sampled peak error in metres over a declared interval. Report any actuator tradeoff with the command or limited-thrust quantity and units. For gains selected by tuning, identify the original and candidate files and report results on any separate validation trajectory you ran. |
| Vehicle physics, frames, or actuation | Compare an expected value or direction with the logged result, such as the force and moment from a particular motor in the declared frame. Identify the source of any changed mass, inertia, geometry, or actuator calibration. |
| Trajectory or trajectory module | Supply the effective trajectory file and the generation script if it changed. Identify the consuming controller and reference channels. Show values at the affected waypoint or phase boundary and give the expected end time when relevant. |
| Batch wrapper, logging, or genetic-algorithm tooling | Include the command or GUI workflow and affected output. For wrapper changes, show the child exit statuses and their flight directories. For log changes, show the affected header, sample rows, and reader output. For GA changes, identify the relevant session settings, objective definitions, candidate IDs, gain files, and flights. Record the seed when the claim depends on the search. |
| SIL or HIL | Give the simulator and external flight-stack revisions and the mode tested. Show the relevant handshake, step counts, or finish status with the corresponding console or log excerpts. Report wall-clock timing and test conditions if claiming a latency improvement. |
| Build, GUI, or documentation | Identify the environment, command or task, and observed outcome. For a visual change, include a screenshot of the affected view. For a factual wiki correction, link the source that establishes the corrected value or behavior. |

Put the main result in the PR or issue so reviewers can read it without downloading anything. Attach the evidence to that same discussion, or link to a download the reviewers can access. A small ZIP works for related files. Label the baseline and candidate artifacts. Include the commands, effective YAML, gain and trajectory inputs, and the logs or excerpts and analysis that support the claim. For inputs already tracked in Git, a link pinned to the exact revision can identify the file used. For runtime performance measurements, give the host, relevant dependency versions, build and execution settings, and the number of measurements. [Run archive checklist](Reading-and-Preserving-Simulation-Results#preserve-a-run-that-someone-else-can-repeat) · [Attaching files on GitHub][github-attachments].

## Technical details

[Repository folder map](Repository-Folder-Map) · [C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[prs]: https://github.com/andrealaffly/acsl-chrono-simulator/pulls
[issues]: https://github.com/andrealaffly/acsl-chrono-simulator/issues
[github-fork]: https://docs.github.com/en/pull-requests/how-tos/create-pull-requests/creating-a-pull-request-from-a-fork
[github-wiki]: https://docs.github.com/en/communities/documenting-your-project-with-wikis/adding-or-editing-wiki-pages#adding-or-editing-wiki-pages-locally
[github-attachments]: https://docs.github.com/en/get-started/writing-on-github/working-with-advanced-formatting/attaching-files
