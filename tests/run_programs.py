"""Builds each test program against the real PROS headers and runs it in the simulator, twice.

Usage: run_programs.py FIRE_SIM PROS_TEMPLATE WORK_DIR [NAME...]

Both runs must leave identical traces. Programs build one after another, because each build already uses every core, and
share one project folder so that the runtime is compiled once. They then run at the same time.
"""

import concurrent.futures
import json
import math
import os
import pathlib
import re
import shutil
import subprocess
import sys

TESTS = pathlib.Path(__file__).resolve().parent
PROGRAMS = TESTS / "programs"
DRIVE = TESTS / "robots" / "drive.txt"
FIRE_DOCS = TESTS / "robots" / "fire_docs" / "robot.toml"
TEMPLATE = TESTS / "robots" / "pros_template" / "robot.toml"
ROBOT_2022 = TESTS / "robots" / "7316X_2022"
SOURCE_2022 = TESTS.parent / ".cache" / "7316X_2022" / "7316X_2022-32d81f147f97ed134b21f50cdabba2f6f3418be3"


def events(trace):
    return [line.split(",", 2)[1:] for line in trace.splitlines() if line.startswith("event,")]


def positions(trace, ms):
    """Pose from the state row at one time."""
    for line in trace.splitlines():
        fields = line.split(",")
        if fields[0] == "state" and fields[1] == str(ms):
            return [float(value) for value in fields[2:5]]

    raise AssertionError(f"no state at {ms} ms")


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def check_startup(trace, result, output):
    expect("global object waits or delays" in output, "no warning about the delay in a constructor")


def check_competition(trace, result, output):
    callbacks = [text for _, text in events(trace) if text.endswith((" started", " returned"))]
    expect(callbacks == ["initialize started", "initialize returned", "competition_initialize started",
                         "competition_initialize returned", "autonomous started", "disabled started",
                         "opcontrol started"], f"callbacks ran as {callbacks}")

    times = {text: int(ms) for ms, text in events(trace)}
    expect(times["initialize returned"] >= 300, "the match started before initialize returned")
    length = times["disabled started"] - times["autonomous started"]
    expect(abs(length - 15000) <= 4, f"autonomous lasted {length} ms")


def check_callbacks(trace, result, output):
    expect("autonomous ran" in output, "the callback with C++ linkage did not run")


def check_macro(trace, result, output):
    poses = [[float(v) for v in line.split(",")[2:]] for line in trace.splitlines() if line.startswith("pose,")]
    expect(len(poses) == 2, "expected two reported poses")
    for got, want in zip(poses, ([0, 0.6096, 0], [1, 2, 0.5])):
        expect(all(abs(a - b) < 1e-9 for a, b in zip(got, want)), f"reported pose {got}, expected {want}")

    expect(any(line.startswith("plot,") and line.endswith(",error,1.5") for line in trace.splitlines()), "no plot row")


def check_stuck(trace, result, output):
    expect('task "spinner"' in output and "pros::delay()" in output, "the watchdog did not name the task")


def check_endless_init(trace, result, output):
    expect("initialize() didn't return" in output, "no message about initialize()")


def check_fire_docs_auton(trace, result, output):
    # Forward 1 s at half speed, right turn, forward again. The stand-in's numbers, so only the shape is checked
    start = next(int(ms) for ms, text in events(trace) if text == "autonomous started")
    x, y, yaw = positions(trace, (start + 1100) // 10 * 10)
    expect(x > 0.5 and abs(y) < 1e-9 and abs(yaw) < 1e-9, f"first move ended at {x}, {y}, {yaw}")
    expect(result["pose"]["yaw"] < -0.5, "positive turn voltage should turn right")
    expect(result["warnings"] == [], f"warnings: {result['warnings']}")


def check_fire_docs_drive(trace, result, output):
    x, y, yaw = positions(trace, 1500)
    expect(x > 0.5 and abs(yaw) < 1e-9, "the stick should drive straight")
    expect(result["pose"]["yaw"] < -0.5, "the right stick should turn right")


def check_odometry(trace, result, output):
    rows = [line.split(",") for line in trace.splitlines()]
    truth = {int(row[1]): [float(v) for v in row[2:5]] for row in rows if row[0] == "state"}
    reports = [(int(row[1]), [float(v) for v in row[2:5]]) for row in rows if row[0] == "pose"]

    def true_pose(ms):
        """The trace has true pose every 10 ms, and reports come in between."""
        before = ms // 10 * 10
        share = (ms - before) / 10

        return [a + share * (b - a) for a, b in zip(truth[before], truth.get(before + 10, truth[before]))]

    errors = [math.dist(pose[:2], true_pose(ms)[:2]) for ms, pose in reports]
    turn = math.remainder(reports[-1][1][2] - true_pose(reports[-1][0])[2], 2 * math.pi)

    # The robot has stopped by the end, so the last report isn't late
    share = errors[-1] / result["distance_driven"]
    print(f"      odometry: {errors[-1] * 1000:.2f} mm off after {result['distance_driven']:.2f} m ({share:.3%}), "
          f"{max(errors) * 1000:.1f} mm at worst on the way, heading {math.degrees(turn):.3f} deg")
    expect(result["distance_driven"] > 5, "the route is too short to judge")
    expect(share < 0.01, f"odometry is {share:.2%} of the distance off")
    expect(result["warnings"] == [], f"warnings: {result['warnings']}")


def check_7316x_2022(trace, result, output):
    """Its own odometry only shows on the LCD, in inches.

    The robot has one forward wheel and a gyro, so it can't see the sideways slip of omni wheels in a fast turn. Its
    code is judged against what a perfect wheel and gyro would make of the same motion.
    """
    truth, code, reports = {}, {}, []
    driving = None
    for line in trace.splitlines():
        kind, ms, rest = line.split(",", 2) if line[0] != "#" else ("", "", "")
        if kind == "state":
            truth[int(ms)] = [float(value) for value in rest.split(",")[:4]]
        elif kind == "event":
            driving = int(ms) if rest == "opcontrol started" else driving
            for line_number, letter in (1, "X"), (2, "Y"):
                if rest.startswith(f"lcd line {line_number}: {letter}: "):
                    code[letter] = float(rest.rsplit(" ", 1)[1]) * 0.0254
            if len(code) == 2:
                reports.append((int(ms), code["X"], code["Y"]))

    expect(driving is not None, "driver control never started")
    times = sorted(truth)
    seen = {times[0]: truth[times[0]][:2]}  # By the perfect wheel and gyro
    for before, now in zip(times, times[1:]):
        (_, _, yaw_0, v_0), (_, _, yaw_1, v_1) = truth[before], truth[now]
        step, yaw = (v_0 + v_1) / 2 * (now - before) / 1000, (yaw_0 + yaw_1) / 2
        x, y = seen[before]
        seen[now] = [x + step * math.cos(yaw), y + step * math.sin(yaw)]

    path = [truth[ms][:2] for ms in times if ms >= driving]
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    ms, x, y = reports[-1]
    last = ms // 10 * 10
    error = math.dist((x, y), seen[last])
    slip = math.dist(seen[last], truth[last][:2])
    total = math.dist((x, y), truth[last][:2])
    print(f"      7316X_2022: {total * 1000:.1f} mm from the true position after {length:.2f} m. Unseen sideways slip is "
          f"{slip * 1000:.1f} mm of it, the code's own error {error * 1000:.1f} mm ({error / length:.2%})")
    expect(length > 3, f"only drove {length:.2f} m")
    expect(error / length < 0.02, "its odometry lost the robot")
    expect("Quit PP" in output, "the path follower never finished")


def check_template(trace, result, output):
    expect(result["distance_driven"] > 1, "the template did not drive")
    expect(result["warnings"] == [], f"warnings: {result['warnings']}")


def check_template_wiring(trace, result, output):
    # The template's port signs don't match the fire_docs robot, so motors fight
    expect(any("push against each other" in warning for warning in result["warnings"]), "no warning about the signs")
    expect(any("cartridge" in warning for warning in result["warnings"]), "no warning about the cartridge")


def check_operator(trace, result, output):
    rows = [line.split(",") for line in trace.splitlines()]
    truth = {int(row[1]): [float(v) for v in row[2:5]] for row in rows if row[0] == "state"}
    def at_target(ms, target):
        x, y, yaw = truth[ms]
        expect(math.dist((x, y), target[:2]) < 1.5e-3, f"{math.dist((x, y), target[:2]) * 1000:.2f} mm off at {ms} ms")
        expect(abs(yaw - target[2]) < math.radians(0.1), f"{math.degrees(yaw - target[2]):.3f} deg off at {ms} ms")

    target = None
    done = []
    gave_up = []
    for ms, text in events(trace):
        if "gave up" in text:
            gave_up.append(text)
        elif text.startswith("push to "):
            x, y, yaw = map(float, re.findall(r"-?[\d.]+", text))
            target = (x, y, math.radians(yaw))
        elif text == "push done":
            done.append(int(ms) // 10 * 10 + 10)
            at_target(done[-1], target)

    # Let go and left alone, the robot stays there
    expect(len(done) == 3, f"{len(done)} pushes finished, expected 3")
    expect(len(gave_up) == 1, f"gave up {len(gave_up)} times, expected once at the end")
    x, y, yaw = truth[done[-1] + 300]
    expect(math.dist((x, y), (0, 0)) < 1.5e-3 and abs(yaw) < math.radians(0.1), "not back at the start")
    texts = [text for _, text in events(trace)]
    expect("screen line 3: Press confirm" in texts, "the screen text is missing")
    expect("controller line 0: Push it" in texts, "the controller text is missing")
    expect(result["warnings"] == [], f"warnings: {result['warnings']}")


def check_sysid(trace, result, output):
    # The prompt's words are fire_sysid's to change
    expect(any(text.startswith("screen line 0: ") for _, text in events(trace)), "no first prompt")
    expect(result["warnings"] == [], f"warnings: {result['warnings']}")


# Name: sources, arguments, expected exit code, extra check
CASES = {
    "tasks": (PROGRAMS / "tasks", ["--time", "60"], 0, None),
    "sync": (PROGRAMS / "sync", ["--time", "60"], 0, None),
    "startup": (PROGRAMS / "startup", [], 0, check_startup),
    "competition": (PROGRAMS / "competition", ["--mode", "match"], 0, check_competition),
    "callbacks": (PROGRAMS / "callbacks", ["--mode", "auton", "--time", "1"], 0, check_callbacks),
    "motors": (PROGRAMS / "motors", ["--time", "120"], 0, None),
    "operator": (PROGRAMS / "operator", ["--sim", str(TESTS / "robots" / "ideal_field.toml"), "--time", "60"], 0,
                 check_operator),
    "sysid": (PROGRAMS / "sysid", ["--time", "60"], 0, check_sysid),
    "macro": (PROGRAMS / "macro", [], 0, check_macro),
    "stuck": (PROGRAMS / "stuck", ["--watchdog", "1"], 3, check_stuck),
    "endless_init": (PROGRAMS / "endless_init", [], 4, check_endless_init),
    "fire_docs_auton": (TESTS / "robots" / "fire_docs" / "src", ["--mode", "auton"], 0, check_fire_docs_auton),
    "fire_docs_drive": (TESTS / "robots" / "fire_docs" / "src", ["--input", str(DRIVE), "--time", "5"], 0,
                        check_fire_docs_drive),
    "sensors": (PROGRAMS / "sensors", ["--robot", str(TESTS / "robots" / "sensors.toml"), "--time", "60"], 0, None),
    "distance": (PROGRAMS / "distance", ["--sim", str(TESTS / "robots" / "ideal_field.toml"), "--time", "60"], 0, None),
    "odometry": (TESTS / "robots" / "fire_docs_odometry" / "src",
                 ["--robot", str(TESTS / "robots" / "fire_docs_odometry" / "robot.toml"), "--mode", "auton"], 0,
                 check_odometry),
    "7316X_2022": (ROBOT_2022, ["--robot", str(ROBOT_2022 / "robot.toml"), "--sim", str(ROBOT_2022 / "sim.toml"),
                                "--input", str(ROBOT_2022 / "drive.txt"), "--mode", "match"], 0, check_7316x_2022),
    "template": (None, ["--robot", str(TEMPLATE), "--input", str(DRIVE), "--time", "5"], 0, check_template),
    "template_wiring": (None, ["--input", str(DRIVE), "--time", "5"], 0, check_template_wiring),
}

# Stops at a moment of real time, so its trace can't repeat
NOT_REPEATABLE = {"stuck"}


def build(fire_sim, project):
    """Returns the program's path, or None after printing why it didn't build."""
    result = subprocess.run([fire_sim, "build", "--project", str(project)], capture_output=True, text=True)
    if result.returncode != 0:
        print(result.stdout + result.stderr)
        return None

    return pathlib.Path(result.stdout.strip().splitlines()[-1])


def build_2022(fire_sim, work, template):
    """Ports the pinned source to PROS 4 in a folder of its own and builds it."""
    if not SOURCE_2022.exists():
        print("The 2022 robot is missing. Run: python3 tools/fetch.py 7316X_2022 .cache/7316X_2022")
        return None

    project = work / "7316X_2022"
    shutil.rmtree(project, ignore_errors=True)
    shutil.copytree(template, project)
    shutil.rmtree(project / "src")
    shutil.copytree(SOURCE_2022 / "src", project / "src")
    for header in (SOURCE_2022 / "include").iterdir():
        if header.is_file() and header.name != "api.h":
            shutil.copy(header, project / "include")

    # Git looks for a repository around the folder, and would then take the patch's paths from its root
    environment = os.environ | {"GIT_CEILING_DIRECTORIES": str(work)}
    patched = subprocess.run(["git", "-c", "core.autocrlf=false", "apply", str(ROBOT_2022 / "pros4.patch")],
                             cwd=project, env=environment, capture_output=True, text=True)
    if patched.returncode != 0:
        print(patched.stdout + patched.stderr)
        return None

    return build(fire_sim, project)


def build_sysid(fire_sim, work, template):
    """A project with the fire_sysid template applied. Its ARM library is a stand-in, since fire_sim builds its own."""
    project = work / "sysid"
    shutil.rmtree(project, ignore_errors=True)
    shutil.copytree(template, project)
    shutil.rmtree(project / "src")
    shutil.copytree(PROGRAMS / "sysid", project / "src")
    shutil.copy(PROGRAMS / "check.hpp", project / "src")
    (project / "firmware").mkdir(exist_ok=True)
    (project / "firmware" / "fire_sysid.a").write_bytes(b"!<arch>\n")
    (project / "include" / "fire").mkdir(exist_ok=True)
    shutil.copy(TESTS.parent / "sysid" / "include" / "fire_sysid.hpp", project / "include")
    header = project / "include" / "fire" / "robot_config.hpp"
    shutil.copy(TESTS.parent / "model" / "include" / "fire" / "robot_config.hpp", header)

    made = subprocess.run([fire_sim, "robot-header", "--project", str(project), "--robot", str(FIRE_DOCS)],
                          capture_output=True, text=True)
    if made.returncode != 0:
        print(made.stdout + made.stderr)
        return None

    # A template from another fire_sysid is refused before anything compiles
    original = header.read_bytes()
    header.write_bytes(original + b"// another version\n")
    refused = subprocess.run([fire_sim, "build", "--project", str(project)], capture_output=True, text=True)
    header.write_bytes(original)
    if refused.returncode == 0 or "doesn't match this fire_sim's fire_sysid" not in refused.stdout + refused.stderr:
        print("a changed fire_sysid header was not refused:\n" + refused.stdout + refused.stderr)
        return None

    return build(fire_sim, project)


def build_in_shared_project(fire_sim, work, sources):
    """Builds one program in the shared project and copies it out of the way."""
    project = work / "project"
    name = "_".join(sources.relative_to(TESTS).parts)
    program = work / f"{name}.exe"

    shutil.rmtree(project / "src", ignore_errors=True)
    shutil.copytree(sources, project / "src")
    if sources.is_relative_to(PROGRAMS):
        shutil.copy(PROGRAMS / "check.hpp", project / "src")

    # Fresh times, so a file copied over another of the same name counts as changed
    for path in (project / "src").rglob("*"):
        path.touch()

    built = build(fire_sim, project)
    if built:
        shutil.copy(built, program)

    return built and program


def run(program, arguments, out):
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    if "--robot" not in arguments:
        arguments = ["--robot", str(FIRE_DOCS), *arguments]
    if "--sim" not in arguments:
        arguments = ["--sim", str(TESTS / "robots" / "plane.toml"), *arguments]
    result = subprocess.run([str(program), "--out", str(out), "--sd", str(out / "sdcard"), *arguments],
                            capture_output=True, text=True, timeout=120)

    trace = out / "trace.csv"  # Missing if the program crashed on startup

    return result.returncode, result.stdout + result.stderr, trace.read_bytes() if trace.exists() else b""


def main():
    fire_sim, template, work = sys.argv[1], pathlib.Path(sys.argv[2]).resolve(), pathlib.Path(sys.argv[3]).resolve()
    names = sys.argv[4:] or list(CASES)

    project = work / "project"
    project.mkdir(parents=True, exist_ok=True)
    if not (project / "include").exists():
        shutil.copytree(template / "include", project / "include")
        shutil.copy(template / "Makefile", project)

    programs = {}
    for name in names:
        sources = CASES[name][0]
        if sources not in programs:
            if sources is None:
                # The unmodified template, in a folder of its own
                untouched = work / "template"
                if not untouched.exists():
                    shutil.copytree(template, untouched)
                programs[sources] = build(fire_sim, untouched)
            elif sources == ROBOT_2022:
                programs[sources] = build_2022(fire_sim, work, template)
            elif sources == PROGRAMS / "sysid":
                programs[sources] = build_sysid(fire_sim, work, template)
            else:
                programs[sources] = build_in_shared_project(fire_sim, work, sources)

    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        runs = {name: [pool.submit(run, programs[CASES[name][0]], CASES[name][1], work / "out" / f"{name}_{i}")
                       for i in (1, 2)] for name in names if programs[CASES[name][0]]}

    failed = 0
    for name in names:
        _, _, exit_code, check = CASES[name]
        if name not in runs:
            failed += 1
            print(f"FAIL  {name}: did not build")
            continue

        (code, output, trace), (_, _, again) = [future.result() for future in runs[name]]

        try:
            expect(code == exit_code, f"exit code {code}, expected {exit_code}")
            expect(name in NOT_REPEATABLE or trace == again, "two runs left different traces")
            if check:
                result = json.loads((work / "out" / f"{name}_1" / "result.json").read_text())
                check(trace.decode(), result, output)
            print(f"pass  {name}")
        except AssertionError as error:
            failed += 1
            print(f"FAIL  {name}: {error}\n{output}")

    print(f"{failed} of {len(names)} failed")
    raise SystemExit(1 if failed else 0)


if __name__ == "__main__":
    main()
