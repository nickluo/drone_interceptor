"""Static consistency checks for the interceptor node's parameters (no ROS needed).

Two traps cost whole batches of AirSim flights on 2026-11-20/25:

1. `declare_parameter<T>("name", default)` defaults OVERRIDE the `leso::LesoParams`
   struct defaults whenever the profile omits a key: the SFT trigger/brake ran at the
   declared 0.8 / 6.0 instead of the tuned 0.55 / 4.0 in every flight.
2. A key written into a yaml that the node never declares is dropped silently.

  cd test && python3 -m unittest leso_params_consistency_test
"""

import ast
import math
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import textwrap
import unittest
from collections import Counter

import yaml

ROOT = Path(__file__).resolve().parents[1]
NODE_CPP = ROOT / "src" / "interceptor_node_relative_imm_ukf.cpp"
LESO_H = ROOT / "src" / "leso_guidance.h"
YAML = ROOT / "config" / "relative_imm_ukf_params.yaml"
# The AirSim mission script, a sibling of this workspace: the profile its batches fly.
# (One level above the workspace this package is checked out under.)
MISSION_SCRIPT = ((ROOT.parents[2] if len(ROOT.parents) > 2 else ROOT) / "betaflight" / "src"
                  / "test" / "sitl" / "airsim_intercept_mission.py")
LAUNCH = ROOT / "launch" / "launch_relative_imm_ukf.py"
HARNESS_PROFILE = ROOT / "config" / "harness_params.yaml"
HARNESS_RUNNER = ROOT / "prototype" / "run_scenario.sh"
HARNESS_SIM = ROOT / "prototype" / "ros2_sim_node.py"
FAKE_BBOX_PUBLISHER = ROOT / "test" / "fake_bbox_publisher.py"
# Profile entries the check below does not require the node to declare: the ROS harness reads
# drag_coeff; bbox_pos_std_dev is a retained entry.
NOT_NODE_PARAMETERS = {"physics.drag_coeff", "perception.bbox_pos_std_dev"}

# type may nest angle brackets (std::vector<double>)
DECLARE = re.compile(r'declare_parameter<((?:[^<>]|<[^<>]*>)*)>\s*\(\s*"([^"]+)"\s*,\s*(.*?)\)\s*;')
# struct member with a numeric / boolean default: "double name = value;" / "bool name = value;"
MEMBER = re.compile(r'^\s*(?:double|bool|int)\s+(\w+)\s*=\s*([^;]+);', re.M)


def as_number(text):
    text = text.strip().rstrip('f')
    if text in ("true", "false"):
        return float(text == "true")
    try:
        return float(text)
    except ValueError:
        return None


def declared():
    out = {}
    for m in DECLARE.finditer(NODE_CPP.read_text()):
        out[m.group(2)] = (m.group(1), m.group(3).strip())
    return out


def struct_defaults():
    text = LESO_H.read_text()
    body = text[text.index("struct LesoParams {"):]
    body = body[:body.index("\n};")]
    return {m.group(1): m.group(2).strip() for m in MEMBER.finditer(body)}


def strip_comments(text):
    """The code without // and /* */ comments (string literals are left alone: none of the
    patterns the tests look for is quoted in them except where a test says so)."""
    return re.sub(r"/\*.*?\*/", "", re.sub(r"//[^\n]*", "", text), flags=re.S)


def flatten(node, prefix=""):
    for key, value in node.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            yield from flatten(value, name + ".")
        else:
            yield name


def leaves(node, prefix=""):
    """{(dotted key: value)} of a nested parameter mapping (flatten() yields the names only)."""
    for key, value in node.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            yield from leaves(value, name + ".")
        else:
            yield name, value


def _walk(node):
    """Depth first, in source order."""
    yield node
    for child in ast.iter_child_nodes(node):
        yield from _walk(child)


def _params_path(node, aliases):
    """`params["a"]["b"]`, `params.setdefault("a", {})["b"]` or - through an alias such as
    `controller = params["controller"]` - `controller["b"]` -> ("a", "b"); None for any other
    assignment target or receiver."""
    keys = []
    while isinstance(node, ast.Subscript):
        if not (isinstance(node.slice, ast.Constant) and isinstance(node.slice.value, str)):
            return None
        keys.append(node.slice.value)
        node = node.value
    created = None
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and node.func.attr == "setdefault" and node.args
            and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str)):
        created, node = node.args[0].value, node.func.value
    if isinstance(node, ast.Name) and node.id == "params":
        prefix = ()
    elif isinstance(node, ast.Name) and node.id in aliases:
        prefix = aliases[node.id]
    else:
        return None
    return prefix + ((created,) if created else ()) + tuple(reversed(keys))


def _constant(node, env):
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, (ast.List, ast.Tuple)):
        return [_constant(item, env) for item in node.elts]
    if isinstance(node, ast.Name):
        return env[node.id]
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Sub):
        return _constant(node.left, env) - _constant(node.right, env)
    raise ValueError("decided at run time")


UNKNOWN = "<unknown>"   # a write whose keys cannot be read from the source


def mission_writes(source):
    """Every parameter write of airsim_intercept_mission.py's apply_interceptor_profile, read from
    its source (the module needs the simulator to import): [(line, dotted key, value)] in source
    order, the value None when it is decided at run time (the CLI), and the key UNKNOWN for a write
    form whose keys the source does not spell out. Seen: `params["a"]["b"] = ...` through any alias of a branch
    (`controller = params["controller"]`), `params.setdefault("a", {})["b"] = ...`,
    `params["a"].update({...})` / `.update(name)` / `.update(k=v)`, `branch.pop("k")`,
    `put(section, key, value)` (its writer of the simulator's values since 2026-12-14),
    augmented assignment and a rebinding of `params` or of an alias. A constant value is
    evaluated (literals, lists, module constants such as SIM_TARGET_WIDTH_M). What the guard
    needs is the SET of keys: a tuning value can slip past a constants-only reader through any
    of the run-time forms (2026-12-14 review)."""
    tree = ast.parse(source)
    constants, aliases = {}, {}
    for statement in tree.body:
        if isinstance(statement, ast.Assign) and len(statement.targets) == 1 \
                and isinstance(statement.targets[0], ast.Name):
            try:
                constants[statement.targets[0].id] = _constant(statement.value, constants)
            except (AttributeError, KeyError, ValueError):
                pass
    function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                    and node.name == "apply_interceptor_profile")
    writes = []

    def value_of(node):
        try:
            return _constant(node, constants)
        except (AttributeError, KeyError, ValueError):
            return None          # decided at run time

    def dict_keys(lineno, prefix, dictionary):
        if isinstance(dictionary, ast.Dict):
            for key, value in zip(dictionary.keys, dictionary.values):
                if isinstance(key, ast.Constant) and isinstance(key.value, str):
                    writes.append((lineno, prefix + key.value, value_of(value)))
                else:
                    writes.append((lineno, UNKNOWN, None))
        else:
            writes.append((lineno, UNKNOWN, None))     # update(name), update(**something)

    for node in _walk(function):
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            if isinstance(node.targets[0], ast.Name):
                path = _params_path(node.value, aliases)
                if path is not None:
                    aliases[node.targets[0].id] = path
                elif node.targets[0].id == "params" or node.targets[0].id in aliases:
                    writes.append((node.lineno, UNKNOWN, None))   # params = {**params, ...}
                continue
            path = _params_path(node.targets[0], aliases)
            if path is not None:
                writes.append((node.lineno, ".".join(path), value_of(node.value)))
        elif isinstance(node, ast.AugAssign):
            path = _params_path(node.target, aliases)
            if path is not None:
                writes.append((node.lineno, ".".join(path), None))
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) \
                and node.func.attr in ("update", "pop") and (node.args or node.keywords):
            path = _params_path(node.func.value, aliases)
            if path is None:
                continue                 # something that is not the parameter tree
            prefix = ".".join(path + ("",))
            if node.func.attr == "update":
                for arg in node.args:
                    dict_keys(node.lineno, prefix, arg)
                if node.keywords:
                    writes.append((node.lineno, UNKNOWN, None))     # update(k=v): keys not in a dict literal
            elif node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str):
                writes.append((node.lineno, prefix + node.args[0].value, None))
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "put" \
                and len(node.args) == 3:
            if all(isinstance(arg, ast.Constant) and isinstance(arg.value, str) for arg in node.args[:2]):
                writes.append((node.lineno, f"{node.args[0].value}.{node.args[1].value}",
                               value_of(node.args[2])))
            else:
                writes.append((node.lineno, UNKNOWN, None))
    return sorted(writes, key=lambda write: write[0])


def mission_profile(source):
    """{dotted key: value} of mission_writes(): every key ever written, the last value winning."""
    profile = {}
    for _, name, value in mission_writes(source):
        profile[name] = value
    return profile


def harness_runner_tokens(scenario, caller=()):
    """The launch arguments prototype/run_scenario.sh builds for one invocation, from its real
    argument-building lines (everything up to the line that finalises LPARAMS; the `source` lines
    dropped, nothing launched)."""
    lines = HARNESS_RUNNER.read_text().splitlines()
    end = next(index for index, line in enumerate(lines) if line.startswith('LPARAMS="$REST parameters:='))
    with tempfile.TemporaryDirectory(prefix="harness_runner_") as directory:
        path = Path(directory) / "run_scenario.sh"
        path.write_text("\n".join(line for line in lines[:end + 1] if not line.startswith("source "))
                        + '\nprintf "%s\\n" "$LPARAMS"\n')
        return subprocess.run(["bash", str(path), scenario, *caller], capture_output=True, text=True,
                              check=True, timeout=30).stdout.split()


class LesoParamsConsistencyTest(unittest.TestCase):
    def test_declared_defaults_equal_struct_defaults(self):
        """Every LesoParams member that is also a declared parameter must share the default:
        a profile that omits the key then gets the struct value either way."""
        decl, defaults = declared(), struct_defaults()
        checked = 0
        for member, value in defaults.items():
            name = f"leso.{member}"
            if name not in decl:
                continue
            want, got = as_number(value), as_number(decl[name][1])
            if want is None or got is None:
                continue
            self.assertAlmostEqual(got, want, places=9,
                                   msg=f"{name}: declared default {got:g} != LesoParams default {want:g}")
            checked += 1
        self.assertGreater(checked, 15, "the parser found too few LesoParams parameters")

    def test_profile_keys_are_declared(self):
        decl = declared()
        doc = yaml.safe_load(YAML.read_text())
        params = doc["interceptor_node_relative_imm_ukf"]["ros__parameters"]
        # Documented consumers outside the node: the ROS2 sim harness reads drag_coeff;
        # bbox_pos_std_dev is a retained entry.
        harness_only = {"physics.drag_coeff", "perception.bbox_pos_std_dev"}
        unknown = sorted(k for k in flatten(params) if k not in decl and k not in harness_only)
        self.assertEqual(unknown, [], f"yaml keys the node never declares (silently ignored): {unknown}")

    def test_every_declared_parameter_is_read(self):
        """A parameter the node declares but never reads back silently runs at its member default:
        leso.el_term_max was declared and ignored until 2026-11-30 (found by an independent audit)."""
        read = set(re.findall(r'get_parameter(?:_or)?\(\s*"([^"]+)"', NODE_CPP.read_text()))
        unread = sorted(name for name in declared() if name not in read)
        self.assertEqual(unread, [], f"declared but never read back: {unread}")

    def test_ground_launch_settings(self):
        """The ground-launch lateral settings (2026-12-04): two observer floors that the stack
        applies only when it is reset for a mission that began with a ground launch, and the
        legacy quarantine law the controller gates the same way. The gate reaches the stack
        through LesoStack::reset's second argument - the landed-state verdict, taken before the
        reset in the node's mission-launch callback - so nothing reset later can drop it."""
        decl = declared()
        node = NODE_CPP.read_text()
        stack = LESO_H.read_text()
        for member in ("ground_launch_att_floor_az", "ground_launch_atten_floor_az"):
            name = f"leso.{member}"
            self.assertIn(name, decl, f"{name} is no longer declared")
            default = as_number(decl[name][1])
            self.assertIsNotNone(default, f"{name}: the declared default must be a number")
            self.assertTrue(0.0 <= default <= 1.0, f"{name}: an attenuation must be in [0, 1]")
            self.assertIn(f'this->get_parameter("{name}")', node)
        self.assertIn("controller.ground_launch_pn", decl)
        self.assertIn("controller_->set_ground_launch_pn(", node)
        self.assertIn("leso.ground_launch_att_floor_az and leso.ground_launch_atten_floor_az must be finite and in [0, 1]",
                      node, "the floors must be validated before they reach the stack")
        # azimuth channel only, and only for a ground launch: both floors sit behind the flag the reset took
        self.assertRegex(stack, r'const double floor_far = ground_launch_ \? floorClamp\(p_\.ground_launch_att_floor_az, 0\.15\) : 0\.15;')
        self.assertRegex(stack, r'const double floor_close = ground_launch_ \? floorClamp\(p_\.ground_launch_atten_floor_az, 0\.4\) : 0\.4;')
        self.assertEqual(len(re.findall(r"p_\.ground_launch_(?:att|atten)_floor_az", stack)), 2,
                         "the floors must be read in exactly those two gated lines")
        self.assertEqual(stack.count("const double att_el = att_stale * att_far;"), 1,
                         "the elevation channel must not see the ground-launch floors")
        self.assertIn("ground_launch_ = ground_launch;", stack)
        # the gate: one reset call, carrying the verdict; the boost is armed on the same verdict
        self.assertEqual(re.findall(r'leso_\.reset\([^;]*\);', node),
                         ["leso_.reset(this->get_clock()->now().seconds(), from_rest);"])
        self.assertRegex(node, r'if \(ground_launch\) \{\s*controller_->begin_ground_launch\(\);')
        self.assertLess(node.index("ground_launch = landed == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND"),
                        node.index("leso_.reset("), "the landed-state verdict must be taken before the observer reset")
        self.assertLess(node.index("leso_.reset("), node.index("controller_->begin_ground_launch();"),
                        "the controller's gate must be latched after the observer's reset (reset_dynamic_state above clears it)")

    def test_standing_start(self):
        """controller.standing_start (2026-12-07): a mission triggered in the air from rest (an RC
        takeoff and hover handover) gets the from-rest lateral settings - the observer's two floors
        through the same reset argument, the controller's quarantine law through
        begin_standing_start - and never the boost. Declared, not measured: the node has no
        velocity before the trigger. A ground launch takes precedence over it."""
        decl = declared()
        node = NODE_CPP.read_text()
        header = (ROOT / "src" / "interceptor_node_relative_imm_ukf.h").read_text()
        controller = (ROOT / "src" / "advanced_hybrid_controller.h").read_text()
        self.assertIn("controller.standing_start", decl)
        self.assertEqual(decl["controller.standing_start"][0], "bool")
        self.assertEqual(as_number(decl["controller.standing_start"][1]), 0.0,
                         "off by default: a profile that omits the key keeps the former airborne law")
        self.assertIn('standing_start_ = this->get_parameter("controller.standing_start").as_bool();', node)
        self.assertRegex(header, r"bool\s+standing_start_ = false;")
        # the verdict: never on top of a ground launch
        self.assertEqual(node.count("const bool standing_start = standing_start_ && leso_backend_ && !ground_launch;"), 1,
                         "the verdict needs the leso backend: without it none of the from-rest laws runs")
        self.assertEqual(node.count("const bool from_rest = ground_launch || standing_start;"), 1)
        self.assertIn("launch_boost_armed_ = true;", node.split("if (ground_launch) {", 1)[1].split("} else if (standing_start) {", 1)[0],
                      "the boost is armed by the ground-launch branch alone")
        self.assertRegex(node, r'\} else if \(standing_start\) \{\s*controller_->begin_standing_start\(\);')
        self.assertEqual(node.count("controller_->begin_standing_start();"), 1)
        # ...and arms nothing: the boost's arming and the ground launch's latch each exist once, in
        # the ground-launch branch
        self.assertEqual(node.count("launch_boost_armed_ = true;"), 1)
        self.assertEqual(node.count("controller_->begin_ground_launch();"), 1)
        standing_branch = node.split("} else if (standing_start) {", 1)[1].split("transition_to_state(MissionState::INITIALIZING", 1)[0]
        self.assertEqual(standing_branch.count("launch_boost_armed_ = true;"), 0,
                         "the standing-start branch must not arm the boost")
        self.assertEqual(standing_branch.count("controller_->begin_ground_launch();"), 0,
                         "the standing-start branch must not latch a ground launch")
        ground_branch = node.split("if (ground_launch) {", 1)[1].split("} else if (standing_start) {", 1)[0]
        self.assertEqual(ground_branch.count("launch_boost_armed_ = true;"), 1,
                         "the ground-launch branch alone arms the boost")
        # the controller: the gate without the boost - nothing latches the boost's pending flag
        body = controller[controller.index("void begin_standing_start()"):]
        body = body[:body.index("\n    }")]
        self.assertIn("ground_launch_ = true;", body, "the standing start must latch the from-rest gate")
        self.assertNotIn("launch_pending_ = true", body, "a standing start must not arm the boost")
        self.assertIn("launch_pending_ = false;", body)
        self.assertIn("launch_active_ = false;", body)
        self.assertEqual(controller.count("launch_pending_ = true;"), 1,
                         "only begin_ground_launch arms the boost")

    def test_standing_start_climb_margin(self):
        """controller.standing_start_climb_margin (2026-12-17): the from-rest climb bound of a
        standing start. It is a controller member, not a LesoParams one, so the declared default
        is pinned against the controller's own here (a profile that omits the key must get the same
        value either way), together with its forwarding and its record. The record matters for the
        speed cap and the bank taper as well: since the profile and the declared defaults differ
        for them, a profile that omits them runs the former law, and [LESO-CFG] - the log's
        effective configuration - must say so."""
        decl = declared()
        node = NODE_CPP.read_text()
        controller = (ROOT / "src" / "advanced_hybrid_controller.h").read_text()
        name = "controller.standing_start_climb_margin"
        self.assertIn(name, decl)
        self.assertEqual(as_number(decl[name][1]), 2.5)
        self.assertRegex(controller, r"double\s+standing_start_climb_margin_ = 2\.5;")
        self.assertEqual(node.count(
            'controller_->set_standing_start_climb_margin(\n'
            '        this->get_parameter("controller.standing_start_climb_margin").as_double());'), 1,
            "the margin must reach the controller, once")
        self.assertIn("if (!std::isfinite(v) || v < 0.0)\n"
                      "            throw std::invalid_argument(\"standing-start climb margin must be finite and nonnegative\");",
                      controller, "the margin must be validated before it reaches the law")
        self.assertEqual(node.count('"cap=%.2f bank=%.0f/%.0f ssClimb=%.2f lnClimb=%.2f/%.1f lnLat=%.2f lnTau=%.2f lnYaw=%.2f"'), 1)
        # the format's last literal follows directly (no comma: another string argument would
        # shift every value after it)
        record = node.split('"cap=%.2f bank=%.0f/%.0f ssClimb=%.2f lnClimb=%.2f/%.1f lnLat=%.2f lnTau=%.2f lnYaw=%.2f"', 1)[1].split(");", 1)[0]
        self.assertNotIn('",\n', record.split("p.wo", 1)[0], "the literals after the pinned one are part of the format, not string arguments")
        self.assertEqual(re.findall(r'get_parameter\("([^"]+)"\)', record)[-12:],
                         ["controller.turn_radius_cap_factor", "controller.a_lat_bank_start_deg",
                          "controller.a_lat_bank_end_deg", "controller.standing_start_climb_margin",
                          "launch.climb_margin", "launch.climb_accel",
                          "launch.lateral_rate_max", "launch.los_rate_tau",
                          "launch.yaw_rate_max", "controller.axial_along_los",
                          "controller.axial_speed_floor_frac", "controller.axis_drag_coeff"],
                         "the record must end with those twelve parameters, in the format's order")
        # the bound itself is a standing start's, never a ground launch's or an airborne mission's
        self.assertRegex(controller, r"if \(standing_start_ && ground_launch_pn_ && standing_start_climb_margin_ > 0\.0 && dz_target != 0\.0 &&")
        self.assertEqual(controller.count("standing_start_ = true;"), 1, "only begin_standing_start latches it")
        self.assertEqual(len(re.findall(r"^\s+standing_start_ = false;", controller, re.M)), 2,
                         "cleared with the launch state, and by a ground launch")

    # A ground launch's five settings for the observer's launch quarantine (2026-12-18): parameters of
    # the launch block - launch.<key> - named after the controller members without their "launch_"
    # prefix. They moved there from controller.* on 2026-12-18 (the user's request: they are the
    # launch's), and the old names must not survive anywhere: a yaml key the node does not declare
    # is silently ignored, and so is a --param override of it.
    LAUNCH_QUARANTINE = ("climb_margin", "climb_accel", "lateral_rate_max", "los_rate_tau", "yaw_rate_max")
    LAUNCH_BOOST = ("enable", "thrust_g", "release_accel", "release_debounce", "exit_speed", "max_duration")

    def test_launch_quarantine_settings(self):
        """launch.climb_margin / climb_accel / lateral_rate_max / los_rate_tau / yaw_rate_max
        (2026-12-18): a ground launch's climb bound and its acceleration cap, the lateral
        reference's slew cap, the quarantine law's LOS-rate EMA and the heading's
        roll-compensation budget for the observer's launch quarantine. Controller members, not
        LesoParams ones, reached by parameters of the launch block: the declared defaults are
        pinned against the controller's own (0 = the law as before, which is what a profile that
        omits them must get - the frozen harness profile's and the bench profile's case), with
        their forwarding, their validation and their place (the launch block, after the boost's
        keys; declared there too), and with the node's refusal of the former names. Their record in
        [LESO-CFG] is test_standing_start_climb_margin's."""
        decl = declared()
        node = NODE_CPP.read_text()
        controller = (ROOT / "src" / "advanced_hybrid_controller.h").read_text()
        for name, member, setter, message in (
                ("launch.climb_margin", "launch_climb_margin_", "set_launch_climb_margin", "launch climb margin"),
                ("launch.climb_accel", "launch_climb_accel_", "set_launch_climb_accel", "launch climb acceleration"),
                ("launch.lateral_rate_max", "launch_lateral_rate_max_", "set_launch_lateral_rate_max", "launch lateral rate"),
                ("launch.los_rate_tau", "launch_los_rate_tau_", "set_launch_los_rate_tau", "launch LOS rate time constant"),
                ("launch.yaw_rate_max", "launch_yaw_rate_max_", "set_launch_yaw_rate_max", "launch yaw rate")):
            with self.subTest(parameter=name):
                self.assertIn(name, decl)
                self.assertEqual(decl[name][0], "double")
                self.assertEqual(as_number(decl[name][1]), 0.0)
                self.assertRegex(controller, r"double\s+%s = 0\.0;" % member)
                self.assertEqual(len(re.findall(r'controller_->%s\(\s*this->get_parameter\("%s"\)\.as_double\(\)\);' % (setter, name),
                                          node)), 1, "the setting must reach the controller, once")
                # declared with the launch block's own: after the boost's keys, before the controller's
                self.assertLess(node.index('declare_parameter<double>("launch.max_duration"'),
                                node.index('declare_parameter<double>("%s",' % name))
                self.assertLess(node.index('declare_parameter<double>("%s",' % name),
                                node.index('declare_parameter<double>("controller.K_fwd"'))
                self.assertIn("if (!std::isfinite(v) || v < 0.0)\n"
                              "            throw std::invalid_argument(\"%s must be finite and nonnegative\");" % message,
                              controller, "the setting must be validated before it reaches the law")
                self.assertEqual(controller.count("%s = v;" % member), 1, "one writer: its setter")
        # the former names (controller.launch_*) survive nowhere that a reader, a yaml or a --param
        # override could still use them: a yaml key or a --param override of an undeclared name is
        # silently ignored. The node source keeps the prefix once, in its refusal of them (below).
        documents = [ROOT / "src" / "advanced_hybrid_controller.h", YAML, HARNESS_PROFILE,
                     (ROOT / "config" / "bench_rig_params.yaml"), LAUNCH,
                     ROOT / "test" / "controller_launch_quarantine_test.cpp",
                     ROOT / ".github" / "copilot-instructions.md", ROOT / "AGENTS.md", ROOT / "CLAUDE.md"]
        if MISSION_SCRIPT.is_file():
            documents.append(MISSION_SCRIPT)
        for path in documents:
            if path.is_file():
                with self.subTest(document=str(path)):
                    self.assertNotIn("controller.launch_", path.read_text())
        self.assertEqual([k for k in declared() if k.startswith("controller.launch_")], [],
                         "declared under launch.* alone, not under controller.* as well")
        # ...and the node refuses a profile or an override that still carries one, instead of taking
        # the five silently at 0 and flying the law as before (the bridge's pattern for renamed keys)
        guard = 'if (override.first.rfind("controller.launch_", 0) == 0)'
        self.assertEqual(node.count("controller.launch_"), 1, "in the node the prefix appears in that refusal alone")
        refusal = node[node.index(guard):].split("}\n", 1)[0]
        self.assertIn("throw std::invalid_argument(", refusal)
        for key in self.LAUNCH_QUARANTINE:
            self.assertIn("launch." + key, refusal, "the message must say where the setting went")
        self.assertTrue(node[:node.index(guard)].rstrip().endswith(
            "for (const auto &override : this->get_node_parameters_interface()->get_parameter_overrides()) {"),
            "the refusal must look at every override the node was given")
        self.assertLess(node.index('declare_parameter<double>("launch.yaw_rate_max"'), node.index(guard))
        reads = set(re.findall(r'get_parameter\("(%s)"' % "launch\\.\\w+", node))
        self.assertEqual(reads, {"launch." + k for k in (*self.LAUNCH_BOOST, *self.LAUNCH_QUARANTINE)},
                         "the launch block's keys are read back, all of them, and nothing else under launch.*")
        # they are the launch block's in the profile - its last five keys, after the boost's six - and
        # nothing of them is left under the controller's
        params = yaml.safe_load(YAML.read_text())["interceptor_node_relative_imm_ukf"]["ros__parameters"]
        self.assertEqual(list(params["launch"]), [*self.LAUNCH_BOOST, *self.LAUNCH_QUARANTINE],
                         "the boost's six keys, then the quarantine's five, in this order")
        self.assertEqual([k for k in params["controller"] if k.startswith("launch_")], [])
        # the frozen harness profile carries none of the five: a key it leaves out runs at the declared
        # 0, which is what keeps the ROS harness on the former law
        harness = yaml.safe_load(HARNESS_PROFILE.read_text())["interceptor_node_relative_imm_ukf"]["ros__parameters"]
        self.assertEqual(sorted(harness["launch"]), sorted(self.LAUNCH_BOOST),
                         "the harness profile's launch block is the boost's six keys, none of the quarantine's")
        # the launch settings live in a ground launch's quarantine alone: never a standing start's
        # (its hover handover keeps the law it has flown on), never once the observer is active
        self.assertIn("const bool launch_quarantine = from_rest_pn && !leso.active && !standing_start_;",
                      controller)
        self.assertIn("const bool launch_climb_bound = !standing_start_ && ground_launch_ && ground_launch_pn_ &&\n"
                      "                                         launch_climb_margin_ > 0.0;", controller)
        # the acceleration cap rides on the bound's gate alone (a cap without the bound does nothing)
        self.assertIn("if (launch_climb_bound && launch_climb_accel_ > 0.0)", controller)
        # the lateral cap, the heading budget and the roll compensation read that window
        self.assertEqual(controller.count("launch_quarantine && launch_lateral_rate_max_ > 0.0"), 1)
        self.assertEqual(controller.count("launch_quarantine && launch_yaw_rate_max_ > 0.0"), 3)
        self.assertEqual(controller.count("launch_quarantine && launch_los_rate_tau_ > 1e-6"), 1)
        # the launch's yaw budget is the roll compensation's alone: the error law keeps max_yaw_rate
        self.assertIn("clamp(yaw_roll_comp, -launch_yaw_rate_max_, launch_yaw_rate_max_)", controller)
        self.assertRegex(controller, r"clamp\(K_yaw \* los_az_err, -max_yaw_rate_, max_yaw_rate_\)")
        self.assertIn("yaw_lim = std::min(max_body_rate_, launch_yaw_rate_max_ + yaw_lim);", controller)
        # the compensation is the camera's azimuth rate under a pitch joint that holds the camera's
        # world elevation, not a body-fixed axis's (adversarial review, 2026-12-18: the body-fixed
        # form had the wrong sign on a rolled body's pitch-over), and fades out towards the zenith
        self.assertIn("const double authority = y_b.cross(c_w)(2);", controller)
        self.assertIn("const double w_s = clamp(-omega_world.cross(c_w)(2) * authority / (authority * authority + 0.04),", controller)
        self.assertIn("yaw_roll_comp = -fade * (omega_world(2) - omega_world.dot(c_w) * c_w(2) + w_s * y_b(2)) / c_hor2;", controller)
        self.assertIn("const double fade = clamp((c_hor2 - 0.1) / 0.1, 0.0, 1.0);", controller)
        # the lateral continuity starts from the craft's own attitude at the release, never the launch axis
        self.assertIn("const Eigen::Vector3d z_held = R_b2n.col(2);", controller)
        self.assertNotIn("const Eigen::Vector3d z_launch = launch_z_", controller)
        # the lateral reference's continuity from the held attitude is armed at the boost's exit only
        self.assertEqual(controller.count("lateral_ref_from_launch_ = ground_launch_pn_ && launch_lateral_rate_max_ > 0.0;"), 1)
        boost_exit = controller.split("if (released || up_to_speed || timed_out) {", 1)[1].split("} else {", 1)[0]
        self.assertIn("lateral_ref_from_launch_ = ground_launch_pn_ && launch_lateral_rate_max_ > 0.0;", boost_exit)
        # with all three at 0 nothing of the launch branch can act (the former law, bit for bit:
        # controller_rail_exit_test pins it)
        self.assertEqual(len(re.findall(r"^\s+lateral_ref_from_launch_ = false;$", controller, re.M)), 2,
                         "cleared with the launch state, and consumed on its one tick")

    def test_elevation_along_los_forwarding(self):
        """leso.el_along_los / LesoInput::a_el_max (2026-12-16): the elevation command's along-LOS
        part. The flag is a node member, not a LesoParams one, so test_declared_defaults_equal_struct_defaults
        cannot see it, and test_every_declared_parameter_is_read only asks for the get_parameter
        text. In the adversarial review of the first version deleting either forwarding line left
        every test green while [LESO-CFG] elLos=1 and the generated profile reported the flag on."""
        decl = declared()
        node = NODE_CPP.read_text()
        header = (ROOT / "src" / "interceptor_node_relative_imm_ukf.h").read_text()
        controller = (ROOT / "src" / "advanced_hybrid_controller.h").read_text()
        self.assertIn("leso.el_along_los", decl)
        self.assertEqual(decl["leso.el_along_los"][0], "bool")
        self.assertEqual(as_number(decl["leso.el_along_los"][1]), 0.0,
                         "off by default: a profile that omits the key keeps the vertical part alone")
        self.assertRegex(header, r"bool\s+leso_el_along_los_ = false;")
        self.assertIn('leso_el_along_los_ = this->get_parameter("leso.el_along_los").as_bool();', node)
        self.assertEqual(node.count("leso_in.el_along_los = leso_el_along_los_;"), 1,
                         "the flag must reach the controller's LesoInput")
        self.assertEqual(node.count("leso_in.a_el_max = leso_params_.a_lat_max;"), 1,
                         "the along-LOS bound is the observer's per-channel clamp")
        self.assertRegex(controller, r"bool\s+el_along_los = false;")
        # the record of what ran: [LESO-CFG] prints the two new switches once, from the same members
        self.assertEqual(node.count("(int)p.az_zenith_cos2, (int)leso_el_along_los_,"), 1)
        self.assertEqual(node.count("zen2=%d elLos=%d"), 1)
        # the stack copies its parameters by value: every leso.* read-back must come BEFORE
        # setParams, or the stack runs at the struct default while [LESO-CFG] prints the parameter
        # (that trap closed an SFT test series on 2026-11-20)
        last_read_back = max(m.start() for m in re.finditer(r"\n\s*p\.\w+ = this->get_parameter\(", node))
        self.assertLess(last_read_back, node.index("leso_.setParams(p);"),
                        "a leso.* parameter is read back after leso_.setParams(p)")

    def test_launch_defaults_equal_profile(self):
        """launch.*: the node's declared defaults are the profile's values - they are what runs when
        a profile omits a key (the bench profile sets only enable). The launch block's five
        quarantine settings (2026-12-18, LAUNCH_QUARANTINE) are the exception: a profile that omits
        them must get the law as before, so they are declared 0 like the controller's struct
        (test_launch_quarantine_settings pins that), not at the main profile's values."""
        decl = declared()
        doc = yaml.safe_load(YAML.read_text())
        launch = doc["interceptor_node_relative_imm_ukf"]["ros__parameters"]["launch"]
        for key, value in launch.items():
            name = f"launch.{key}"
            self.assertIn(name, decl, f"{name} is in the profile but not declared")
            text = ("true" if value else "false") if isinstance(value, bool) else str(value)
            want, got = as_number(text), as_number(decl[name][1])
            self.assertIsNotNone(got, f"{name}: the declared default must be a plain number")
            if key in self.LAUNCH_QUARANTINE:
                self.assertEqual(got, 0.0, f"{name}: a profile that omits it must get the law as before")
                continue
            self.assertAlmostEqual(got, want, places=9, msg=f"{name}: declared default {got:g} != profile {want:g}")
        # the block is the boost's six keys and the quarantine's five, nothing else
        self.assertEqual(sorted(set(launch) - set(self.LAUNCH_QUARANTINE)), sorted(self.LAUNCH_BOOST),
                         "the boost's keys of the launch block")
        self.assertEqual(sorted(k for k in decl if k.startswith("launch.")), sorted(f"launch.{k}" for k in launch),
                         "every declared launch.* parameter is in the profile and vice versa")
        # the boost's keys are the bench profile's exception too: it sets only enable, the rest is the
        # node's - which must be what the main profile flies
        bench = yaml.safe_load((ROOT / "config" / "bench_rig_params.yaml").read_text())["interceptor_node_relative_imm_ukf"]["ros__parameters"]["launch"]
        self.assertEqual(sorted(bench), ["enable"], "the bench profile sets only launch.enable")
        self.assertFalse(bench["enable"])

    def test_leso_defaults_are_consistent_numbers(self):
        """The struct's own invariants (parse the file, so a typo cannot slip through)."""
        d = {k: as_number(v) for k, v in struct_defaults().items()}
        self.assertGreater(d["N"], d["N_low"])
        self.assertGreater(d["N_low"], 2.0)          # PN needs N > 2 to converge
        self.assertGreater(d["N_ldot_hi"], d["N_ldot_lo"])
        self.assertGreater(d["eta_atten_hi"], d["eta_atten_lo"])
        self.assertGreater(d["b0_ff_gate"], 0.0)

    # What the AirSim mission writes that is not a profile value: decided per run (a scripted
    # hover handover) or a diagnostics stream for the recorder.
    MISSION_ONLY = ("controller.standing_start", "leso.debug_topic")
    # Everything the AirSim mission writes into the node's parameters (2026-12-14, the user's
    # decision that it does not tune the nodes): the simulator's sensors, its balloon and the two
    # MISSION_ONLY keys. controller.v_des is the one tuning it still sets, per run (--guidance-speed).
    MISSION_WRITES = {"imu_bias", "camera.width_px", "camera.height_px", "camera.fov_deg",
                      "camera.intrinsics",                    # popped: the yaml's would outrank fov_deg
                      "estimation.freeze_width", "estimation.w_guess", "leso.aim_drop_m",
                      "controller.v_des",                   # --guidance-speed: the one tuning key, per run
                      "controller.axis_drag_coeff",         # the simulator plant's thrust-axis drag (not tuning)
                      *MISSION_ONLY}
    # Keys whose value in the profile is the REAL machine's and cannot equal the simulator's
    # (2026-12-07, the user's values): the mission must still write the simulator's own value for
    # each, so that the real one never reaches a simulator flight. (estimation.w_guess is the
    # IMM-UKF's range scale: the mission writes it for imm_ukf flights alone; the leso backend
    # reads no width, test_the_stack_has_no_width.)
    REAL_MACHINE_ONLY = {
        "estimation.w_guess": "the target's effective visual width, the IMM-UKF's range scale: the AirSim balloon's there, the real target's here",
        "leso.aim_drop_m": "where the hit point sits below the box centre: 0.20 for the balloon the simulator scores "
                           "at its pawn origin (user, 2026-12-08: 0.1 for the real target)",
    }

    def test_profile_matches_airsim_mission(self):
        """The real machine and the AirSim simulator fly one set of control parameters
        (2026-12-07) - and since 2026-12-14 that is guaranteed by the mission script writing none
        of them: drone_interceptor's tuning is this file's and nothing else (user decision). The
        mission writes only the simulator's sensors (a bias-free IMU: imu_bias zeroed; the image
        it delivers: the camera), the simulator's balloon (estimation.w_guess, frozen there,
        for imm_ukf flights; leso.aim_drop_m) and what it decides per run (controller.v_des
        through --guidance-speed, the handover's standing start, the diagnostics topic). Until that day it rewrote the
        leso.* block, the gimbal window, the heading-rate limit and more from its own code, and
        this test had to compare the two copies."""
        if not MISSION_SCRIPT.is_file():
            self.skipTest(f"{MISSION_SCRIPT} not found: the AirSim mission script sits next to "
                          "the workspace")
        mission = mission_profile(MISSION_SCRIPT.read_text())
        self.assertEqual(mission.get("imu_bias"), [0.0, 0.0, 0.0],
                         "the simulator's IMU is bias-free: the AirSim mission must zero the real "
                         "machine's imu_bias, whatever this file carries")
        self.assertIn("controller.v_des", mission, "the mission sets controller.v_des (--guidance-speed)")
        self.assertIsNone(mission["controller.v_des"], "a CLI-decided value must not be read as a constant")
        self.assertNotIn(UNKNOWN, mission, "a parameter write whose keys the source does not spell out")
        # ...and each of them exactly once: a second write to an allowed key (say v_des += 1, or a
        # hard-coded v_des ahead of the --guidance-speed one) would not change the set above
        self.assertEqual(Counter(key for _, key, _ in mission_writes(MISSION_SCRIPT.read_text())),
                         Counter({key: 1 for key in self.MISSION_WRITES}),
                         "a simulator value must be written by exactly one statement")
        params = dict(leaves(yaml.safe_load(YAML.read_text())
                             ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
        for name in self.REAL_MACHINE_ONLY:
            self.assertIn(name, mission, f"{name}: the AirSim mission no longer writes the simulator's value - "
                                         "a simulator flight would take the real machine's from the profile")
        self.assertEqual(set(mission), self.MISSION_WRITES,
                         "the mission must write exactly the simulator's values and nothing else: the "
                         "tuning belongs in this file (or --param for a per-run change)")
        # the tuning this file carries is what a simulator flight flies: leso, the gimbal window,
        # the heading-rate limit, the speed caps
        for name in ("leso.wo", "leso.N", "controller.gimbal_window_min_deg", "controller.max_yaw_rate",
                     "controller.v_pn_ref", "physics.v_climb", "controller.turn_radius_cap_factor",
                     "estimation.gyro_attitude_during_mission", "controller.visual_speed_slope"):
            self.assertIn(name, params, name)
            self.assertNotIn(name, mission, f"{name}: the mission must leave it to this file")

    def test_axis_drag_coeff(self):
        """controller.axis_drag_coeff: the plant's aerodynamic drag along the body up axis, fed
        forward into the thrust magnitude. The coefficient is the PLANT's own: the profile carries
        the real machine's estimate (above the lower bound its geometry gives) and the AirSim mission
        writes the simulator plant's, both through the simulator's drag model
        (test_profile_matches_airsim_mission's allow-list). A controller member, not a
        LesoParams one, so the declared default is pinned against the controller's own here, with
        the forwarding, the validation and the record (a --param that reports on while the member
        is off is the failure this guards)."""
        decl = declared()
        node = NODE_CPP.read_text()
        controller = (ROOT / "src" / "advanced_hybrid_controller.h").read_text()
        name = "controller.axis_drag_coeff"
        self.assertIn(name, decl)
        self.assertEqual(decl[name][0], "double")
        self.assertEqual(as_number(decl[name][1]), 0.0, "off by default: a profile that omits the key adds nothing")
        self.assertRegex(controller, r"double\s+axis_drag_coeff_ = 0\.0;")
        self.assertEqual(node.count('controller_->set_axis_drag_coeff(this->get_parameter("controller.axis_drag_coeff").as_double());'),
                         1, "the coefficient must reach the controller, once")
        self.assertEqual(controller.count(
            "axis_drag_coeff_ = (std::isfinite(coeff) && coeff > 0.0) ? coeff : 0.0;"), 1,
            "anything but a finite positive coefficient is off")
        # the law: the ownship speed along the MEASURED body up axis, squared, signed; and the
        # magnitude alone - outside its own block the feed-forward is read in the thrust line only
        code = strip_comments(controller)
        block = ("double axis_drag_ff = 0.0;\n"
                 "        if (axis_drag_coeff_ > 0.0) {\n"
                 "            const double v_up = R_b2n.col(2).dot(v_own_world);\n"
                 "            axis_drag_ff = axis_drag_coeff_ * v_up * std::abs(v_up);\n"
                 "            if (!std::isfinite(axis_drag_ff)) {\n"
                 "                axis_drag_ff = 0.0;\n"
                 "            }\n"
                 "        }\n")
        self.assertEqual(code.count(block), 1)
        self.assertEqual([line.strip() for line in re.findall(r".*axis_drag_ff.*", code.replace(block, ""))],
                         ["const double throttle = clamp((a_z + g) / cos_tilt_actual + axis_drag_ff, 2.0, 50.0);"])
        # the record of what ran: [LESO-CFG] ends with it, its literal part of the format
        self.assertEqual(node.count('" axLos=%d axFrac=%.2f"'), 1)
        self.assertEqual(node.count('" drg=%.4f",'), 1)
        if MISSION_SCRIPT.is_file():
            params = dict(leaves(yaml.safe_load(YAML.read_text())
                                 ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
            # Both go through the simulator's drag model (cosys-airsim MultiRotorPhysicsBody::dragFactorUnit),
            # per unit mass along the up axis: (body top area + rotors x disc area x rotor drag factor) x
            # (1.3/4) / 2 x air density / mass. The simulator counts each disc four times over (its rotor
            # drag factor). The profile's is the real machine's estimate for the terminal phase (full
            # throttle, 20-30 m/s along the axis): the low end of the band the rotor models give (0.03-0.05),
            # where the craft's own axial-flight record lies too - kept low on purpose, since a coefficient
            # above the true loss over-thrusts and one below it only leaves speed to the axial law's
            # feedback. The same formula with the bare discs is that estimate's lower bound (a spinning
            # rotor loses more thrust in axial flight than a solid disc of its size loses to drag).
            def up_axis_coeff(diameter, rotors, body_top, mass, disc_factor=1.0, rho=1.225):
                return (body_top + rotors * math.pi * diameter ** 2 / 4 * disc_factor) * (1.3 / 4) / 2 * rho / mass

            propeller = 0.1778        # m, the 7 inch HQ 7x4x3 the bridge's vehicle profile names
            body_top = 0.065 * 0.065  # m^2, the simulator's body box stands in for the undocumented footprint
            lower_bound = up_axis_coeff(propeller, 4, body_top, 1.067)
            self.assertEqual(params.get(name), 0.028,
                             "the profile carries the real machine's coefficient: the low end of the rotor models' band")
            self.assertGreater(params[name], lower_bound,
                               "above the bare-disc lower bound its geometry gives (%.4f at sea-level density)" % lower_bound)
            mission = mission_profile(MISSION_SCRIPT.read_text())
            self.assertAlmostEqual(mission.get(name), up_axis_coeff(propeller, 4, body_top, 2.0, disc_factor=4.0),
                                   delta=0.03996 * 0.01, msg="the AirSim mission writes the simulator plant's coefficient")
            self.assertLess(params[name], mission[name], "the vehicle's estimate is below the simulator's coefficient")

    def test_mission_profile_guard_sees_every_write_form(self):
        """The guard above is only as good as its reader: each way of writing a tuning value into the
        parameter tree must show up, constant or not (2026-12-14 review: the constants-only reader
        skipped every run-time form, so the old mission code would have passed it)."""
        def profile_of(body):
            source = ("SIM = 1.3\nparams = None\n"
                      "def apply_interceptor_profile(params, args, overrides=()):\n"
                      + textwrap.indent(textwrap.dedent(body), "    ") + "\n")
            return mission_profile(source)
        self.assertEqual(profile_of("put('estimation', 'w_guess', SIM)"), {"estimation.w_guess": 1.3})
        self.assertEqual(profile_of("params['imu_bias'] = [0.0, 0.0, 0.0]"), {"imu_bias": [0.0, 0.0, 0.0]})
        self.assertEqual(profile_of("put('controller', 'v_des', args.guidance_speed)"),
                         {"controller.v_des": None})
        # every run-time form the old mission code used, or a maintainer might reach for
        self.assertEqual(profile_of("params['controller']['max_yaw_rate'] = 0.15"),
                         {"controller.max_yaw_rate": 0.15})
        self.assertEqual(profile_of("params.setdefault('leso', {})['wo'] = args.wo"), {"leso.wo": None})
        self.assertEqual(profile_of(
            "controller = params['controller']\ncontroller['v_pn_ref'] = min(1.0, 2.0)"),
            {"controller.v_pn_ref": None})
        self.assertEqual(profile_of("params['leso'].update({'wo': 8.0, 'N': args.n})"),
                         {"leso.wo": 8.0, "leso.N": None})
        self.assertEqual(profile_of("params['leso'].update(LESO_VALUES)"), {UNKNOWN: None})
        self.assertEqual(profile_of("params['leso'].update(wo=8.0)"), {UNKNOWN: None})
        self.assertEqual(profile_of("put(section, key, 1.0)"), {UNKNOWN: None})
        self.assertEqual(profile_of("params = {**params, 'leso': {'wo': 8.0}}"), {UNKNOWN: None})
        self.assertEqual(profile_of("params['controller']['v_des'] += 1.0"), {"controller.v_des": None})
        self.assertEqual(profile_of("params.setdefault('camera', {}).pop('intrinsics', None)"),
                         {"camera.intrinsics": None})
        # ...and what is not the parameter tree stays invisible
        self.assertEqual(profile_of("local = {'wo': 9.0}\nlocal['wo'] = 1.0\nlocal.update({'N': 5.0})"), {})
        # a second write to an allowed key changes no key set: it shows in the write list
        self.assertEqual([key for _, key, _ in mission_writes(
            "def apply_interceptor_profile(params, args):\n"
            "    put('controller', 'v_des', args.v_des)\n"
            "    params['controller']['v_des'] += 1.0\n")], ["controller.v_des", "controller.v_des"])
        if MISSION_SCRIPT.is_file():
            self.assertNotIn(UNKNOWN, mission_profile(MISSION_SCRIPT.read_text()),
                             "the AirSim mission writes a parameter whose keys its source does not spell out")

    def test_image_speed_cap_is_camera_and_target_independent(self):
        """controller.visual_speed_slope (2026-12-08, at the user's request that the per-pixel
        gain be computed instead of hand-scaled) is the image cap per metre of range
        ((m/s)/m). The node derives the per-pixel gain from the camera it runs on and the
        width prior (image_speed_gain_px: slope x focal x width), so one tuning serves the
        simulator and the real machine. Until then a value calibrated on the simulator camera
        (2000 px*m/s) had been carried to this camera and target by the focal ratio alone
        (2520), which left the cap 1.6x the simulator's against a 0.8 m target."""
        params = dict(leaves(yaml.safe_load(YAML.read_text())
                             ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
        slope = params["controller.visual_speed_slope"]
        self.assertGreater(slope, 0.0, "the image cap is given as a slope")
        self.assertEqual(params["controller.visual_speed_gain"], 0.0,
                         "ignored while the slope is set: keep it 0, so that nobody tunes a dead value")
        # the slope is the AirSim calibration in physical units: 2000 px*m/s on the simulator
        # camera (1536x960 at 72 deg) for its 1.3 m balloon, bit-exactly as the node derives it
        focal_sim = (1536 / 2.0) / math.tan(math.radians(72.0) / 2.0)
        self.assertEqual(slope * focal_sim * 1.3, 2000.0)
        # ...and the same cap at the same distance on this camera and target
        focal = (params["camera.width_px"] / 2.0) / math.tan(math.radians(params["camera.fov_deg"]) / 2.0)
        self.assertEqual(slope * focal * params["estimation.w_guess"] / (focal * params["estimation.w_guess"]), slope)
        self.assertAlmostEqual(slope * focal * params["estimation.w_guess"], 1552.38, places=1,
                               msg="the gain the node derives for this camera and target")
        if MISSION_SCRIPT.is_file():
            mission = mission_profile(MISSION_SCRIPT.read_text())
            self.assertNotIn("controller.visual_speed_slope", mission,
                             "the slope is this file's: the AirSim mission does not write it")
            self.assertNotIn("controller.visual_speed_gain", mission,
                             "a per-pixel gain would be ignored while the slope is set")

    def test_simulation_launch_zeroes_the_imu_bias(self):
        """use_simulation:=true - what every ROS-harness entry point passes to the launch file -
        must not subtract the real machine's accelerometer calibration from the harness's
        bias-free IMU: the launch zeroes imu_bias for a simulation launch, and only for one
        (the flag read with the node's own rule, a YAML boolean)."""
        tree = ast.parse(LAUNCH.read_text())
        function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                        and node.name == "_simulation_overrides")
        namespace = {"yaml": yaml}          # the launch file imports yaml for its rule
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(LAUNCH), "exec"), namespace)
        overrides = namespace["_simulation_overrides"]
        zero = {"imu_bias": [0.0, 0.0, 0.0]}
        for raw in ("true", "True", "TRUE", "yes", "on", " true "):
            self.assertEqual(overrides(raw), zero, raw)        # every spelling the node reads as True
        for raw in ("False", "false", "FALSE", "no", "off", "0", ""):
            self.assertEqual(overrides(raw), {}, raw)
        self.assertEqual(overrides("1"), {}, "'1' reaches the node as an int, which it refuses")
        setup = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                     and node.name == "_launch_setup")
        # wired in, and in order: right after the profile file, ahead of the launch's fixed
        # overrides and of extra_params (which must stay the last word)
        self.assertIn("_simulation_overrides(LaunchConfiguration('use_simulation').perform(context))",
                      ast.unparse(setup))
        node_call = next(node for node in ast.walk(setup) if isinstance(node, ast.Call)
                         and isinstance(node.func, ast.Name) and node.func.id == "Node")
        text = ast.unparse(node_call)
        order = ["LaunchConfiguration('parameters')", "*([simulation] if simulation else [])",
                 "{'use_simulation': LaunchConfiguration('use_simulation')}", "[extra] if extra else []"]
        positions = [text.index(item) for item in order]
        self.assertEqual(positions, sorted(positions), text)

    def test_harness_profile_is_frozen(self):
        """The ROS harness runs on config/harness_params.yaml, a frozen copy of the profile as it
        was before the real machine's values went into config/relative_imm_ukf_params.yaml
        (2026-12-07): a bias-free imu_bias, the simulator camera, and the values its scenarios
        were tuned on. Nothing of the real machine's profile reaches it - neither by following
        that file nor through an edit here."""
        frozen = dict(leaves(yaml.safe_load(HARNESS_PROFILE.read_text())
                             ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
        decl = declared()
        self.assertEqual(sorted(key for key in frozen if key not in decl and key not in NOT_NODE_PARAMETERS),
                         [], "harness profile keys the node never declares (silently ignored)")
        self.assertEqual(frozen["imu_bias"], [0.0, 0.0, 0.0], "the harness IMU is bias-free")
        self.assertEqual({key: frozen["camera." + key] for key in ("width_px", "height_px", "fov_deg")},
                         {"width_px": 1536, "height_px": 960, "fov_deg": 72.0}, "the simulator camera")
        former = {"guidance.backend": "imm_ukf", "controller.v_des": 20.0, "controller.max_yaw_rate": 0.0,
                  "controller.terminal_speed_los_rate_threshold": 0.15, "controller.visual_speed_gain": 600.0,
                  "controller.visual_speed_floor": 2.6, "estimation.w_guess": 1.0, "leso.yaw_ff_tau": 0.05}
        for name, value in former.items():
            self.assertEqual(frozen.get(name), value, f"{name}: the harness profile was edited")
        self.assertFalse(frozen.get("estimation.freeze_width", False), "the harness profile was edited")
        # the observer's former values are the node's declared defaults (a key the file leaves out
        # runs at them); they are compared through the same parser the node's tests use
        for name, value in frozen.items():
            if not name.startswith("leso.") or name in former:
                continue
            kind, default = decl[name]
            want = default.strip() == "true" if kind == "bool" else float(default.rstrip("f"))
            self.assertEqual(value, want, f"{name}: the harness profile was edited")
        real = dict(leaves(yaml.safe_load(YAML.read_text())
                           ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
        for name in [*self.REAL_MACHINE_ONLY, "imu_bias", "guidance.backend", "controller.visual_speed_slope",
                     "controller.visual_speed_gain"]:
            # a key the frozen profile leaves out runs at the node's default there
            self.assertNotEqual(frozen.get(name, 0.0), real[name], f"{name}: the real machine's value reached the harness")

    def test_harness_entry_points_run_on_the_harness_profile(self):
        """run_scenario.sh, run_one.sh and sweep_fov.py launch the node on the frozen harness
        profile and the simulator's image model (ros2_sim_node.py) reads the same file; the
        by-hand recipe in that file's docstring does the same and passes use_simulation:=True,
        which is what zeroes imu_bias for the harness's bias-free IMU."""
        runner = HARNESS_RUNNER.read_text()
        self.assertIn('HARNESS_PARAMS="$WS/src/drone_interceptor/config/harness_params.yaml"', runner)
        self.assertIn('--node-params "$NODE_PARAMS"', runner)
        self.assertIn("use_simulation:=true $LPARAMS", runner, "a simulation launch zeroes imu_bias")
        self.assertNotIn("HOT_PROFILE", runner)
        one = (ROOT / "prototype" / "run_one.sh").read_text()
        self.assertIn('HARNESS_PARAMS="$PKG/config/harness_params.yaml"', one)
        self.assertIn('parameters:="$HARNESS_PARAMS"', one)
        self.assertIn('--node-params "$HARNESS_PARAMS"', one)
        self.assertIn("use_simulation:=true", one)
        self.assertIn('PARAMS = f"{PKG}/config/harness_params.yaml"',
                      (ROOT / "prototype" / "sweep_fov.py").read_text())
        sim = HARNESS_SIM.read_text()
        self.assertIn("def _node_params_path", sim)
        for candidate in ("'config',\n                     'harness_params.yaml'", "'config/harness_params.yaml'"):
            self.assertIn(candidate, sim, "the image model's default profile must be the harness profile")
        commands, current = [], ""
        for line in sim.split('"""')[1].splitlines():
            if current or "ros2 launch" in line:
                current += " " + line.strip().rstrip("\\").strip()
                if not line.rstrip().endswith("\\"):
                    commands.append(current)
                    current = ""
        self.assertGreaterEqual(len(commands), 2, "the by-hand recipe lost its launch commands")
        for command in commands:
            self.assertIn("use_simulation:=True", command)
            self.assertIn("harness_params.yaml", command)

    @unittest.skipUnless(shutil.which("bash"), "needs bash")
    def test_harness_runner_hands_the_node_one_profile_and_one_extra_params(self):
        """The real argument-building lines of prototype/run_scenario.sh (nothing is launched):
        the node always gets a parameters file - the harness profile, or the caller's - and at
        most one extra_params token, the scenario's overrides first and the caller's last (ros2
        launch keeps only the last token; _parse_extra_params keeps the last value of a key)."""
        def launch_args(scenario, caller=()):
            tokens = harness_runner_tokens(scenario, caller)
            files = [token for token in tokens if token.startswith("parameters:=")]
            extras = [token for token in tokens if token.startswith("extra_params:=")]
            self.assertEqual(len(files), 1, tokens)
            self.assertLessEqual(len(extras), 1, tokens)
            rest = sorted(token for token in tokens if not token.startswith(("parameters:=", "extra_params:=")))
            return (files[0][len("parameters:="):],
                    extras[0][len("extra_params:="):] if extras else "", rest)
        profile, extra, rest = launch_args("nominal")
        self.assertTrue(profile.endswith("/src/drone_interceptor/config/harness_params.yaml"), profile)
        self.assertEqual((extra, rest), ("", []))          # use_simulation:=true rides on the launch line
        self.assertEqual(launch_args("radar_far")[2], ["use_radar:=true"])
        self.assertEqual(launch_args("dive")[1], "physics.max_tilt_deg=95.0,physics.max_tilt_terminal_deg=95.0")
        self.assertIn("controller.visual_speed_gain=0.0", launch_args("rig_pitch_sweep")[1])
        profile, extra, rest = launch_args("orbit_5", ["extra_params:=guidance.backend=leso"])
        self.assertEqual((extra, rest), ("guidance.backend=leso", []))
        # a scenario that adds its own token no longer swallows the caller's; the caller's wins
        profile, extra, rest = launch_args(
            "rig_90_sweep", ["extra_params:=guidance.backend=leso,physics.max_tilt_deg=60.0"])
        items = extra.split(",")
        self.assertLess(items.index("physics.max_tilt_deg=95.0"), items.index("physics.max_tilt_deg=60.0"))
        self.assertIn("guidance.backend=leso", items)
        self.assertEqual(launch_args("nominal", ["parameters:=/x/bench_rig_params.yaml"])[:2],
                         ("/x/bench_rig_params.yaml", ""))
        self.assertEqual(launch_args("dive", ["parameters:=/x/bench.yaml", "extra_params:=leso.wo=10.0"]),
                         ("/x/bench.yaml",
                          "physics.max_tilt_deg=95.0,physics.max_tilt_terminal_deg=95.0,leso.wo=10.0", []))
        self.assertEqual(launch_args("radar_far", ["radar_reintercept_enable:=true"])[2],
                         ["radar_reintercept_enable:=true", "use_radar:=true"])

    def test_fake_bbox_publisher_defaults_match_the_profile_camera(self):
        """test/fake_bbox_publisher.py (the no-prop MISSION bench test) places its fake box at
        the centre of a hard-coded image size; the node subtracts the principal point of the
        camera in the profile it runs on. With the two apart the default box is a phantom bearing
        off the boresight (8.2 deg / 5.1 deg when the publisher stayed at 1536x960 and the profile
        had moved on to the real camera)."""
        source = FAKE_BBOX_PUBLISHER.read_text()
        camera = yaml.safe_load(YAML.read_text())["interceptor_node_relative_imm_ukf"]["ros__parameters"]["camera"]
        for option, key in (("--image-width", "width_px"), ("--image-height", "height_px")):
            match = re.search(r'"%s", type=int, default=(\d+)' % re.escape(option), source)
            self.assertIsNotNone(match, f"{option} is no longer declared with an int default")
            self.assertEqual(int(match.group(1)), camera[key],
                             f"{option}: the publisher's default must be the profile's camera.{key}")

    # ---- the leso backend reads no width and no width-scaled state (2026-12-21) --------------------
    #
    # With guidance.backend = leso the published command and the capture / dropout decisions must
    # not depend on estimation.w_guess, on the IMM-UKF state it scales, or on a box size in
    # pixels. What guards it: the stack has no width at all; the node builds the guidance's view
    # of the target in one marked block (the measured sight line at the scale-free range), and
    # after that block nothing the control timer hands on reads the estimator's state; the
    # controller's pixel gates sit behind the backend flag.
    GUIDANCE_BEGIN = "// [guidance-state:begin]"
    GUIDANCE_END = "// [guidance-state:end]"
    CONTROLLER_H = ROOT / "src" / "advanced_hybrid_controller.h"
    RECORDER = ROOT / "tools" / "airsim_diag" / "recorder.py"

    def function_text(self, name):
        """The definition of InterceptorNodeRelativeIMMUKF::<name> in the node's .cpp."""
        text = NODE_CPP.read_text()
        start = text.index(f"\nvoid InterceptorNodeRelativeIMMUKF::{name}(")
        end = text.find("\nvoid InterceptorNodeRelativeIMMUKF::", start + 1)
        return text[start:end if end > 0 else len(text)]

    def test_the_stack_has_no_width(self):
        stack = strip_comments(LESO_H.read_text())
        for gone in ("L_nom", "b0_source", "B0Source", "sft_bpx_on", "sft_bpx_ok_", "use_estimator_width"):
            self.assertNotIn(gone, stack, f"leso_guidance.h still carries {gone}: the stack must not know a width")
        members = struct_defaults()
        for name in ("range_window_s", "sft_range_on"):
            self.assertIn(name, members, f"LesoParams::{name}")
        step = re.search(r"(?s)LesoOutput step\(([^)]*)\)", stack)
        self.assertIsNotNone(step, "LesoStack::step")
        self.assertEqual([argument.strip().split()[-1] for argument in step.group(1).split(",")],
                         ["t_now", "dt", "a_world", "v_des_cruise", "vc_own"],
                         "LesoStack::step takes the time, the step, the ownship acceleration, the cruise "
                         "speed and the ownship closing speed - no width")
        # the observer's input scale is 1 / the scale-free range and nothing else
        self.assertIn("const double b0 = range_valid_ ? clamp(1.0 / std::max(range_sf_, 1e-3), 0.005, 2.0) : 0.0;", stack)
        # the azimuth clamp bounds the command as given out: the kinematic factor inside the clamp, the
        # attenuations outside (a_lat_max x cos(el) x att until 2026-12-21: 9 m/s^2 at 60 deg)
        self.assertIn("return clamp((a_pn + a_dff + a_sm) * scale, -p_.a_lat_max, p_.a_lat_max);", stack)
        self.assertIn("const double kinematic = p_.az_zenith_cos2 ? clamp(std::cos(el) * std::cos(el), 0.0, 1.0)", stack)
        self.assertIn(": clamp(std::cos(el), 0.0, 1.0);", stack)
        self.assertIn("out.a_az = channelCmd(x2_az_f_, az_.dHat(), eta, b0, vc_own, kinematic,", stack)
        self.assertIn("&out.a_pn_az, &out.a_bias_az) * out.att;", stack)
        self.assertIn("out.a_el = channelCmd(x2_el_f_, el_.dHat(), eta, b0, vc_own, 1.0) * att_el;", stack)
        self.assertNotIn("out.a_az *=", stack)
        # the range is the closing speed over the expansion, measured only once the launch
        # quarantine is over, with a fresh fit, a positive expansion and a closing speed at the
        # floor; it exists from the first measurement on - there is one flag, no second one for
        # "formed but not trusted" (nothing is ever formed during the quarantine)
        self.assertIn("range_measured_ = !quarantined && fresh && std::isfinite(eta) && eta > 0.0 && vc >= p_.vc_own_floor;", stack)
        self.assertIn("const bool quarantined = p_.quarantine_s > 0.0 && t_now - t_reset_ < p_.quarantine_s;", stack)
        self.assertIn("updateRange(t_now, dt, eta, vc_own, slope_eta, quarantined);", stack)
        self.assertIn("if (range_measured_) {", stack)
        self.assertEqual(stack.count("range_valid_ = true;"), 1, "the range becomes valid in the measurement branch alone")
        self.assertEqual(stack.count("range_valid_ = false;"), 1, "the range is dropped in reset alone")
        for gone in ("range_formed_", "range_trusted_"):
            self.assertNotIn(gone, stack, f"{gone} is retired: one flag decides")
        self.assertIn("const double vc = (std::isfinite(vc_own) && vc_own > 0.0) ? vc_own : 0.0;", stack)
        self.assertIn("range_raw_ = vc / eta;", stack)

    def test_the_guidance_state_block_is_the_leso_backend_s_only_source(self):
        raw = self.function_text("control_timer_callback")
        for mark in (self.GUIDANCE_BEGIN, self.GUIDANCE_END):
            self.assertEqual(raw.count(mark), 1, f"control_timer_callback must carry {mark} exactly once")
        self.assertLess(raw.index(self.GUIDANCE_BEGIN), raw.index(self.GUIDANCE_END))
        timer = strip_comments(raw)
        block = strip_comments(raw[raw.index(self.GUIDANCE_BEGIN):raw.index(self.GUIDANCE_END)])
        after = strip_comments(raw[raw.index(self.GUIDANCE_END):])
        # the block itself: the estimator's state goes in only as the imm_ukf backend's default...
        self.assertIn("Eigen::Vector3d r_guid = r_imm;", block)
        self.assertIn("double range_guid = r_imm.norm();", block)
        # ...and the leso backend replaces it with the measured sight line and the scale-free range
        for fragment in ("if (leso_backend_) {",
                         "lout = leso_dbg_;",
                         "range_guid = lout.range_valid ? lout.range_sf : leso::kRangeUnknown;",
                         "if (lout.valid) {\n            az_guid = lout.lam_az;\n            el_guid = lout.lam_el;",
                         "r_guid = range_guid * leso::losRAz(az_guid, el_guid);",
                         "v_guid.setZero();",
                         "closing_guid = std::max(lout.vc_own, 0.0);"):
            self.assertIn(fragment, block, f"the guidance-state block lost: {fragment!r}")
        # after it: nothing the guidance could hand on reads the width-scaled state
        for token in ("cache.r_est", "cache.v_est", "w_guess_", "freeze_width_"):
            self.assertNotIn(token, after, f"{token} is read after the guidance-state block")
        allowed = {"cache.valid ? estimator_->imm_ukf->x(9) : -1.0, (int)captured_);",
                   "if (estimator_ && estimator_->initialized) {",
                   "const Eigen::VectorXd xs = estimator_->imm_ukf->x;",
                   "std::lock_guard<std::mutex> lock(estimator_mtx_);"}
        lock_line = re.compile(r"std::lock_guard<std::mutex> \w+\(estimator_mtx_\);")
        for line in after.splitlines():
            if "estimator_" in line and not lock_line.fullmatch(line.strip()):
                self.assertIn(line.strip(), allowed,
                              f"the estimator is read after the guidance-state block outside the debug array: {line.strip()!r}")
        # what the controller and the node's own decisions are given
        call = re.search(r"(?s)controller_->compute_control\((.*?)\);", timer)
        self.assertIsNotNone(call, "the compute_control call")
        arguments = call.group(1)
        for name in ("los_az,", "r_guid,", "v_guid,", "el_guid,", "cache.bbox_size,", "leso_in,"):
            self.assertIn(name, arguments, f"compute_control is no longer given {name}")
        self.assertLess(arguments.index("r_guid,"), arguments.index("v_guid,"))
        self.assertLess(arguments.index("v_guid,"), arguments.index("el_guid,"))
        self.assertIn("leso_in.range_valid = range_valid_guid;", timer)
        # the decisions of the timer: range and closing speed through the block's names
        self.assertIn("min_range_seen_ = std::min(min_range_seen_, range_guid);", timer)
        self.assertIn("(range_guid < capture_range ||", timer)
        self.assertIn("const double v_seed = closing_guid;", timer)
        self.assertIn("last_good_range_ = range_guid;", timer)
        self.assertIn("const bool overshot = std::abs(los_az) > (M_PI / 2.0);", timer)
        self.assertIn("const double los_az = wrapAngle(az_guid - az_bore);", timer)
        # the launch quarantine's bearing: the measured sight line carried at its measured rates
        self.assertIn("az_guid = wrapAngle(cache.los_az_world + cache.los_rate * delay);", block)
        self.assertIn("el_guid = cache.los_el + cache.los_el_rate * delay;", block)
        # ...and the imm_ukf backend's delay advance does not touch the leso backend's cache
        self.assertIn("if (cache.has_bbox && !leso_backend_) {", timer)
        # the observer is stepped without a width
        self.assertRegex(timer, r"(?s)leso_\.step\(\s*t_now, dt_leso, a_world_now,\s*this->get_parameter\(\"controller\.v_des\"\)\.as_double\(\), vc_own\);")
        # the target-axial feed-forward (the estimator's relative velocity) is the imm_ukf backend's
        self.assertIn("if (!leso_backend_ && target_axial_feedforward_limit_ > 0 && cache.has_bbox", timer)

    def test_the_fly_through_detector_anchors_on_a_grown_box_on_the_leso_backend(self):
        """The node's fly-through capture arms on min_vision_range_ < 15 m. On the leso backend no width turns
        pixels into a range, so the anchor is the box's growth over the last second (a ratio: no width) - not
        the scale-free range alone, which dips when the tracker's box steps (two false captures on 2026-12-21)."""
        timer = strip_comments(self.function_text("control_timer_callback"))
        limits = strip_comments((ROOT / "src" / "guidance_limits.h").read_text())
        self.assertIn("bool range_reopened = has_frozen_cmd_ && min_vision_range_ < 15.0 &&", timer)
        # ...and on the leso backend the reopen must last kReopenHoldS (the scale-free range jumps near a pass)
        self.assertRegex(timer, r"if \(leso_backend_\)\s+range_reopened = reopen_persisted\(range_reopened, now\.seconds\(\), reopen_since_\);")
        self.assertIn("inline constexpr double kReopenHoldS = 0.4;", limits)
        self.assertIn("? terminal_vision_range_grown(min_vision_range_, range_guid, cache.bbox_size,", timer)
        self.assertIn("bbox_one_second_ago(now.seconds()))", timer)
        self.assertIn(": terminal_vision_range_minimum(", timer)
        self.assertNotIn("? std::min(min_vision_range_, range_guid)", timer,
                         "the scale-free range alone must not anchor the fly-through detector")
        # the box is remembered per frame, and the memory is cleared where the anchor is
        self.assertIn("if (cache.update_time != bbox_history_stamp_) {", timer)
        node = strip_comments(NODE_CPP.read_text())
        self.assertGreaterEqual(node.count("bbox_history_n_ = 0;"), 2, "cleared where min_vision_range_ is (both resets)")
        self.assertGreaterEqual(node.count("min_vision_range_ = 1e9;"), node.count("bbox_history_n_ = 0;"))
        self.assertGreaterEqual(node.count("reopen_since_ = -1.0;"), 2, "cleared where min_vision_range_ is (both resets)")
        self.assertIn("inline constexpr double kTerminalBoxGrowth = 1.8;", limits)
        self.assertIn("bbox_now >= kTerminalBoxGrowth * bbox_one_second_ago;", limits)
        header = strip_comments((ROOT / "src" / "interceptor_node_relative_imm_ukf.h").read_text())
        self.assertIn("double bbox_one_second_ago(double t_now) const;", header)

    def test_the_observer_is_fed_the_measured_sight_line(self):
        bbox = strip_comments(self.function_text("bbox_callback"))
        self.assertNotIn("leso_use_est_los_", bbox)
        self.assertNotIn("r_est(2) -= leso_aim_drop_", bbox,
                         "the aim offset must not be applied to the estimator's width-scaled vector")
        self.assertRegex(bbox, r"leso_\.visionUpdate\(\s*lam_az_feed,\s*lam_el_feed,\s*s,\s*cam_fx_,\s*t_now,")
        # ...aimed below the box centre on the measured sight line at the scale-free range
        self.assertIn("Eigen::Vector3d aimed = leso::losRAz(los_az_world, los_el) * leso_.rangeSf();", bbox)
        self.assertIn("aimed(2) -= leso_aim_drop_;", bbox)
        self.assertIn("lam_az_feed = std::atan2(aimed(1), aimed(0));", bbox)
        # a frame without a box: the measured sight line carried at its measured rates (the leso
        # backend), and those rates are not fed by such frames
        self.assertIn("los_az_world = leso_raw_az_ + los_rate_ema_ * age;", bbox)
        self.assertIn("const bool measured_frame = !leso_backend_ || bbox_ok;", bbox)
        self.assertIn("if (has_prev_los_ && measured_frame) {", bbox)
        for gone in ("use_estimator_los", "leso_use_est_los_"):
            self.assertNotIn(gone, strip_comments(NODE_CPP.read_text()), f"{gone} is retired")
            self.assertNotIn(gone, strip_comments((ROOT / "src" / "interceptor_node_relative_imm_ukf.h").read_text()),
                             f"{gone} is retired")

    def test_the_width_prior_reaches_the_estimator_and_the_imm_ukf_backend_only(self):
        code = strip_comments(NODE_CPP.read_text())
        uses = [line.strip() for line in code.splitlines() if "w_guess_" in line]
        self.assertGreaterEqual(len(uses), 6)
        for line in uses:
            self.assertRegex(line, r"RelativeIMMUKFEstimator>\(|lock_width\(w_guess_\)|"
                                   r'w_guess_ = this->get_parameter\("estimation\.w_guess"\)|'
                                   r"image_speed_gain_px\(slope, cam_fx_, w_guess_\)|"
                                   r'"= %\.6g px\*m/s over a %\.6g m/s floor", slope, cam_fx_, w_guess_, gain, floor\);',
                             f"estimation.w_guess is read where it should not be: {line!r}")
        # the per-pixel gain is derived in the imm_ukf branch alone
        image_cap = code[code.index('if (this->get_parameter("guidance.backend").as_string() == "leso") {'):]
        image_cap = image_cap[:image_cap.index("controller_->set_visual_speed_gain(gain, floor);")]
        self.assertRegex(image_cap, r'(?s)== "leso"\) \{\s*.*?gain = 0\.0;.*?\} else if \(slope > 0\.0\) \{\s*'
                                     r'const double derived = image_speed_gain_px\(slope, cam_fx_, w_guess_\);')

    def test_the_leso_backend_s_parameters(self):
        decl = declared()
        profile = dict(leaves(yaml.safe_load(YAML.read_text())
                              ["interceptor_node_relative_imm_ukf"]["ros__parameters"]))
        for gone in ("leso.b0_source", "leso.use_estimator_los", "leso.sft_bpx_on"):
            self.assertNotIn(gone, decl, f"{gone} is retired")
            self.assertNotIn(gone, profile, f"{gone} is retired")
        members = struct_defaults()
        for name in ("leso.range_window_s", "leso.sft_range_on"):
            self.assertIn(name, decl, f"{name} must be declared")
            self.assertIn(name, profile, f"{name} belongs in the profile")
            self.assertEqual(as_number(decl[name][1]), as_number(members[name.split(".")[1]]),
                             f"{name}: the declared default must equal the struct's")
        for name in ("controller.quarantine_speed_ceiling", "controller.terminal_speed_range"):
            self.assertIn(name, decl, f"{name} must be declared")
            self.assertIn(name, profile, f"{name} belongs in the profile")
            self.assertIsNotNone(as_number(decl[name][1]), name)
            self.assertGreaterEqual(as_number(decl[name][1]), 0.0, name)
        self.assertAlmostEqual(profile["leso.range_window_s"], as_number(members["range_window_s"]), places=9)
        self.assertAlmostEqual(profile["leso.sft_range_on"], as_number(members["sft_range_on"]), places=9)
        # the profile's speed laws. (1) The terminal floor must not be cut by the turn-radius cap
        # outside the floor's own range gate: the cap, at the terminal tilt and the profile's
        # factor, falls to the floor at (floor / (factor*sqrt(g*tan(tilt))))^2 - the gate must begin
        # beyond that. (2) The launch ceiling bounds the push while no range is in hand and cannot
        # exceed the cruise demand. It is not tied to the floor from below any more: since
        # 2026-12-25 the floor is the speed the craft arrives at (above the former 18-20 m/s).
        cap_at_floor = (profile["controller.turn_radius_cap_factor"] *
                        math.sqrt(profile["physics.g"] *
                                  math.tan(math.radians(profile["physics.max_tilt_terminal_deg"]))))
        r_floor = (profile["controller.terminal_speed_floor"] / cap_at_floor) ** 2
        self.assertGreater(profile["controller.terminal_speed_range"], r_floor,
                           "the terminal floor's range gate must begin beyond where the turn cap falls to the floor")
        self.assertGreater(profile["controller.quarantine_speed_ceiling"], 0.0)
        self.assertLessEqual(profile["controller.quarantine_speed_ceiling"], profile["controller.v_des"])
        self.assertEqual(profile["guidance.backend"], "leso")

    def test_the_controller_s_pixel_gates_are_the_imm_ukf_backend_s(self):
        control = strip_comments(self.CONTROLLER_H.read_text())
        self.assertIn("const bool scale_free = leso.backend;", control)
        self.assertIn("const bool range_known = !scale_free || leso.range_valid;", control)
        self.assertNotIn("range_formed", control, "one flag decides whether the range is in hand")
        # the flag defaults to the imm_ukf backend's: it off on that backend changes nothing
        self.assertRegex(control, r"(?s)struct\s+LesoInput\s*\{.*?bool\s+range_valid\s*=\s*true;")
        # the pixel image cap, the pixel floor gate and the dither sit behind the backend flag
        self.assertRegex(control, r"(?s)if \(!scale_free\) \{\s*if \(visual_speed_gain_ > 0 && bbox_size > 0\)\s*"
                                  r"v_des_eff = std::min\(v_des_eff,\s*std::max\(visual_speed_floor_, visual_speed_gain_ / bbox_size\)\);")
        self.assertEqual(control.count("visual_speed_gain_ / bbox_size"), 1)
        self.assertRegex(control, r"(?s)if \(scale_free\) \{\s*v_des_eff = terminal_speed_floor_cap_observable\(.*?"
                                  r"\} else \{\s*v_des_eff = terminal_speed_floor_cap\(")
        self.assertEqual(control.count("terminal_speed_floor_cap("), 1)
        self.assertRegex(control, r"if \(dither_amp_ > 0\.0 && !scale_free && r_norm > dither_min_range_")
        # the leso backend's laws
        self.assertIn("if (range_known) {\n            v_des_eff = std::min(v_des_eff, turn_radius_cap_factor_", control)
        self.assertIn("} else if (quarantine_speed_ceiling_ > 0.0) {", control)
        self.assertIn("v_des_eff = std::min(v_des_eff, quarantine_speed_ceiling_);", control)
        self.assertIn("std::max(visual_speed_floor_, visual_speed_slope_ * r_norm)", control)
        self.assertIn("range_known && terminal_speed_range_ > 0.0 && r_norm <= terminal_speed_range_,", control)
        self.assertIn("const bool launch_floor = scale_free && !leso.active;", control)
        # every other range comparison goes through the gate, infinite while the range is unknown
        # the two direct comparisons left: the imm_ukf backend's dither range gate (behind
        # !scale_free) and the leso backend's floor gate (behind range_known, on the same line)
        comparisons = sorted(set(re.findall(r"\br_norm\s*[<>]=?\s*[A-Za-z_][A-Za-z_0-9]*", control)))
        self.assertEqual(comparisons, ["r_norm <= terminal_speed_range_", "r_norm > dither_min_range_"],
                         f"range comparisons must read r_gate / r_gate_formed, not r_norm: {comparisons}")
        for gated in ("r_gate < terminal_arrival_range_", "r_gate < terminal_tilt_range_", "r_gate < 15.0",
                      "r_gate > 15.0", "r_gate < K_apn_max_range_"):
            self.assertIn(gated, control, gated)
        self.assertIn("const double r_gate = range_known ? r_norm : std::numeric_limits<double>::infinity();", control)
        self.assertIn("(range_known ? r_norm : 0.0) * ydot_ema_", control)
        self.assertIn("const double v_perp = range_known ? std::abs(r_norm * los_rate) : 0.0;", control)
        self.assertIn("} else if (!range_known) {\n            has_rn_ema_ = false;", control)
        declared_default = as_number(declared()["controller.terminal_speed_range"][1])
        member = re.search(r"double terminal_speed_range_ = ([0-9.]+);", control)
        self.assertEqual(as_number(member.group(1)), declared_default,
                         "controller.terminal_speed_range: the controller's default is the node's declared one")

    def test_the_debug_array_layout_is_shared_with_the_recorder(self):
        node = strip_comments(NODE_CPP.read_text())
        count = re.search(r"constexpr size_t kLesoDebugValues = (\d+);", node)
        self.assertIsNotNone(count, "kLesoDebugValues")
        recorder = strip_comments(self.RECORDER.read_text())
        header = re.search(r'"leso": \["t_wall", "t_mono"\] \+ \[f"d\{i\}" for i in range\((\d+)\)\]', recorder)
        self.assertIsNotNone(header, 'the recorder\'s leso.csv header')
        self.assertEqual(int(header.group(1)), int(count.group(1)),
                         "the recorder names the debug array by position: it must list every value")
        # the documented layout names the last index
        layout = NODE_CPP.read_text()
        self.assertIn(f"-> kLesoDebugValues ({count.group(1)}) values", layout)
        self.assertIn(f"  {int(count.group(1)) - 1} ", layout, "the layout comment must describe the last value")

    def test_the_closing_speed_basis_belongs_to_this_mission(self):
        """The ownship closing speed handed to the observer is the own velocity on the sight line
        of the previous control tick (the two-pass basis). A mission's first step has no previous
        tick: it takes the guidance bearing of that tick, never the members an earlier mission of
        the same process left in leso_prev_az_ / leso_prev_el_ (the node stays alive between
        missions on the vehicle; each simulator flight is a new process, so no flight shows it -
        and the members' initial (0, 0) is the world x-axis, not the target). The step's own time
        stamp, reset with the stack, is what tells the first step."""
        timer = strip_comments(self.function_text("control_timer_callback"))
        self.assertRegex(timer, r"const bool first_leso_step = !\(last_leso_step_t_ > 0\.0\);")
        self.assertRegex(timer, r"const double basis_az = first_leso_step \? az_guid : leso_prev_az_;")
        self.assertRegex(timer, r"const double basis_el = first_leso_step \? el_guid : leso_prev_el_;")
        self.assertRegex(timer, r"own_vel_now\.dot\(leso::losRAz\(basis_az, basis_el\)\)")
        for member in ("leso_prev_az_", "leso_prev_el_"):
            uses = [line.strip() for line in timer.splitlines() if member in line]
            self.assertEqual(len(uses), 2, f"{member}: one guarded read and one write per step")
            self.assertTrue(all(u.startswith(("const double basis_", member + " = lout.")) for u in uses),
                             f"{member}: read only through the first-step guard: {uses}")
        # the flag is taken before the step stamps the tick, and the members are written in their pair
        self.assertLess(timer.index("const bool first_leso_step ="), timer.index("last_leso_step_t_ = t_now;"))
        self.assertRegex(timer, r"leso_prev_az_ = lout\.lam_az;\s*leso_prev_el_ = lout\.lam_el;")
        # the stamp that marks the first step and the previous output the first step's bearing
        # could otherwise fall back on are both cleared with the stack at the mission start, and
        # the step alone writes the stamp
        launch = strip_comments(self.function_text("mission_launch_callback"))
        self.assertRegex(launch, r"leso_\.reset\([^;]*;\s*last_leso_step_t_ = -1\.0;\s*leso_dbg_ = leso::LesoOutput\(\);")
        self.assertEqual(timer.count("last_leso_step_t_ = "), 1, "the step alone stamps the tick")



if __name__ == "__main__":
    unittest.main()
