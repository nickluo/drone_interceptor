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
NODE_CPP = ROOT / "src" / "interceptor_node.cpp"
NODE_H = ROOT / "src" / "interceptor_node.h"
LESO_H = ROOT / "src" / "leso_guidance.h"
YAML = ROOT / "config" / "interceptor_params.yaml"
# The AirSim mission script, the profile its batches fly: the betaflight repository, a sibling of
# the workspace this package is checked out under (one level above it) - or, in a workspace that
# carries its own copy (a link beside src/), inside the workspace. The nearest ancestor directory
# that has it wins; the conventional place names the skip when none does.
_MISSION_SCRIPT_REL = Path("betaflight") / "src" / "test" / "sitl" / "airsim_intercept_mission.py"
_MISSION_CANDIDATES = [parent / _MISSION_SCRIPT_REL for parent in ROOT.parents]
MISSION_SCRIPT = next((candidate for candidate in _MISSION_CANDIDATES if candidate.is_file()),
                      _MISSION_CANDIDATES[2] if len(_MISSION_CANDIDATES) > 2 else _MISSION_CANDIDATES[0])
# The batch runner that launches that script and the node binary, in the same directory.
MISSION_BATCH = MISSION_SCRIPT.parent / "airsim_scenario_batch.py"
# The gimbal executor's profiles (apm_bridge, a sibling package under the workspace's src/): the
# executor's own limits the MISSION gimbal command must agree with. The nearest ancestor directory
# that has the bridge wins; the bridge pins skip when none does (a checkout without the bridge).
_BRIDGE_REL = Path("apm_bridge") / "parameters"
BRIDGE_PARAMETERS = next((parent / _BRIDGE_REL for parent in ROOT.parents if (parent / _BRIDGE_REL).is_dir()), None)
BRIDGE_PROFILES = ("custom_link_parameters.yaml", "sitl_parameters.yaml")
LAUNCH = ROOT / "launch" / "launch_interceptor.py"
CMAKE = ROOT / "CMakeLists.txt"
HARNESS_PROFILE = ROOT / "config" / "harness_params.yaml"
BENCH_PROFILE = ROOT / "config" / "bench_rig_params.yaml"
HARNESS_RUNNER = ROOT / "prototype" / "run_scenario.sh"
HARNESS_SIM = ROOT / "prototype" / "ros2_sim_node.py"
FAKE_BBOX_PUBLISHER = ROOT / "test" / "fake_bbox_publisher.py"
# Profile entries the check below does not require the node to declare: the ROS2 sim harness's
# plant (prototype/ros2_sim_node.py) reads drag_coeff from the harness profile; the node never did.
NOT_NODE_PARAMETERS = {"physics.drag_coeff"}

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
        params = doc["interceptor_node"]["ros__parameters"]
        # Documented consumers outside the node: the ROS2 sim harness's plant reads drag_coeff.
        harness_only = {"physics.drag_coeff"}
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
        header = NODE_H.read_text()
        controller = (ROOT / "src" / "advanced_hybrid_controller.h").read_text()
        self.assertIn("controller.standing_start", decl)
        self.assertEqual(decl["controller.standing_start"][0], "bool")
        self.assertEqual(as_number(decl["controller.standing_start"][1]), 0.0,
                         "off by default: a profile that omits the key keeps the former airborne law")
        self.assertIn('standing_start_ = this->get_parameter("controller.standing_start").as_bool();', node)
        self.assertRegex(header, r"bool\s+standing_start_ = false;")
        # the verdict: never on top of a ground launch
        self.assertEqual(node.count("const bool standing_start = standing_start_ && !ground_launch;"), 1,
                         "the verdict: a standing start only when the mission is not a ground launch")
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
        params = yaml.safe_load(YAML.read_text())["interceptor_node"]["ros__parameters"]
        self.assertEqual(list(params["launch"]), [*self.LAUNCH_BOOST, *self.LAUNCH_QUARANTINE],
                         "the boost's six keys, then the quarantine's five, in this order")
        self.assertEqual([k for k in params["controller"] if k.startswith("launch_")], [])
        # the frozen harness profile carries none of the five: a key it leaves out runs at the declared
        # 0, which is what keeps the ROS harness on the former law
        harness = yaml.safe_load(HARNESS_PROFILE.read_text())["interceptor_node"]["ros__parameters"]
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
        header = NODE_H.read_text()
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
        launch = doc["interceptor_node"]["ros__parameters"]["launch"]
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
        bench = yaml.safe_load((ROOT / "config" / "bench_rig_params.yaml").read_text())["interceptor_node"]["ros__parameters"]["launch"]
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
    # MISSION_ONLY keys - nine keys, plus the yaml's camera.intrinsics, which it pops (a write the
    # reader below counts). controller.v_des is the one tuning it still sets, per run
    # (--guidance-speed).
    MISSION_WRITES = {"imu_bias", "camera.width_px", "camera.height_px", "camera.fov_deg",
                      "camera.intrinsics",                    # popped: the yaml's would outrank fov_deg
                      "leso.aim_drop_m",
                      "controller.v_des",                   # --guidance-speed: the one tuning key, per run
                      "controller.axis_drag_coeff",         # the simulator plant's thrust-axis drag (not tuning)
                      *MISSION_ONLY}
    # Keys whose value in the profile is the REAL machine's and cannot equal the simulator's
    # (2026-12-07, the user's values): the mission must still write the simulator's own value for
    # each, so that the real one never reaches a simulator flight.
    REAL_MACHINE_ONLY = {
        "leso.aim_drop_m": "where the hit point sits below the box centre: 0.20 for the balloon the simulator scores "
                           "at its pawn origin (user, 2026-12-08: 0.1 for the real target)",
    }

    def test_profile_matches_airsim_mission(self):
        """The real machine and the AirSim simulator fly one set of control parameters
        (2026-12-07) - and since 2026-12-14 that is guaranteed by the mission script writing none
        of them: drone_interceptor's tuning is this file's and nothing else (user decision). The
        mission writes only the simulator's sensors (a bias-free IMU: imu_bias zeroed; the image
        it delivers: the camera), the simulator's balloon (leso.aim_drop_m) and what it decides
        per run (controller.v_des through --guidance-speed, the handover's standing start, the
        diagnostics topic). Until that day it rewrote the leso.* block, the gimbal window, the
        heading-rate limit and more from its own code, and this test had to compare the two copies."""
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
                         "each key the mission may write must be written by exactly one statement, and nothing else")
        params = dict(leaves(yaml.safe_load(YAML.read_text())
                             ["interceptor_node"]["ros__parameters"]))
        for name in self.REAL_MACHINE_ONLY:
            self.assertIn(name, mission, f"{name}: the AirSim mission no longer writes the simulator's value - "
                                         "a simulator flight would take the real machine's from the profile")
        self.assertEqual(set(mission), self.MISSION_WRITES,
                         "the mission must write exactly the simulator's values and nothing else: the "
                         "tuning belongs in this file (or --param for a per-run change)")
        # the tuning this file carries is what a simulator flight flies: leso, the gimbal window,
        # the heading-rate limit, the speed caps
        for name in ("leso.wo", "leso.N", "gimbal.gimbal_window_min_deg", "controller.max_yaw_rate",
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
                                 ["interceptor_node"]["ros__parameters"]))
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
        self.assertEqual(profile_of("put('leso', 'aim_drop_m', SIM)"), {"leso.aim_drop_m": 1.3})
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
        """controller.visual_speed_slope (2026-12-08) is the image cap per metre of range
        ((m/s)/m): max(controller.visual_speed_floor, slope x range), applied by the controller
        while the range is known. The node hands the slope and the floor straight to the
        controller's set_scale_free_speed_laws (with the quarantine ceiling and the terminal
        range), so one tuning serves the simulator and the real machine whatever the focal
        length or the target's width. Nothing derives a per-pixel gain any more: no
        image_speed_gain_px in the node, no controller.visual_speed_gain in a profile."""
        params = dict(leaves(yaml.safe_load(YAML.read_text())
                             ["interceptor_node"]["ros__parameters"]))
        slope = params["controller.visual_speed_slope"]
        self.assertGreater(slope, 0.0, "the image cap is given as a slope")
        self.assertGreaterEqual(params["controller.visual_speed_floor"], 0.0, "the cap's floor (m/s)")
        # the node forwards the profile's four values unchanged, once, and they are the only
        # source of the controller's members
        node = strip_comments(NODE_CPP.read_text())
        forwarding = ('const double slope = this->get_parameter("controller.visual_speed_slope").as_double();\n'
                      '        const double visual_floor = this->get_parameter("controller.visual_speed_floor").as_double();\n'
                      '        const double launch_ceiling = this->get_parameter("controller.quarantine_speed_ceiling").as_double();\n'
                      '        const double terminal_range = this->get_parameter("controller.terminal_speed_range").as_double();')
        self.assertEqual(node.count(forwarding), 1, "the four speed-law values must be read together, once")
        self.assertEqual(node.count("controller_->set_scale_free_speed_laws(slope, visual_floor, launch_ceiling, terminal_range);"),
                         1, "the slope and the floor must reach the controller through set_scale_free_speed_laws")
        self.assertEqual(node.count("set_visual_speed_gain("), 0, "the per-pixel gain setter is retired")
        control = strip_comments(self.CONTROLLER_H.read_text())
        cap = ("if (range_known && visual_speed_slope_ > 0.0) {\n"
               "            v_des_eff = std::min(v_des_eff, std::max(visual_speed_floor_, visual_speed_slope_ * r_norm));\n"
               "        }")
        self.assertEqual(control.count(cap), 1, "the image cap: slope x range over its floor, while the range is known")
        self.assertEqual(control.count("visual_speed_slope_ * r_norm"), 1, "the slope is applied to the range alone")
        self.assertEqual(control.count("visual_speed_slope_ = visual_speed_slope;"), 1, "one writer: set_scale_free_speed_laws")
        self.assertEqual(control.count("visual_speed_floor_ = visual_speed_floor;"), 1, "one writer: set_scale_free_speed_laws")
        # nothing derives a per-pixel gain from the camera or a width
        for gone in ("image_speed_gain_px", "visual_speed_gain"):
            self.assertNotIn(gone, node, f"{gone} is retired in the node")
            self.assertNotIn(gone, control, f"{gone} is retired in the controller")
        for path in (YAML, HARNESS_PROFILE, BENCH_PROFILE):
            keys = set(flatten(yaml.safe_load(path.read_text())["interceptor_node"]["ros__parameters"]))
            self.assertNotIn("controller.visual_speed_gain", keys, f"{path.name}: the per-pixel gain is retired")
        if MISSION_SCRIPT.is_file():
            mission = mission_profile(MISSION_SCRIPT.read_text())
            self.assertNotIn("controller.visual_speed_slope", mission,
                             "the slope is this file's: the AirSim mission does not write it")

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
        was before the real machine's values went into config/interceptor_params.yaml
        (2026-12-07): a bias-free imu_bias, the simulator camera, and the values its scenarios
        were tuned on. Nothing of the real machine's profile reaches it - neither by following
        that file nor through an edit here."""
        frozen = dict(leaves(yaml.safe_load(HARNESS_PROFILE.read_text())
                             ["interceptor_node"]["ros__parameters"]))
        decl = declared()
        self.assertEqual(sorted(key for key in frozen if key not in decl and key not in NOT_NODE_PARAMETERS),
                         [], "harness profile keys the node never declares (silently ignored)")
        self.assertEqual(frozen["imu_bias"], [0.0, 0.0, 0.0], "the harness IMU is bias-free")
        self.assertEqual({key: frozen["camera." + key] for key in ("width_px", "height_px", "fov_deg")},
                         {"width_px": 1536, "height_px": 960, "fov_deg": 72.0}, "the simulator camera")
        former = {"controller.v_des": 20.0, "controller.max_yaw_rate": 0.0,
                  "controller.terminal_speed_los_rate_threshold": 0.15, "controller.visual_speed_floor": 2.6,
                  "leso.yaw_ff_tau": 0.05}
        for name, value in former.items():
            self.assertEqual(frozen.get(name), value, f"{name}: the harness profile was edited")
        # the observer's former values are the node's declared defaults (a key the file leaves out
        # runs at them); they are compared through the same parser the node's tests use
        for name, value in frozen.items():
            if not name.startswith("leso.") or name in former:
                continue
            kind, default = decl[name]
            want = default.strip() == "true" if kind == "bool" else float(default.rstrip("f"))
            self.assertEqual(value, want, f"{name}: the harness profile was edited")
        real = dict(leaves(yaml.safe_load(YAML.read_text())
                           ["interceptor_node"]["ros__parameters"]))
        for name in [*self.REAL_MACHINE_ONLY, "imu_bias", "controller.visual_speed_slope"]:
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

    def test_harness_reads_the_profile_key_the_profiles_use(self):
        """ros2_sim_node.py reads the node's parameters out of the profile file under one top-level
        key, the way the launch file does. Every profile carries them under `interceptor_node:`
        (until 2026-12-28 `interceptor_node_relative_imm_ukf:`). A harness still reading a former
        key finds no parameters at all and says nothing: it then simulates its own built-in camera,
        gravity and drag against the node's - which is what the shared tree's harness did for an
        afternoon after the profile was renamed and the harness was not (found by the acceptance
        review of 2026-12-28)."""
        sim = HARNESS_SIM.read_text()
        keys = re.findall(r"doc\.get\('([A-Za-z0-9_]+)',\s*\{\}\)\.get\('ros__parameters'", sim)
        self.assertEqual(len(keys), 1, "the harness must read the node's parameters under exactly one key")
        for profile in (YAML, HARNESS_PROFILE, BENCH_PROFILE):
            self.assertIn(keys[0], yaml.safe_load(profile.read_text()),
                          f"{profile.name}: the harness reads {keys[0]}, the profile does not carry it")
        # what goes wrong when it does not: the harness builds its image model and its plant from
        # what it read and falls back to hard-coded values (another camera, gravity and drag)
        self.assertIn("_CFG = _load_yaml_config()", sim)
        for name in ("G = _CFG.get('physics', {}).get('g',", "DRAG_COEFF = _CFG.get('physics', {}).get('drag_coeff',",
                     "CAM_WIDTH_PX = int(_CFG.get('camera', {}).get('width_px',"):
            self.assertIn(name, sim, "the harness's model must be built from the profile it read")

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
        self.assertEqual(launch_args("rig_pitch_sweep")[1],
                         "physics.max_tilt_deg=95.0,physics.max_tilt_terminal_deg=95.0,controller.a_lat_tilt_start_deg=50.0")
        profile, extra, rest = launch_args("orbit_5", ["extra_params:=controller.K_fwd=2.5"])
        self.assertEqual((extra, rest), ("controller.K_fwd=2.5", []))
        # a scenario that adds its own token no longer swallows the caller's; the caller's wins
        profile, extra, rest = launch_args(
            "rig_90_sweep", ["extra_params:=controller.K_fwd=2.5,physics.max_tilt_deg=60.0"])
        items = extra.split(",")
        self.assertLess(items.index("physics.max_tilt_deg=95.0"), items.index("physics.max_tilt_deg=60.0"))
        self.assertIn("controller.K_fwd=2.5", items)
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
        camera = yaml.safe_load(YAML.read_text())["interceptor_node"]["ros__parameters"]["camera"]
        for option, key in (("--image-width", "width_px"), ("--image-height", "height_px")):
            match = re.search(r'"%s", type=int, default=(\d+)' % re.escape(option), source)
            self.assertIsNotNone(match, f"{option} is no longer declared with an int default")
            self.assertEqual(int(match.group(1)), camera[key],
                             f"{option}: the publisher's default must be the profile's camera.{key}")

    # ---- the guidance's relative state is scale-free (2026-12-21) ---------------------------------
    #
    # The published command and the capture / dropout decisions must not depend on a target
    # width, on a box size in pixels, or on any estimator state. What guards it: the stack has
    # no width at all; the node builds the guidance's view of the target in one marked block (the
    # observer's two angles at the scale-free range; before that the measured sight line), and
    # after that block nothing the control timer hands on reads another relative state; the
    # controller has one range law, keyed on LesoInput::range_valid.
    GUIDANCE_BEGIN = "// [guidance-state:begin]"
    GUIDANCE_END = "// [guidance-state:end]"
    CONTROLLER_H = ROOT / "src" / "advanced_hybrid_controller.h"
    GUIDANCE_LIMITS_H = ROOT / "src" / "guidance_limits.h"
    RECORDER = ROOT / "tools" / "airsim_diag" / "recorder.py"

    def function_text(self, name):
        """The definition of InterceptorNode::<name> in the node's .cpp."""
        text = NODE_CPP.read_text()
        start = text.index(f"\nvoid InterceptorNode::{name}(")
        end = text.find("\nvoid InterceptorNode::", start + 1)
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
        self.assertIn("updateRange(t_now, dt, eta, vc_own, quarantined);", stack)
        self.assertIn("if (range_measured_) {", stack)
        self.assertEqual(stack.count("range_valid_ = true;"), 1, "the range becomes valid in the measurement branch alone")
        self.assertEqual(stack.count("range_valid_ = false;"), 1, "the range is dropped in reset alone")
        for gone in ("range_formed_", "range_trusted_"):
            self.assertNotIn(gone, stack, f"{gone} is retired: one flag decides")
        self.assertIn("const double vc = (std::isfinite(vc_own) && vc_own > 0.0) ? vc_own : 0.0;", stack)
        self.assertIn("range_raw_ = vc / eta;", stack)

    def test_the_guidance_state_block_is_the_guidance_s_only_source(self):
        """The control timer builds the guidance's relative vector in one marked block: the
        observer's output (leso_dbg_: its two angles and its scale-free range, or
        leso::kRangeUnknown while none is formed), before the observer's first output the
        measured sight line carried over the box latency at its measured rates, and without a
        box the radar cache's sight line. Everything the timer hands on - the controller, the
        capture and the coast decisions - reads that vector through the block's names, and no
        estimator state exists anywhere in the node (the relative IMM-UKF is gone)."""
        raw = self.function_text("control_timer_callback")
        for mark in (self.GUIDANCE_BEGIN, self.GUIDANCE_END):
            self.assertEqual(raw.count(mark), 1, f"control_timer_callback must carry {mark} exactly once")
        self.assertLess(raw.index(self.GUIDANCE_BEGIN), raw.index(self.GUIDANCE_END))
        timer = strip_comments(raw)
        block = strip_comments(raw[raw.index(self.GUIDANCE_BEGIN):raw.index(self.GUIDANCE_END)])
        # the block reads the observer's previous output and nothing else
        self.assertIn("lout = leso_dbg_;", block, "the block reads the observer's output")
        self.assertIn("const bool range_valid_guid = lout.range_valid;", block)
        self.assertIn("const double range_guid = range_valid_guid ? lout.range_sf : leso::kRangeUnknown;", block,
                      "the range is the scale-free one as it is (0 while it is clamped there), or the sentinel "
                      "while none is formed")
        self.assertIn("const bool range_known_ctrl = range_valid_guid && range_guid > 0.0;", block)
        self.assertIn("const Eigen::Vector3d r_ctrl = range_known_ctrl ? r_guid "
                      ": leso::kRangeUnknown * leso::losRAz(az_guid, el_guid);", block)
        # the bearing, in its three branches: the radar cache's sight line (the cache's own
        # values stand), the observer's state, or the measured sight line carried at its rates
        # over the box latency (the launch quarantine)
        self.assertIn("double az_guid = cache.los_az_world, el_guid = cache.los_el;", block,
                      "the radar cache's sight line: the cache's values stand when there is neither")
        self.assertIn("if (lout.valid) {\n        az_guid = lout.lam_az;\n        el_guid = lout.lam_el;", block,
                      "the observer's state is the bearing once it has an output")
        self.assertIn("} else if (cache.has_bbox) {", block, "a box: the measured sight line, carried")
        self.assertIn("az_guid = wrapAngle(cache.los_az_world + cache.los_rate * delay);", block)
        self.assertIn("el_guid = cache.los_el + cache.los_el_rate * delay;", block)
        self.assertIn("const int bearing_source = lout.valid ? 1 : 0;", block)
        # ...and the relative vector and the brake's closing speed come from them
        self.assertIn("const Eigen::Vector3d r_guid = range_guid * leso::losRAz(az_guid, el_guid);", block,
                      "the relative vector: the bearing at the scale-free range")
        self.assertIn("const double closing_guid = std::max(lout.vc_own, 0.0);", block,
                      "the closing speed that seeds the brake is the ownship one")
        # no estimator state anywhere in the node's code: the block is the only source
        node = strip_comments(NODE_CPP.read_text())
        for token in ("cache.r_est", "cache.v_est", "estimator_", "imm_ukf"):
            self.assertNotIn(token, node, f"{token} is retired: the guidance's relative vector comes from the block alone")
        self.assertEqual(timer.count("Eigen::Vector3d r_guid = "), 1, "r_guid is built in the block alone")
        self.assertEqual(timer.count("Eigen::Vector3d r_ctrl = "), 1, "r_ctrl is built in the block alone")
        # what the controller is given: the block's names, and the range flag - no second
        # relative vector, no box size
        call = re.search(r"(?s)controller_->compute_control\((.*?)\);", timer)
        self.assertIsNotNone(call, "the compute_control call")
        arguments = call.group(1)
        for name in ("los_az,", "r_ctrl,", "el_guid,", "leso_in,"):
            self.assertIn(name, arguments, f"compute_control is no longer given {name}")
        self.assertLess(arguments.index("r_ctrl,"), arguments.index("el_guid,"))
        for gone in ("v_guid", "r_guid", "cache.bbox_size"):
            self.assertNotIn(gone, arguments, f"compute_control is no longer given {gone}")
        self.assertIn("leso_in.range_valid = range_known_ctrl;", timer)
        # written once, and nothing rewrites it before the controller reads it
        self.assertEqual(timer.count("leso_in.range_valid"), 1, "the controller's range flag is written once")
        self.assertLess(timer.index("leso_in.range_valid = range_known_ctrl;"),
                        timer.index("controller_->compute_control("))
        # the decisions of the timer: range and closing speed through the block's names
        self.assertIn("min_range_seen_ = std::min(min_range_seen_, range_guid);", timer)
        self.assertIn("(range_guid < capture_range ||", timer)
        self.assertIn("const double v_seed = closing_guid;", timer)
        self.assertIn("last_good_range_ = range_guid;", timer)
        self.assertIn("const bool overshot = std::abs(los_az) > (M_PI / 2.0);", timer)
        self.assertIn("const double los_az = wrapAngle(az_guid - az_bore);", timer)
        # the observer is stepped without a width: the time, the step, the ownship accel, the
        # cruise speed and the ownship closing speed
        self.assertRegex(timer, r"(?s)leso_\.step\(\s*t_now, dt_leso, a_world_now,\s*this->get_parameter\(\"controller\.v_des\"\)\.as_double\(\), vc_own\);")

    def test_a_zero_scale_free_range_is_a_capture_not_a_controller_input(self):
        """The observer clamps its scale-free range at 0 while it stays valid (the ownship has
        closed past where the target was estimated). The node's own range-keyed rules keep that
        value: a zero range is below controller.capture_range, so the capture latch takes it, the
        reopen detector and the coast's last good range read it, as they always did. The controller
        alone is not handed it - its terminal arrival law divides by the range and throws on a zero
        when its forward-speed input exceeds 1 m/s (test/controller_scale_free_test.cpp, section 8),
        which ended the pre-change node in three of 69 ROS-harness runs and the node of 2026-12-28
        on radar_reintercept: the controller gets the range while it is positive and kRangeUnknown
        along the sight line otherwise.

        With radar.enable false the rule never changes a command: a valid cache implies
        had_terminal_attempt_ (the camera-only path arms the capture on the first frame), so the
        capture latch takes a zero range on that tick, before the controller is called. A zero range
        reaches the controller only with the radar relay on, in the two states in which no capture
        can latch: before the visual handover (a radar fix has opened the vision gate and
        radar-validated boxes feed the observer) and on a re-intercept (which clears
        had_terminal_attempt_). There the controller now runs its no-range law instead of throwing.

        The first form of the rule (2026-12-28) also took the zero range from the capture latch;
        the pre-change node latches a capture there (it did so in the simulator the same morning),
        so the rule must stay on the controller's side of the block."""
        timer = strip_comments(self.function_text("control_timer_callback"))
        # the range as it is: valid whenever the observer says so, zero included
        self.assertIn("const bool range_valid_guid = lout.range_valid;", timer)
        self.assertIn("const double range_guid = range_valid_guid ? lout.range_sf : leso::kRangeUnknown;", timer)
        # the rule reads the magnitude, not only the flag, and excludes exactly zero
        self.assertIn("const bool range_known_ctrl = range_valid_guid && range_guid > 0.0;", timer)
        self.assertEqual(timer.count("range_known_ctrl"), 3,
                         "range_known_ctrl: its definition, r_ctrl, and the flag given to the controller - nothing else")
        self.assertEqual(timer.count("r_ctrl"), 3,
                         "r_ctrl: its definition, the controller call, and debug slots 31..33 - nothing else")
        # every range-keyed rule of the node reads the range as it is
        for rule in ("min_range_seen_ = std::min(min_range_seen_, range_guid);",
                     "? terminal_vision_range_grown(min_vision_range_, range_guid, cache.bbox_size,",
                     "cache.valid && range_guid > min_vision_range_ + 8.0;",
                     "(range_guid < capture_range ||",
                     "last_good_range_ = range_guid;"):
            self.assertIn(rule, timer, "a rule of the node's own must read the range as it is")
        self.assertLess(timer.index("(range_guid < capture_range ||"), timer.index("controller_->compute_control("),
                        "the capture latch runs before the controller is called")
        # the closed-loop test restates the same two lines (the restatement is what the golden
        # tables and the differential fuzz run)
        chain = strip_comments((ROOT / "test" / "guidance_chain_test.cpp").read_text())
        self.assertIn("const bool range_known_ctrl = range_valid_guid && range_guid > 0.0;", chain)
        self.assertIn("in.range_valid = range_known_ctrl;", chain)
        self.assertIn("cmd.r = r_ctrl;", chain)
        self.assertIn("if (range_guid < 0.5)", chain, "the restated capture latch reads the range as it is")

    def test_the_fly_through_detector_anchors_on_a_grown_box(self):
        """The node's fly-through capture arms on min_vision_range_ < 15 m. No width turns pixels
        into a range, so the anchor is the box's growth over the last second (a ratio: no width) -
        not the scale-free range alone, which dips when the tracker's box steps - and only while
        a range is in hand; the reopen must last kReopenHoldS (the scale-free range jumps near a
        pass). Both are unconditional: there is one guidance."""
        timer = strip_comments(self.function_text("control_timer_callback"))
        limits = strip_comments(self.GUIDANCE_LIMITS_H.read_text())
        self.assertIn("bool range_reopened = has_frozen_cmd_ && min_vision_range_ < 15.0 &&", timer)
        self.assertIn("range_reopened = reopen_persisted(range_reopened, now.seconds(), reopen_since_);", timer,
                      "the reopen must be persisted on every tick")
        lines = [line.strip() for line in timer.splitlines() if "reopen_persisted(" in line]
        self.assertEqual(lines, ["range_reopened = reopen_persisted(range_reopened, now.seconds(), reopen_since_);"],
                         "one call, a statement of its own: behind no flag")
        self.assertNotIn("if (leso_backend_)", timer, "there is one guidance: no backend flag")
        self.assertIn("inline constexpr double kReopenHoldS = 0.4;", limits)
        self.assertRegex(timer, r"min_vision_range_ = range_valid_guid\s*\? terminal_vision_range_grown\(min_vision_range_, range_guid, cache\.bbox_size,\s*bbox_one_second_ago\(now\.seconds\(\)\)\)\s*: min_vision_range_;",
                         "the anchor advances on a grown box at a known range alone")
        self.assertNotIn("? std::min(min_vision_range_, range_guid)", timer,
                         "the scale-free range alone must not anchor the fly-through detector")
        self.assertNotIn("terminal_vision_range_minimum(", timer, "the pixel-size minimum is retired")
        self.assertNotIn("terminal_vision_range_minimum", limits, "the pixel-size minimum is retired")
        # the box is remembered per frame, and the memory is cleared where the anchor is
        self.assertIn("if (cache.update_time != bbox_history_stamp_) {", timer)
        self.assertIn("bbox_history_size_[bbox_history_head_] = cache.bbox_size;", timer,
                      "the remembered size is the box's width (px)")
        node = strip_comments(NODE_CPP.read_text())
        self.assertGreaterEqual(node.count("bbox_history_n_ = 0;"), 2, "cleared where min_vision_range_ is (both resets)")
        self.assertGreaterEqual(node.count("min_vision_range_ = 1e9;"), node.count("bbox_history_n_ = 0;"))
        self.assertGreaterEqual(node.count("reopen_since_ = -1.0;"), 2, "cleared where min_vision_range_ is (both resets)")
        self.assertIn("inline constexpr double kTerminalBoxGrowth = 1.8;", limits)
        self.assertIn("bbox_now >= kTerminalBoxGrowth * bbox_one_second_ago;", limits)
        header = strip_comments(NODE_H.read_text())
        self.assertIn("double bbox_one_second_ago(double t_now) const;", header)

    def test_the_observer_is_fed_the_measured_sight_line(self):
        """The observer's measurement is the measured sight line (pixel + matched camera pose,
        pixelToLosNav), aimed leso.aim_drop_m below the box centre at the scale-free range; its
        call takes no focal length (the per-pixel gain that consumed one is gone)."""
        bbox = strip_comments(self.function_text("bbox_callback"))
        self.assertNotIn("leso_use_est_los_", bbox)
        self.assertNotIn("r_est(2) -= leso_aim_drop_", bbox,
                         "the aim offset must not be applied to a width-scaled vector")
        self.assertRegex(bbox, r"leso_\.visionUpdate\(\s*lam_az_feed,\s*lam_el_feed,\s*s,\s*t_now,\s*t_state,\s*msg->bbox\.size_y,\s*leso_reinit_pending_\)")
        call = bbox[bbox.index("leso_.visionUpdate("):]
        self.assertNotIn("cam_f", call[:call.index(");")], "visionUpdate takes no focal length")
        self.assertIn("pixelToLosNav(u, v, cam_fx_, cam_fy_, R_b2n, R_b2c_)", bbox,
                      "the measured sight line is built by guidance_limits.h's pixelToLosNav")
        # ...aimed below the box centre on the measured sight line at the scale-free range
        self.assertIn("Eigen::Vector3d aimed = leso::losRAz(los_az_world, los_el) * leso_.rangeSf();", bbox)
        self.assertIn("aimed(2) -= leso_aim_drop_;", bbox)
        self.assertIn("lam_az_feed = std::atan2(aimed(1), aimed(0));", bbox)
        # a frame without a box: the measured sight line carried at its measured rates (the
        # launch quarantine reads it), and those rates are not fed by such frames
        self.assertIn("los_az_world = leso_raw_az_ + los_rate_ema_ * age;", bbox)
        self.assertIn("const bool measured_frame = bbox_ok;", bbox)
        self.assertIn("if (has_prev_los_ && measured_frame) {", bbox)
        for gone in ("use_estimator_los", "leso_use_est_los_"):
            self.assertNotIn(gone, strip_comments(NODE_CPP.read_text()), f"{gone} is retired")
            self.assertNotIn(gone, strip_comments(NODE_H.read_text()), f"{gone} is retired")

    # What the reduction to the leso guidance (2026-12-28) removed from the node, the controller,
    # guidance_limits.h and leso_guidance.h: the relative IMM-UKF estimator and the imm_ukf
    # guidance backend over it, the legacy size-Kalman expansion filter (leso::EtaFilter), the
    # width prior and the pixel gates. With comments stripped, none of their names may survive.
    RETIRED_CODE_TOKENS = ("estimator_", "RelativeIMMUKF", "relative_imm_ukf", "imm_ukf", "leso_backend_",
                           "guidance.backend", "w_guess", "freeze_width", "smooth_rel_vel",
                           "target_axial_feedforward", "dither", "terminal_vision_range_minimum",
                           "image_speed_gain_px", "bounded_target_axial_speed",
                           "EtaFilter", "EtaConfig", "eta_estimator", "eta_legacy", "eta_gain_cap", "sigma_px")

    def test_the_node_has_no_estimator(self):
        """The relative IMM-UKF estimator, the imm_ukf backend and the legacy size-Kalman
        expansion filter are gone: none of their names survives in the code of the node, the
        controller, guidance_limits.h or leso_guidance.h (comments may recall them), and
        src/relative_imm_ukf.h no longer exists."""
        self.assertFalse((ROOT / "src" / "relative_imm_ukf.h").exists(), "the estimator's header is gone")
        self.assertEqual(sorted(p.name for p in (ROOT / "src").glob("*.h")),
                         ["advanced_hybrid_controller.h", "attitude_increment_inserter.h", "camera_pose_history.h",
                          "gimbal_command.h", "guidance_limits.h", "imu_strapdown.h", "interceptor_node.h",
                          "leso_guidance.h", "utils.h"],
                         "the headers of src/: no estimator, the node under its new name")
        self.assertEqual(sorted(p.name for p in (ROOT / "src").glob("*.cpp")), ["interceptor_node.cpp"],
                         "the node's .cpp under its new name")
        for path in (NODE_CPP, NODE_H, self.CONTROLLER_H, self.GUIDANCE_LIMITS_H, LESO_H):
            code = strip_comments(path.read_text())
            for token in self.RETIRED_CODE_TOKENS:
                self.assertNotIn(token, code, f"{path.name}: {token} is retired (the estimator, the imm_ukf backend, the size filter)")
        # the profile key of the backend switch is declared by nothing and read nowhere
        self.assertEqual([name for name in declared() if name in self.REMOVED_PARAMETERS], [],
                         "the node declares a removed parameter")

    def test_the_observer_s_parameters(self):
        """The observer stack's range-law parameters and the profile's speed laws on the scale-free
        range: the closing-speed ceiling while no range is in hand, and the range inside which the
        terminal speed floor may engage (in place of the retired pixel threshold)."""
        decl = declared()
        profile = dict(leaves(yaml.safe_load(YAML.read_text())
                              ["interceptor_node"]["ros__parameters"]))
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

    def test_the_controller_has_one_range_law(self):
        """The controller's range-keyed laws read one flag, LesoInput::range_valid (a scale-free
        range is in hand), and one relative vector - the one the node's guidance-state block
        built. The imm_ukf backend's pixel gates, its dither and its own range are gone, and
        compute_control takes no second relative state (no target velocity, no radar flags)."""
        control = strip_comments(self.CONTROLLER_H.read_text())
        self.assertIn("const bool range_known = leso.range_valid;", control, "one flag decides whether the range is in hand")
        self.assertNotIn("range_formed", control, "no second flag")
        # the flag defaults to "no range": a caller that sets nothing runs the launch-phase law
        self.assertRegex(control, r"(?s)struct\s+LesoInput\s*\{.*?bool\s+range_valid\s*=\s*false;")
        # (the setter of the one range law's values, set_scale_free_speed_laws, keeps the words in its name)
        code = control.replace("set_scale_free_speed_laws", "")
        for gone in ("scale_free", "visual_speed_gain_", "terminal_speed_bbox_threshold_", "dither_", "bbox_size",
                     "motion_gate_factor_"):
            self.assertNotIn(gone, code, f"{gone} is retired in the controller")
        # compute_control's parameter list: no v_est, no target speed, no radar flags
        signature = re.search(r"(?s)std::vector<double> compute_control\((.*?)\)\s*\{", control)
        self.assertIsNotNone(signature, "compute_control")
        for gone in ("v_est", "target_speed", "radar_owns_guidance", "radar_close_range"):
            self.assertNotIn(gone, signature.group(1), f"compute_control no longer takes {gone}")
        self.assertIn("const LesoInput& leso", signature.group(1))
        # the image cap: slope x range over its floor, while the range is known (the cap of
        # test_image_speed_cap_is_camera_and_target_independent)
        cap = ("if (range_known && visual_speed_slope_ > 0.0) {\n"
               "            v_des_eff = std::min(v_des_eff, std::max(visual_speed_floor_, visual_speed_slope_ * r_norm));\n"
               "        }")
        self.assertEqual(control.count(cap), 1, "the image cap and its guard")
        # the bearing-rate law while the observer is inactive: the quarantine constant, or the
        # observer's navigation constant for a from-rest mission - and no schedule on the range
        self.assertIn("double N_eff = kQuarantineN;", control)
        self.assertIn("static constexpr double kQuarantineN = 2.0;", control)
        self.assertIn("N_eff = (leso.pn_n > 0.0) ? leso.pn_n : N_eff;", control)
        self.assertEqual(len(re.findall(r"\bN_eff\s*=(?!=)", control)), 2,
                         "N_eff has two writers: the quarantine constant and the observer's navigation constant")
        # the constructor's parameter list has no navigation constant and no brake range
        constructor = control[control.index("AdvancedHybridController(double K_att_val"):]
        constructor = constructor[:constructor.index("terminal_tilt_range)")]
        for gone in ("N_val", "terminal_brake_range"):
            self.assertNotIn(gone, constructor, f"the constructor no longer takes {gone}")
        # the one range law's parts
        self.assertIn("if (range_known) {\n            v_des_eff = std::min(v_des_eff, turn_radius_cap_factor_", control)
        self.assertIn("} else if (quarantine_speed_ceiling_ > 0.0) {", control)
        self.assertIn("v_des_eff = std::min(v_des_eff, quarantine_speed_ceiling_);", control)
        self.assertIn("range_known && terminal_speed_range_ > 0.0 && r_norm <= terminal_speed_range_,", control)
        self.assertIn("const bool launch_floor = !leso.active;", control)
        # every other range comparison goes through the gate, infinite while the range is unknown
        # (the one direct comparison left is the terminal floor's gate, behind range_known on the same line)
        comparisons = sorted(set(re.findall(r"\br_norm\s*[<>]=?\s*[A-Za-z_][A-Za-z_0-9]*", control)))
        self.assertEqual(comparisons, ["r_norm <= terminal_speed_range_"],
                         f"range comparisons must read r_gate, not r_norm: {comparisons}")
        for gated in ("r_gate < terminal_arrival_range_", "r_gate < terminal_tilt_range_", "r_gate < 15.0",
                      "r_gate < K_apn_max_range_"):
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

    def test_the_debug_array_keeps_the_positions_of_retired_values(self):
        """Slots 34..40 (until 2026-12-28 the IMM-UKF estimator's relative velocity, acceleration
        and width) and slot 75 (its size Kalman filter's expansion) are published as NaN in
        place: the recorder names the values by position, so a retired value keeps its slot
        instead of shifting everything after it."""
        node = strip_comments(NODE_CPP.read_text())
        publish = node[node.index("if (leso_debug_pub_) {"):node.index("leso_debug_pub_->publish(std::move(d));")]
        self.assertIn("for (int i = 0; i < 3; ++i) put(r_ctrl(i));\n"
                      "        for (int i = 3; i < 10; ++i) put(std::numeric_limits<double>::quiet_NaN());",
                      publish, "slots 31..33 carry the relative vector the controller was given, 34..40 NaN")
        self.assertIn("const double nan = std::numeric_limits<double>::quiet_NaN();\n"
                      "            put(leso_dbg_.valid ? leso_dbg_.eta_meas : nan); put(nan);",
                      publish, "slot 74 is the measured expansion, slot 75 NaN")
        self.assertEqual(publish.count("for (int i = 3; i < 10; ++i) put(std::numeric_limits<double>::quiet_NaN());"), 1,
                         "the seven NaN of slots 34..40 are put once")
        self.assertIn("-> kLesoDebugValues (90) values", NODE_CPP.read_text(), "the layout comment: the count did not change")

    # ---- the reduction to the leso guidance (2026-12-28) ------------------------------------------
    #
    # Parameters of the relative IMM-UKF estimator, of the imm_ukf guidance backend and of the
    # legacy size-Kalman expansion filter: the node declares none of them, and no profile may carry
    # one (a yaml key the node does not declare is dropped silently). physics.drag_coeff (which the
    # node never declared) is NOT among them: it stays in config/harness_params.yaml alone, where
    # the ROS2 sim harness's plant (prototype/ros2_sim_node.py) reads it.
    REMOVED_PARAMETERS = frozenset({
        "guidance.backend",
        "estimation.w_guess", "estimation.freeze_width", "estimation.vel_smooth_tc",
        "perception.bbox_size_std_dev", "perception.bbox_pos_std_dev",
        "controller.N", "controller.terminal_brake_range", "controller.lateral_decay_floor",
        "controller.lateral_decay_start", "controller.target_axial_feedforward_limit",
        "controller.visual_speed_gain", "controller.terminal_speed_bbox_threshold",
        "controller.dither_amp", "controller.dither_freq", "controller.dither_min_range",
        "controller.dither_max_bbox",
        "leso.eta_estimator", "leso.eta_q", "leso.eta_sigma_frac", "leso.eta_r_floor", "leso.eta_gain_cap",
        "radar.pos_std", "radar.vel_std", "radar.max_range", "radar.handover_max_range",
        "radar.width_min", "radar.width_max", "radar.vel_aid_after_lock", "radar.vel_aid_std",
        "radar.width_window", "radar.width_min_bbox", "radar.width_scale", "radar.bbox_range_ratio",
        "radar.width_reanchor_enable", "radar.width_reanchor_min_range", "radar.width_reanchor_max_range",
        "radar.width_reanchor_ratio", "radar.width_reanchor_window", "radar.width_reanchor_min_frames",
        "radar.width_reanchor_max",
    })
    # declared by the former node, in no profile
    REMOVED_UNDECLARED = ("controller.dither_radar_range",)
    OLD_NAMES = ("interceptor_node_relative_imm_ukf", "launch_relative_imm_ukf", "relative_imm_ukf_params")

    def profile_keys(self, path):
        return set(flatten(yaml.safe_load(path.read_text())["interceptor_node"]["ros__parameters"]))

    def test_no_profile_carries_a_removed_key(self):
        """No profile carries a key of the removed estimator, backend or size filter, and the node
        declares none of them; physics.drag_coeff lives in the harness profile alone, for the
        harness plant."""
        decl = declared()
        gone = sorted(self.REMOVED_PARAMETERS | set(self.REMOVED_UNDECLARED) | NOT_NODE_PARAMETERS)
        self.assertEqual(len(gone), 43, "41 parameters the node no longer declares (the 40 in "
                                       "REMOVED_PARAMETERS that were declared + controller.dither_radar_range) "
                                       "and the 2 profile keys it never declared (perception.bbox_pos_std_dev, "
                                       "physics.drag_coeff)")
        for name in gone:
            self.assertNotIn(name, decl, f"{name}: the node no longer declares it")
        for path in (YAML, HARNESS_PROFILE, BENCH_PROFILE):
            with self.subTest(profile=path.name):
                keys = self.profile_keys(path)
                left = sorted(keys & (self.REMOVED_PARAMETERS | set(self.REMOVED_UNDECLARED)))
                self.assertEqual(left, [], f"{path.name} still carries removed keys: {left}")
                self.assertEqual(sorted(keys & NOT_NODE_PARAMETERS),
                                 ["physics.drag_coeff"] if path == HARNESS_PROFILE else [],
                                 f"{path.name}: physics.drag_coeff belongs in harness_params.yaml alone")

    def test_the_names(self):
        """The node's names after the reduction to the leso guidance (2026-12-28): class
        InterceptorNode, ROS node and executable interceptor_node, launch file
        launch_interceptor.py, profile config/interceptor_params.yaml under the key
        interceptor_node - in the node, in CMake, in the launch file and in the AirSim mission
        script, where the old names survive nowhere; the batch runner names the binary."""
        node = NODE_CPP.read_text()
        self.assertIn(': Node("interceptor_node")', node, "the ROS node name")
        self.assertIn("class InterceptorNode : public rclcpp::Node {", NODE_H.read_text(), "the class name")
        self.assertIn('"Interceptor node ready', node, "the ready line the mission script waits for")
        cmake = CMAKE.read_text()
        self.assertRegex(cmake, r"add_executable\(interceptor_node\s+src/interceptor_node\.cpp\s*\)",
                         "the CMake target and its source")
        launch = LAUNCH.read_text()
        self.assertRegex(launch, r"executable='interceptor_node'", "the launch file's executable")
        self.assertRegex(launch, r"name='interceptor_node'", "the launch file's node name")
        self.assertIn("'interceptor_params.yaml'", launch, "the launch file's packaged profile")
        self.assertEqual(set(re.findall(r"DeclareLaunchArgument\(\s*'(\w+)'", launch)),
                         {"parameters", "use_simulation", "use_radar", "radar_reintercept_enable", "extra_params"},
                         "the launch arguments")
        for old in self.OLD_NAMES:
            for text, what in ((node, "the node"), (NODE_H.read_text(), "the node's header"), (cmake, "CMakeLists.txt"),
                               (launch, "the launch file")):
                self.assertNotIn(old, text, f"{old} survives in {what}")
        self.assertFalse((ROOT / "launch" / "launch_relative_imm_ukf.py").exists(), "the old launch file is gone")
        if not MISSION_SCRIPT.is_file():
            self.skipTest(f"{MISSION_SCRIPT} not found: the AirSim mission script sits next to "
                          "the workspace")
        mission = MISSION_SCRIPT.read_text()
        self.assertIn('interceptor.wait_for_log("Interceptor node ready", 30)', mission,
                      "the mission waits for the node's ready line")
        self.assertIn('profile["interceptor_node"]["ros__parameters"]', mission, "the mission reads the profile's new key")
        self.assertIn("launch_interceptor.py", mission, "the mission launches the renamed launch file")
        self.assertIn("interceptor_params.yaml", mission, "the mission reads the renamed profile")
        for old in self.OLD_NAMES:
            self.assertNotIn(old, mission, f"{old} survives in the mission script")
        batch = MISSION_BATCH.read_text()
        binaries = re.search(r"NODE_BINARIES\s*=\s*(\(.*?\))", batch, re.S)
        self.assertIsNotNone(binaries, "the batch runner's NODE_BINARIES")
        # (the runner also lists the former name, to recognise a stale process of an earlier batch)
        self.assertIn("interceptor_node", ast.literal_eval(binaries.group(1)), "the batch runner names the node binary")

    def test_the_vision_gate(self):
        """vision_initialized_ (until 2026-12-28 the IMM-UKF estimator's `initialized`): nothing of
        a frame reaches the guidance cache or the observer before the first frame with a usable
        box, or the first radar fix. The box that opens the gate also begins the terminal phase
        (had_terminal_attempt_: it arms the capture); a mission launch closes the gate."""
        header = strip_comments(NODE_H.read_text())
        self.assertRegex(header, r"bool\s+vision_initialized_ = false;")
        bbox = strip_comments(self.function_text("bbox_callback"))
        gate = ('if (!vision_initialized_ && bbox_ok) {\n'
                '        vision_initialized_ = true;\n'
                '        transition_to_state(MissionState::TRACKING, "Target initialized");\n'
                '        had_terminal_attempt_ = true;')
        self.assertIn(gate, bbox, "the first usable box opens the gate and begins the terminal phase")
        self.assertIn("if (!vision_initialized_) return;", bbox, "before the gate: nothing of the frame goes on")
        self.assertLess(bbox.index("if (!vision_initialized_ && bbox_ok) {"), bbox.index("if (!vision_initialized_) return;"),
                        "the gate opens before it is consulted")
        self.assertLess(bbox.index("if (!vision_initialized_) return;"), bbox.index("control_cache_ = cache;"),
                        "the gate stands before the guidance cache is written")
        self.assertLess(bbox.index("if (!vision_initialized_) return;"), bbox.index("leso_.visionUpdate("),
                        "the gate stands before the observer is fed")
        launch = strip_comments(self.function_text("mission_launch_callback"))
        self.assertIn("std::unique_lock<std::mutex> lock(vision_mtx_);\n        vision_initialized_ = false;",
                      launch, "the mission launch closes the gate, under its mutex")
        radar = strip_comments(self.function_text("process_radar"))
        self.assertIn("vision_initialized_ = true;", radar, "the first radar fix opens the gate")
        node = strip_comments(NODE_CPP.read_text())
        self.assertEqual(node.count("vision_initialized_ = true;"), 2, "opened by a usable box and by a radar fix, nowhere else")
        self.assertEqual(node.count("vision_initialized_ = false;"), 1, "closed at the mission launch alone")
        self.assertNotIn("estimator_mtx_", node, "the estimator's mutex is gone; vision_mtx_ guards the gate")
        self.assertRegex(header, r"std::mutex vision_mtx_;")

    def test_the_radar_relay_takes_no_range(self):
        """The radar relay (radar.enable) gives the guidance a mid-course bearing, a trim of the
        ownship velocity and a cross-check of the boxes - no range. Until 2026-12-28 its relative
        vector, and the width it locked from the box-to-range ratio, went into the IMM-UKF
        estimator (fuse_radar, lock_width, the width re-anchor); the guidance's range is the
        scale-free one alone, and the guidance-state block reads no radar member."""
        header = strip_comments(NODE_H.read_text())
        self.assertIn("void process_radar();", header)
        self.assertIn("fill_cache_from_radar(const Eigen::Vector3d& rel_pos, const Eigen::Vector3d& rel_vel,", header)
        self.assertIn("bool bbox_matches_radar(const Eigen::Vector3d& los_nav, double* d_az_out);", header)
        self.assertIn("void update_vision_handover(bool bbox_ok, double t_now, double d_az);", header)
        for gone in ("fuse_radar", "update_width_reanchor", "apply_width_reanchor"):
            self.assertNotIn(gone, header, f"{gone} is retired")
        node = strip_comments(NODE_CPP.read_text())
        for gone in ("lock_width", "width_reanchor", "width_samples_", "->process_radar(", "width_locked_", "bbox_range_ratio"):
            self.assertNotIn(gone, node, f"{gone} is retired: the relay hands nothing to an estimator")
        # what the relay gives the guidance: the cache's sight line and rate (no box), the bearing
        # gate and the handover bookkeeping
        radar = strip_comments(self.function_text("process_radar"))
        self.assertIn("fill_cache_from_radar(r_meas, v_meas, now, dt_step);", radar)
        self.assertEqual(radar.count("fill_cache_from_radar("), 1, "the relay reaches the guidance through the cache alone")
        self.assertIn("bbox_ok = bbox_matches_radar(los_nav_meas, &d_az);", node)
        self.assertIn("update_vision_handover(bbox_ok, t_now, d_az);", node)
        self.assertIn('[HANDOVER] Visual lock: %d validated frames over %.1fs ', node)
        fill = strip_comments(self.function_text("fill_cache_from_radar"))
        self.assertIn("cache.has_bbox = false;", fill, "a radar-filled cache carries no box")
        self.assertEqual(re.findall(r"bbox_size = [^;]+;", fill), ["bbox_size = 0.0;"],
                         "the relay's cache carries the empty box size alone")
        # ...and the guidance-state block reads no radar member
        timer = self.function_text("control_timer_callback")
        block = strip_comments(timer[timer.index(self.GUIDANCE_BEGIN):timer.index(self.GUIDANCE_END)])
        self.assertEqual(re.findall(r"radar_\w+", block), [], "the guidance's relative vector is built from no radar member")
        self.assertNotIn("vision_mtx_", block, "the block takes the observer's mutex and the cache's, not the relay's")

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

    # The camera-azimuth hold from the observer's activation on (2026-12-29): three controller members
    # (not LesoParams ones) - the hold's budget on its world-vertical rate, the share of it put on a
    # rotation about the thrust axis first, and the lateral tilt reference's slew cap - declared like
    # the controller's own, 0 = the law as before.
    CAMERA_HOLD = (("controller.yaw_hold_rate_max", "yaw_hold_rate_max_", "set_yaw_hold_rate_max", "yaw hold rate must be finite and nonnegative"),
                   ("controller.yaw_hold_twist_frac", "yaw_hold_twist_frac_", "set_yaw_hold_twist_frac", "yaw hold twist fraction must be finite"),
                   ("controller.lateral_rate_max", "lateral_rate_max_", "set_lateral_rate_max", "lateral rate must be finite and nonnegative"))
    HOLD_KEYS = tuple(name.split(".", 1)[1] for name, *_ in CAMERA_HOLD)

    def test_camera_hold_settings(self):
        """controller.yaw_hold_rate_max / yaw_hold_twist_frac / lateral_rate_max (2026-12-29): the
        launch quarantine's camera-azimuth compensation carried over the rest of a mission - the hold's
        budget on its world-vertical rate (launch.yaw_rate_max's unit), the share of the hold put on a
        rotation about the thrust axis first, and the lateral tilt reference's slew cap, all gated on
        the observer's activation. Controller members, so the declared defaults are pinned against
        the controller's own (0 = the law as before, which is what a profile that omits them must get -
        the frozen harness profile's and the bench profile's case), with their forwarding (once: no
        second write after it), their validation and their declaration next to controller.max_yaw_rate;
        the controller's gates with their counts, the hold's arithmetic (the quarantine's lines stay
        verbatim), its place AFTER the heading error law's rail with the body-z clamp grown by the
        budget alone, the lateral cap's min; their record in [LESO-CFG] (one literal, the three reads
        in order before controller.turn_radius_cap_factor); and the node's 10 Hz line. Every pin
        counts and orders, so a second write or a moved block fails it. The behaviour is
        controller_camera_hold_test's. Several law pins match the raw text, indentation and
        line breaks included: a comment or a blank line inside the hold block, the lateral cap or
        the join fails this test although nothing moved - re-pin deliberately then (the order and
        count pins are the point; the whitespace sensitivity is their price)."""
        decl = declared()
        node = NODE_CPP.read_text()
        code = strip_comments(node)
        controller = (ROOT / "src" / "advanced_hybrid_controller.h").read_text()
        law = strip_comments(controller)
        for name, member, setter, message in self.CAMERA_HOLD:
            key = name.split(".", 1)[1]
            with self.subTest(parameter=name):
                self.assertIn(name, decl)
                self.assertEqual(decl[name][0], "double")
                self.assertEqual(as_number(decl[name][1]), 0.0,
                                 "off by default: a profile that omits the key keeps the former law")
                self.assertRegex(controller, r"double\s+%s = 0\.0;" % member)
                forwarding = 'controller_->%s(this->get_parameter("%s").as_double());' % (setter, name)
                self.assertEqual(node.count(forwarding), 1, "the setting must reach the controller, once")
                self.assertEqual(len(re.findall(r"controller_->%s\(" % setter, node)), 1,
                                 "no second call after the forwarding")
                self.assertEqual(node.count('get_parameter("%s")' % name), 2,
                                 "read back exactly twice: the forwarding and the [LESO-CFG] record")
                if key == "yaw_hold_twist_frac":
                    self.assertIn("if (!std::isfinite(v))\n"
                                  "            throw std::invalid_argument(\"%s\");\n"
                                  "        %s = clamp(v, 0.0, 1.0);" % (message, member),
                                  controller, "the fraction must be validated and clamped to [0, 1] before it reaches the law")
                    self.assertEqual(controller.count("%s = clamp(v, 0.0, 1.0);" % member), 1, "one writer: its setter")
                else:
                    self.assertIn("if (!std::isfinite(v) || v < 0.0)\n"
                                  "            throw std::invalid_argument(\"%s\");\n"
                                  "        %s = v;" % (message, member),
                                  controller, "the setting must be validated before it reaches the law")
                    self.assertEqual(len(re.findall(r"(?<!\w)%s = v;" % member, controller)), 1,
                                     "one writer: its setter (launch_lateral_rate_max_ is another member)")
                # declared with the controller's own: after max_yaw_rate, before axial_along_los
                # (the block ended with the gimbal window until it moved into the gimbal group)
                self.assertLess(node.index('declare_parameter<double>("controller.max_yaw_rate"'),
                                node.index('declare_parameter<double>("%s"' % name))
                self.assertLess(node.index('declare_parameter<double>("%s"' % name),
                                node.index('declare_parameter<bool>("controller.axial_along_los"'))
        # declared in the order of the format's reads below
        declared_at = [node.index('declare_parameter<double>("%s"' % name) for name, *_ in self.CAMERA_HOLD]
        self.assertEqual(declared_at, sorted(declared_at), "the three are declared in this order")
        # the gates: once each, in the controller's source (the launch quarantine's own gate is
        # launch_quarantine &&, pinned by test_launch_quarantine_settings; the hold's is the observer's
        # activation, and the lateral cap's the same once the observer is active)
        self.assertEqual(controller.count("leso.active && yaw_hold_rate_max_ > 0.0"), 1)
        self.assertEqual(controller.count("leso.active && lateral_rate_max_ > 0.0"), 1)
        self.assertEqual(controller.count("yaw_hold_rate_max_ > 0.0"), 1, "no other reader of the budget gates on it")
        self.assertIn("if (leso.active && yaw_hold_rate_max_ > 0.0 && std::isfinite(boresight_el_meas) &&\n"
                      "                omega_world.allFinite()) {", controller)
        # the hold's block: read from omega_world before any heading term enters it (the block ends
        # where the heading channel's comment begins), the fade line, the swing through the shared
        # function, the thrust-axis sensitivity behind the fraction, the Tikhonov part (0.0625 = g0^2,
        # g0 = 0.25) and the world part as what it left, the diagnostics
        hold_start = controller.index("if (leso.active && yaw_hold_rate_max_ > 0.0")
        hold_end = controller.index("// The heading channel keeps its own law", hold_start)
        hold = controller[hold_start:hold_end]
        self.assertIn("const double fade = clamp((c_hor2 - 0.1) / 0.1, 0.0, 1.0);\n"
                      "                last_debug_.yaw_hold_fade = fade;\n"
                      "                if (fade > 0.0) {", hold, "the zenith fade, the quarantine's")
        self.assertIn("const double swing = cameraAzimuthRate(omega_world, c_w, y_b, c_hor2, max_body_rate_);", hold)
        # ...on the camera's axis (the boresight's azimuth and elevation) and the joint's (the body's
        # left axis): a refactor that keeps the lines but changes either source fails here, not only
        # in controller_camera_hold_test
        self.assertIn("std::cos(az_bore) * c_hor, std::sin(az_bore) * c_hor,\n"
                      "                                              std::sin(boresight_el_meas));\n"
                      "                    const Eigen::Vector3d y_b = R_b2n.col(1);\n"
                      "                    const double swing = cameraAzimuthRate(", hold,
                      "the hold's camera axis is the boresight's and its joint axis the body's left")
        self.assertNotIn("az_los", hold, "the hold reads the camera's azimuth, never the sight line's")
        self.assertIn("if (yaw_hold_twist_frac_ > 0.0)\n"
                      "                        sens = cameraAzimuthRate(z_meas, c_w, y_b, c_hor2, max_body_rate_);", hold,
                      "the sensitivity to a rotation about the thrust axis, asked only with the fraction on")
        self.assertIn("const double twist = clamp(-yaw_hold_twist_frac_ * swing * sens / (sens * sens + 0.0625),\n"
                      "                                               -yaw_hold_rate_max_, yaw_hold_rate_max_) * fade;", hold)
        # the world-vertical part (2026-12-29, after the flights): what the thrust-axis part left, with
        # a budget of (1 - fraction) x budget, cancelled in full up to it, let go linearly to nothing at
        # three times it, the fade after; pinned line for line and by the count of its budget reads
        self.assertIn("const double resid = swing + twist * sens;\n"
                      "                    const double world_budget = (1.0 - yaw_hold_twist_frac_) * yaw_hold_rate_max_;\n"
                      "                    const double mag = std::abs(resid);\n"
                      "                    double world = 0.0;\n"
                      "                    if (mag <= world_budget)\n"
                      "                        world = -resid;\n"
                      "                    else if (mag < 3.0 * world_budget)\n"
                      "                        world = -(resid / mag) * world_budget * (3.0 * world_budget - mag) / (2.0 * world_budget);\n"
                      "                    world *= fade;", hold,
                      "the world-vertical part: in full up to its budget, a linear let-go to nothing at three times it, the fade after")
        self.assertEqual(hold.count("world_budget"), 6, "its budget is read exactly where the law reads it (the budget, the two bounds, twice in the let-go)")
        self.assertNotIn("const double world = clamp(", hold, "no hard clamp on the world-vertical part: a swing it cannot cancel is let go, not fought")
        self.assertEqual(controller.count("last_debug_.yaw_hold_swing = swing;"), 1)
        self.assertEqual(controller.count("last_debug_.yaw_hold_world = world;"), 1)
        # ...and nothing of the hold enters the heading error law: the block adds nothing to
        # omega_world, which the heading law then takes its rail on
        self.assertNotIn("omega_world(2) +=", hold)
        self.assertEqual(controller.count("omega_world(2) += K_yaw * los_az_err + yaw_roll_comp;"), 1,
                         "the error law's line stands as it was: the hold is not folded into it")
        self.assertLess(hold_end, controller.index("omega_world(2) += K_yaw * los_az_err + yaw_roll_comp;"),
                        "the hold reads the tilt channel's rotation before the heading term enters it")
        # the diagnostics are cleared on every tick, before the boost's branch (so the boost's attitude
        # hold leaves them cleared: a stale hold must not join the boost's rates)
        self.assertEqual(controller.count("last_debug_.yaw_hold_swing = std::numeric_limits<double>::quiet_NaN();"), 1)
        self.assertLess(controller.index("last_debug_.yaw_hold_swing = std::numeric_limits<double>::quiet_NaN();"),
                        controller.index("if (launch_hold) {"))
        self.assertLess(controller.index("if (launch_hold) {"), hold_start, "the hold lives in the guidance branch, not the boost's")
        self.assertEqual(law.count("last_debug_.yaw_hold_twist = 0.0;"), 1)
        self.assertEqual(law.count("last_debug_.yaw_hold_world = 0.0;"), 1)
        self.assertEqual(law.count("last_debug_.yaw_hold_fade = 0.0;"), 1)
        # the hold joins the body rates AFTER the error law's rail: the first clamp, then the join, then
        # the clamp again - body z to min(max_body_rate, yaw_lim + the budget) alone, roll and pitch to
        # max_body_rate - and nothing after it but the return
        first_clamp = ("Eigen::Vector3d rates(clamp(omega_body(0), -max_body_rate_, max_body_rate_),\n"
                       "                              clamp(omega_body(1), -max_body_rate_, max_body_rate_),\n"
                       "                              clamp(omega_body(2), -yaw_lim, yaw_lim));")
        self.assertEqual(controller.count(first_clamp), 1)
        self.assertIn("if (launch_quarantine && launch_yaw_rate_max_ > 0.0 && !launch_hold)\n"
                      "            yaw_lim = std::min(max_body_rate_, launch_yaw_rate_max_ + yaw_lim);", controller,
                      "the quarantine's own rail growth stands as it was")
        join = "if (!std::isnan(last_debug_.yaw_hold_swing)) {"
        self.assertEqual(controller.count(join), 1)
        # (the thrust-axis part is the body's own z - R^T of z_meas - added in the BODY frame. The
        #  first version added the world vector z_meas x rate to the body rates, which reads as a
        #  pitch-like turn of rate x sin(tilt) that moves the thrust axis (controller_camera_hold_test,
        #  2026-12-29); the unmapped form is refused here too, on the comment-stripped text so that a
        #  comment between the two lines of the sum does not hide it)
        self.assertNotIn("z_meas * last_debug_.yaw_hold_twist", law,
                         "the thrust-axis rate must not be added as the world vector b3: read as body rates it moves the thrust axis")
        self.assertRegex(law,
                         r"if \(!std::isnan\(last_debug_\.yaw_hold_swing\)\) \{\n"
                         r"            const Eigen::Vector3d extra = R_b2n\.transpose\(\) \* \(Eigen::Vector3d::UnitZ\(\) \* last_debug_\.yaw_hold_world\)\n"
                         r"                                        \+ Eigen::Vector3d::UnitZ\(\) \* last_debug_\.yaw_hold_twist;\n"
                         r"            rates \+= extra;\n"
                         r"            const double yaw_lim_hold = std::min\(max_body_rate_, yaw_lim \+ yaw_hold_rate_max_\);\n"
                         r"            rates = Eigen::Vector3d\(clamp\(rates\(0\), -max_body_rate_, max_body_rate_\),\n"
                         r"                                    clamp\(rates\(1\), -max_body_rate_, max_body_rate_\),\n"
                         r"                                    clamp\(rates\(2\), -yaw_lim_hold, yaw_lim_hold\)\);\n"
                         r"        \}\n"
                         r"        return \{throttle, rates\(0\), rates\(1\), rates\(2\)\};",
                         msg="the hold's part: the world-vertical rate as a rotation about the world vertical, the thrust-axis "
                             "part as a rotation about the body's z (the thrust axis, in the body), joined once, then the clamp again")
        self.assertEqual(controller.count("const double yaw_lim_hold = std::min(max_body_rate_, yaw_lim + yaw_hold_rate_max_);"), 1)
        self.assertEqual(controller.count("rates += extra;"), 1)
        self.assertEqual(controller.count("return {throttle, rates(0), rates(1), rates(2)};"), 1)
        self.assertLess(hold_end, controller.index(first_clamp), "the hold is computed before the first clamp, joined after it")
        self.assertLess(controller.index(first_clamp), controller.index(join), "the hold joins after the error law has taken its rail")
        self.assertLess(controller.index(join), controller.index("rates += extra;"))
        self.assertLess(controller.index("rates += extra;"), controller.index("const double yaw_lim_hold"))
        self.assertLess(controller.index("const double yaw_lim_hold"), controller.index("return {throttle, rates(0), rates(1), rates(2)};"))
        self.assertNotIn("omega_world(2) = clamp(omega_world(2), -max_yaw_rate_, max_yaw_rate_);", law,
                         "the error law's world rate is not clamped at max_yaw_rate (its rail is the body's z)")
        # the lateral cap: tightened by min (never raised) once the observer is active, in force on the
        # lateral slew alone - the forward reference's slew above it keeps max_att_rate - and reported
        self.assertIn("double lateral_rate = (launch_quarantine && launch_lateral_rate_max_ > 0.0)\n"
                      "                                                ? std::min(max_att_rate_, launch_lateral_rate_max_) : max_att_rate_;",
                      controller, "the quarantine's cap stands as it was")
        self.assertIn("if (leso.active && lateral_rate_max_ > 0.0)\n"
                      "                    lateral_rate = std::min(lateral_rate, lateral_rate_max_);", controller)
        self.assertIn("last_debug_.lateral_rate = lateral_rate;\n"
                      "                const double max_dtilt_l = lateral_rate * dt;\n"
                      "                tilt_left = clamp(tilt_left, last_tilt_left_ - max_dtilt_l, last_tilt_left_ + max_dtilt_l);",
                      controller)
        self.assertIn("const double max_dtilt = max_att_rate_ * dt;\n"
                      "                tilt_fwd  = clamp(tilt_fwd,  last_tilt_fwd_  - max_dtilt, last_tilt_fwd_  + max_dtilt);",
                      controller, "the forward reference keeps the common governor")
        self.assertEqual(law.count("last_debug_.lateral_rate = max_att_rate_;"), 1,
                         "cleared to the common governor's on every tick (a tick with dt <= 0 reports it)")
        self.assertEqual(law.count("last_debug_.lateral_rate = "), 2, "the reset, and the block that tightens it")
        self.assertLess(controller.index("last_debug_.lateral_rate = max_att_rate_;"), controller.index("if (has_last_att_) {"))
        # the shared function is a second copy of the quarantine's four lines: those stay verbatim
        # (pinned by test_launch_quarantine_settings too), and the function's own lines are its arithmetic
        self.assertEqual(controller.count("inline double cameraAzimuthRate("), 1)
        self.assertIn("inline double cameraAzimuthRate(const Eigen::Vector3d& omega_world, const Eigen::Vector3d& c_w,\n"
                      "                                const Eigen::Vector3d& y_b, double c_hor2, double max_rate)\n"
                      "{\n"
                      "    const double authority = y_b.cross(c_w)(2);\n"
                      "    const double w_s = clamp(-omega_world.cross(c_w)(2) * authority / (authority * authority + 0.04),\n"
                      "                             -3.0 * max_rate, 3.0 * max_rate);\n"
                      "    return (omega_world(2) - omega_world.dot(c_w) * c_w(2) + w_s * y_b(2)) / c_hor2;\n"
                      "}", controller)
        self.assertEqual(controller.count("const double authority = y_b.cross(c_w)(2);"), 2, "the function's and the quarantine's")
        self.assertEqual(controller.count("yaw_roll_comp = -fade * (omega_world(2) - omega_world.dot(c_w) * c_w(2) + w_s * y_b(2)) / c_hor2;"), 1)
        self.assertEqual(controller.count("launch_quarantine && launch_yaw_rate_max_ > 0.0"), 3, "the quarantine's gate count is unchanged")
        self.assertEqual(controller.count("const double fade = clamp((c_hor2 - 0.1) / 0.1, 0.0, 1.0);"), 2, "the quarantine's fade and the hold's")
        # [LESO-CFG]: one literal, between the image cap's and the bank taper's, part of the format (no
        # string argument after it); the three reads in order, before controller.turn_radius_cap_factor,
        # and the record carries exactly the fifteen values of its literals
        self.assertEqual(node.count('"hold=%.2f/%.2f lat=%.2f "'), 1)
        self.assertRegex(code, r'"Rwin=%\.2f imgFloor=%\.1f launchV=%\.1f termR=%\.1f imgSlope=%\.4f "\s+'
                               r'"hold=%\.2f/%\.2f lat=%\.2f "\s+"cap=%\.2f bank=%\.0f/%\.0f ssClimb=%\.2f')
        self.assertNotIn('"hold=%.2f/%.2f lat=%.2f ",', node, "the literal is part of the format, not a string argument")
        record = node.split('"cap=%.2f bank=%.0f/%.0f ssClimb=%.2f lnClimb=%.2f/%.1f lnLat=%.2f lnTau=%.2f lnYaw=%.2f"', 1)[1].split(");", 1)[0]
        reads = re.findall(r'get_parameter\("([^"]+)"\)', record)
        # the literal's own arguments come first (stand=, gyro=, yawff=, elTermMax=), then the hold's
        # three, then the twelve test_standing_start_climb_margin pins
        at = reads.index("controller.yaw_hold_rate_max")
        self.assertEqual(reads[:at], ["controller.ground_launch_pn", "estimation.gyro_attitude_during_mission"],
                         "the hold's reads follow the literal's own arguments")
        self.assertEqual(reads[at:at + 4], [name for name, *_ in self.CAMERA_HOLD] + ["controller.turn_radius_cap_factor"],
                         "the record reads the three, in the format's order, before controller.turn_radius_cap_factor")
        self.assertEqual(len(reads), 17, "the record's reads: the literal's two, the hold's three, then the twelve of test_standing_start_climb_margin")
        # the node's 10 Hz line: the format once, and the six values in its order
        self.assertEqual(node.count('"hold swing=%.2f sens=%.2f twist=%.2f world=%.2f fade=%.2f lat=%.2f"'), 1)
        self.assertRegex(code, r'"hold swing=%\.2f sens=%\.2f twist=%\.2f world=%\.2f fade=%\.2f lat=%\.2f",\s*'
                                r'controller_->last_debug_\.yaw_hold_swing,\s*controller_->last_debug_\.yaw_hold_sens,\s*'
                                r'controller_->last_debug_\.yaw_hold_twist,\s*controller_->last_debug_\.yaw_hold_world,\s*'
                                r'controller_->last_debug_\.yaw_hold_fade,\s*controller_->last_debug_\.lateral_rate\);')
        self.assertLess(node.index('"hold swing=%.2f sens=%.2f twist=%.2f world=%.2f fade=%.2f lat=%.2f"'),
                        node.index("void InterceptorNode::mission_launch_callback("),
                        "the line belongs to the control timer")
        # the main profile carries the three at 0.0 (the law as before until the A/B of the design
        # admits them), right after max_yaw_rate; the frozen harness profile and the bench profile
        # omit them (or carry 0.0): a key left out runs at the declared 0
        params = yaml.safe_load(YAML.read_text())["interceptor_node"]["ros__parameters"]["controller"]
        keys = list(params)
        for key in self.HOLD_KEYS:
            self.assertEqual(params.get(key), 0.0, f"controller.{key}: the profile carries it at 0 = the law as before")
        self.assertEqual(keys[keys.index("max_yaw_rate") + 1:keys.index("max_yaw_rate") + 4], list(self.HOLD_KEYS),
                         "after max_yaw_rate, in this order")
        self.assertEqual(keys[keys.index(self.HOLD_KEYS[-1]) + 1], "enable_fov_clamp")
        for profile in (HARNESS_PROFILE, BENCH_PROFILE):
            branch = yaml.safe_load(profile.read_text())["interceptor_node"]["ros__parameters"].get("controller", {})
            for key in self.HOLD_KEYS:
                self.assertTrue(key not in branch or (isinstance(branch[key], (int, float)) and branch[key] == 0),
                                f"{profile.name}: controller.{key} is omitted or 0.0, never set")


    # ---- the MISSION gimbal command (2026-12-29) ---------------------------------------------------------
    GIMBAL_H = ROOT / "src" / "gimbal_command.h"
    # (parameter, type, declared default): the two law defaults are the law's struct members, so
    # their declared default is the member's name and the value is pinned against the header below
    GIMBAL_PARAMETERS = (
        ("gimbal.command_enable", "bool", "false"),
        ("gimbal.tracking_gain", "double", "gimbal_cmd_params_.gain"),
        ("gimbal.error_rate_max", "double", "gimbal_cmd_params_.error_rate_max"),
        ("gimbal.body_feedforward", "double", "gimbal_cmd_params_.body_ff"),
        ("gimbal.command_require_observer", "bool", "false"),
    )

    def test_gimbal_command_settings(self):
        """gimbal.command_enable / tracking_gain / error_rate_max / body_feedforward /
        command_require_observer and topics.gimbal_command (2026-12-29): the MISSION gimbal pitch
        law moved into this node (src/gimbal_command.h) with apm_bridge as its executor. Header-only
        and setter-free: the node declares the six, reads each back exactly once into the law's
        parameter struct and the two flags (validated: the gain and the error-rate bound positive,
        the feed-forward in [0, 1]), and the publisher is
        created only when the command is enabled - so a profile that leaves the switch off gets the
        graph of before. Pinned here: the declarations and their defaults against the law's struct
        (a profile that omits a key gets the same value either way), the profile's block (the
        command on since 2026-12-30, and the command topic present in the profile's topics exactly
        when it is on: the topics test asserts that set exactly), the publisher's
        gate inside the constructor, the [GIMBAL-CMD] line, the per-tick gcmd line and the whole
        publishing block (the reference's arguments - no per-frame box flag: validity reads the
        time of the last box alone - the law's inputs in order, the stamp, the pose-age gate on the
        command) before the timer's mission branches, the isolation of the law from the controller
        and the observer (the goldens cannot see it), and the executor's constants the law must
        agree with (600 deg/s, the 0.5 s los_timeout, the 0.1 s command_timeout = the pose timeout,
        the FOR pairing). The law's
        behaviour is gimbal_command_test's; the graph and the start-up lines are the topics and the
        start-up tests'."""
        decl = declared()
        node = NODE_CPP.read_text()
        code = strip_comments(node)
        header = NODE_H.read_text()
        law_code = strip_comments(self.GIMBAL_H.read_text())
        params = yaml.safe_load(YAML.read_text())["interceptor_node"]["ros__parameters"]
        # the declarations: once each, with these defaults; the law's two against its struct
        for name, type_, default in self.GIMBAL_PARAMETERS:
            with self.subTest(parameter=name):
                self.assertEqual(decl.get(name), (type_, default), "declared once, with this default")
                self.assertEqual(node.count('declare_parameter<%s>("%s"' % (type_, name)), 1)
        self.assertEqual(decl.get("topics.gimbal_command"), ("std::string", '"/fpv/gimbal_command"'))
        self.assertEqual(node.count('declare_parameter<std::string>("topics.gimbal_command"'), 1)
        self.assertRegex(law_code,
                         r"struct GimbalCommandParams\s*\{[^}]*double gain = 3\.0;[^}]*"
                         r"double error_rate_max = kGimbalCommandErrorRateMax;[^}]*double body_ff = 0\.0;[^}]*\};",
                         "the law's defaults: gain 3.0, error_rate_max the law's bound, body_ff 0.0 (what the node declares)")
        self.assertIn("inline constexpr double kGimbalCommandErrorRateMax = 15.0 * M_PI / 180.0;", law_code,
                      "the error-rate bound is 15 deg/s: the camera motion towards the target stays inside what the "
                      "simulator's tracker follows (gain 6 asked for 48 deg/s on an 8 deg offset and ran away, 2026-12-29)")
        self.assertIn("inline constexpr double kGimbalCommandErrorRateMax = 15.0 * M_PI / 180.0;\nstruct GimbalCommandInputs", law_code,
                      "defined before the struct whose default reads it")
        self.assertRegex(law_code,
                         r"out\.rate = std::clamp\(std::clamp\(p\.gain \* out\.err, -p\.error_rate_max, p\.error_rate_max\) \+\s*"
                         r"out\.ff_los \+ p\.body_ff \* out\.ff_body,\s*"
                         r"-kGimbalCommandRateMax, kGimbalCommandRateMax\);",
                         "the bound is on gain x err alone; the feed-forwards are added outside it and the clamp outside that")
        self.assertIn("GimbalCommandParams gimbal_cmd_params_;", header, "default-constructed: its members are the law's defaults")
        self.assertNotRegex(header, r"GimbalCommandParams\s+gimbal_cmd_params_\s*\{")
        self.assertIn('#include "gimbal_command.h"', header, "the node includes the law")
        # read back exactly once (the load) and written once each, from those parameters: no setter
        for name, member, read in (("gimbal.tracking_gain", "gain", "as_double"),
                                   ("gimbal.error_rate_max", "error_rate_max", "as_double"),
                                   ("gimbal.body_feedforward", "body_ff", "as_double")):
            with self.subTest(parameter=name):
                self.assertEqual(node.count('get_parameter("%s")' % name), 1, "read back exactly once: the load")
                self.assertEqual(code.count('gimbal_cmd_params_.%s = this->get_parameter("%s").%s();' % (member, name, read)), 1,
                                 "the load writes the law's parameter from the parameter")
                self.assertEqual(len(re.findall(r"gimbal_cmd_params_\.%s\s*=(?!=)" % member, code)), 1,
                                 "one writer: no setter, no second write")
        for name, flag in (("gimbal.command_enable", "gimbal_cmd_enable_"),
                           ("gimbal.command_require_observer", "gimbal_cmd_require_observer_")):
            with self.subTest(parameter=name):
                self.assertEqual(node.count('get_parameter("%s")' % name), 1, "read back exactly once: the load")
                self.assertEqual(code.count('%s = this->get_parameter("%s").as_bool();' % (flag, name)), 1)
                self.assertEqual(len(re.findall(r"%s\s*=(?!=)" % flag, code)), 1, "one writer")
        self.assertEqual(node.count('get_parameter("topics.gimbal_command")'), 1, "the publisher alone reads the topic")
        # validated before anything consumes them: the gain finite and positive, the feed-forward in [0, 1]
        self.assertEqual(node.count('throw std::invalid_argument("gimbal tracking gain must be finite and positive");'), 1)
        self.assertEqual(node.count('throw std::invalid_argument("gimbal body feed-forward must be finite in [0, 1]");'), 1)
        self.assertIn('if (!std::isfinite(gimbal_cmd_params_.gain) || gimbal_cmd_params_.gain <= 0.0)\n'
                      '        throw std::invalid_argument("gimbal tracking gain must be finite and positive");', code)
        self.assertIn('if (!std::isfinite(gimbal_cmd_params_.body_ff) || gimbal_cmd_params_.body_ff < 0.0 || gimbal_cmd_params_.body_ff > 1.0)\n'
                      '        throw std::invalid_argument("gimbal body feed-forward must be finite in [0, 1]");', code)
        self.assertIn('if (!std::isfinite(gimbal_cmd_params_.error_rate_max) || gimbal_cmd_params_.error_rate_max <= 0.0)\n'
                      '        throw std::invalid_argument("gimbal error rate max must be finite and positive");', code)
        self.assertEqual(node.count('throw std::invalid_argument("gimbal error rate max must be finite and positive");'), 1)
        load = self.function_text("load_parameters")
        load = strip_comments(load)
        # the load order (the [GIMBAL-CMD] line reads the members after it): the switch, the gain,
        # the feed-forward, the observer requirement, then the two validations
        order = ["gimbal_cmd_enable_ = this->get_parameter", "gimbal_cmd_params_.gain = this->get_parameter",
                 "gimbal_cmd_params_.error_rate_max = this->get_parameter",
                 "gimbal_cmd_params_.body_ff = this->get_parameter", "gimbal_cmd_require_observer_ = this->get_parameter",
                 'throw std::invalid_argument("gimbal tracking gain must be finite and positive");',
                 'throw std::invalid_argument("gimbal error rate max must be finite and positive");',
                 'throw std::invalid_argument("gimbal body feed-forward must be finite in [0, 1]");']
        positions = [load.index(piece) for piece in order]
        self.assertEqual(positions, sorted(positions), "the load order: the switch, the gain, the feed-forward, the requirement, the validations")
        # the publisher is created only when the command is enabled, inside the constructor, after
        # the load, with the one-shot no-subscriber warning two seconds on
        constructor = node[node.index('InterceptorNode::InterceptorNode() : Node("interceptor_node") {'):
                           node.index("\nvoid InterceptorNode::declare_parameters() {")]
        self.assertEqual(node.count("create_publisher<quadrotor_msgs::msg::GimbalCommand>("), 1)
        self.assertEqual(node.count("gimbal_cmd_pub_ = "), 1, "one publisher")
        self.assertRegex(constructor,
                         r'if \(gimbal_cmd_enable_\) \{\s*'
                         r'const std::string gimbal_cmd_topic = this->get_parameter\("topics\.gimbal_command"\)\.as_string\(\);\s*'
                         r'gimbal_cmd_pub_ = this->create_publisher<quadrotor_msgs::msg::GimbalCommand>\(\s*'
                         r'gimbal_cmd_topic, rclcpp::QoS\(rclcpp::KeepLast\(10\)\)\.best_effort\(\)\);',
                         msg="the publisher is created under the switch alone, on the parameter's topic")
        self.assertLess(constructor.index("load_parameters();"), constructor.index("if (gimbal_cmd_enable_) {"),
                        "the switch is loaded before the gate reads it")
        self.assertEqual(constructor.count("gimbal_cmd_warn_timer_->cancel();"), 1, "the warning is one shot")
        self.assertIn("if (gimbal_cmd_pub_->get_subscription_count() == 0)", constructor)
        self.assertIn("create_wall_timer(std::chrono::seconds(2),", constructor, "said once the graph has settled")
        self.assertEqual(node.count('"[GIMBAL-CMD] no subscriber on %s: apm_bridge is older than the gimbal command or has "'), 1)
        # [GIMBAL-CMD]: one literal, its four arguments in order (the topic, the gain, the feed-forward, the flag as int)
        self.assertEqual(node.count('"[GIMBAL-CMD] topic=%s gain=%.1f ff=%.2f requireObserver=%d'), 1)
        self.assertRegex(code,
                         r'"\[GIMBAL-CMD\] topic=%s gain=%\.1f ff=%\.2f requireObserver=%d: the MISSION gimbal rates "\s*'
                         r'"apm_bridge executes \(its own line-of-sight law while this command is invalid or stale\)",\s*'
                         r'gimbal_cmd_topic\.c_str\(\), gimbal_cmd_params_\.gain, gimbal_cmd_params_\.body_ff,\s*'
                         r'\(int\)gimbal_cmd_require_observer_\);',
                         msg="the [GIMBAL-CMD] line: the literal, then the topic, gain, feed-forward and the flag as int")
        self.assertLess(constructor.index('"[GIMBAL-CMD] topic='), constructor.index("gimbal_cmd_warn_timer_ = "),
                        "the line is printed before the warning timer is armed")
        # the per-tick line: the literal once, its seven values in order, inside the control timer
        self.assertEqual(node.count('"gcmd valid=%d obs=%d elRefDeg=%.1f errDeg=%+.1f ffLos=%+.2f ffBody=%+.2f cmd=%+.2f"'), 1)
        timer = self.function_text("control_timer_callback")
        self.assertRegex(timer,
                         r'"gcmd valid=%d obs=%d elRefDeg=%\.1f errDeg=%\+\.1f ffLos=%\+\.2f ffBody=%\+\.2f cmd=%\+\.2f",\s*'
                         r'\(int\)gcmd_msg\.valid, \(int\)gref\.from_observer, gref\.el \* 180\.0 / M_PI, gcmd\.err \* 180\.0 / M_PI,\s*'
                         r'gcmd\.ff_los, gcmd\.ff_body, gcmd_msg\.rate\.y\);',
                         msg="the gcmd line: valid, from_observer, the reference elevation and the error both in deg, the "
                             "two feed-forwards and the published rate.y, in that order (the two angles say Deg)")
        self.assertGreater(timer.index('"gcmd valid='), timer.index("gimbal_cmd_pub_->publish(gcmd_msg);"), "logged after the publish")
        # the publish: once; the block sits after the camera pose is in hand and before the timer's
        # first mission branch (the capture hold, the terminal dropout) and before compute_control
        self.assertEqual(node.count("gimbal_cmd_pub_->publish(gcmd_msg);"), 1)
        publish_at = node.index("gimbal_cmd_pub_->publish(gcmd_msg);")
        self.assertGreater(publish_at, node.index("const double az_bore ="))
        for later in ("    if (captured_) {", "if (terminal_dropout) {", "const double capture_range = capture_range_;",
                      "controller_->compute_control("):
            self.assertLess(publish_at, node.index(later), f"the publish precedes {later.strip()}")
        self.assertEqual(node.count("gcmd_msg.header.stamp = now;"), 1, "the stamp is the ROS clock")
        self.assertNotIn("stamp = t_now", node, "never the IMU time")
        self.assertEqual(node.count("gcmd_msg.rate.y = gcmd_msg.valid ? gcmd.rate : 0.0;"), 1,
                         "an invalid command never publishes a NaN rate")
        # the whole block: the reference's arguments in order (the observer's state or the carried
        # sight line and the carried rates, the clock, the last box time, the requirement - no
        # per-frame box flag: validity reads the time of the last box alone), the last box time
        # refreshed on a frame with a box, the law's inputs in order (the sight line from the
        # reference's elevation and azimuth, its rate vector, the optical axis and the joint axis
        # from the camera pose, the previous tick's command turned into the world), the validity
        # gate on the pose in hand AND fresh
        block = [
            "if (gimbal_cmd_pub_) {",
            "if (cache.has_bbox && cache.update_time != gcmd_last_box_frame_) {",
            "gcmd_last_box_frame_ = cache.update_time;",
            "gcmd_last_box_time_ = now.seconds();",
            "}",
            "double gcmd_az = az_guid, gcmd_el = el_guid;",
            "if (!lout.valid && !cache.has_bbox && cache.valid) {",
            "const double delay = clamp(now.seconds() - cache.source_time, 0.0, 0.25);",
            "gcmd_az = wrapAngle(cache.los_az_world + cache.los_rate * delay);",
            "gcmd_el = cache.los_el + cache.los_el_rate * delay;",
            "}",
            "const GimbalCommandReference gref = gimbalCommandReference(",
            "lout.valid, lout.lam_az, lout.lam_el, lout.x2_az_f, lout.x2_el_f,",
            "gcmd_az, gcmd_el, cache.los_rate, cache.los_el_rate,",
            "now.seconds(), gcmd_last_box_time_, gimbal_cmd_require_observer_);",
            "const bool gcmd_frozen = captured_ || (!cache.has_bbox && has_frozen_cmd_ && last_good_range_ < coast_range);",
            "const bool gcmd_ok = gref.valid && have_gimbal_pose && !gcmd_frozen &&",
            "gimbalPoseFresh(now.seconds(), gimbal_pose_arrival);",
            "GimbalCommandInputs gcmd_in;",
            "if (gcmd_ok) {",
            "gcmd_in.los = Eigen::Vector3d(std::cos(gref.el) * std::cos(gref.az),",
            "std::cos(gref.el) * std::sin(gref.az), std::sin(gref.el));",
            "gcmd_in.los_rate = losRateVector(gref.az, gref.el, gref.az_rate, gref.el_rate);",
            "gcmd_in.c = R_c2n_gimbal.col(2);",
            "gcmd_in.y_joint = -R_c2n_gimbal.col(0);",
            "gcmd_in.omega_cmd = R_b2n * last_cmd_;",
            "}",
            "const GimbalCommandOutput gcmd = gimbalPitchRateCommand(gcmd_in, gimbal_cmd_params_);",
            "quadrotor_msgs::msg::GimbalCommand gcmd_msg;",
            "gcmd_msg.header.stamp = now;",
            "gcmd_msg.header.frame_id = \"camera_frame\";",
            "gcmd_msg.valid = gcmd_ok && gcmd.ok;",
            "gcmd_msg.rate.y = gcmd_msg.valid ? gcmd.rate : 0.0;",
            "gimbal_cmd_pub_->publish(gcmd_msg);",
        ]
        self.assertRegex(code, r"\s*".join(re.escape(piece) for piece in block),
                         msg="the publishing block, piece by piece in order (the gcmd line follows the publish)")
        for once in ("gcmd_last_box_time_ = now.seconds();", "gcmd_in.los = Eigen::Vector3d(",
                     "gcmd_in.los_rate = losRateVector(gref.az, gref.el, gref.az_rate, gref.el_rate);",
                     "gcmd_in.c = R_c2n_gimbal.col(2);", "gcmd_in.y_joint = -R_c2n_gimbal.col(0);",
                     "gcmd_in.omega_cmd = R_b2n * last_cmd_;", "gimbalPoseFresh(now.seconds(), gimbal_pose_arrival);",
                     "gcmd_msg.valid = gcmd_ok && gcmd.ok;"):
            self.assertEqual(code.count(once), 1, f"once: {once}")
        self.assertEqual(len(re.findall(r"gimbalCommandReference\(", code)), 1, "one reference call")
        self.assertEqual(len(re.findall(r"gimbalPitchRateCommand\(", code)), 1, "one law call")
        self.assertRegex(header, r"double gcmd_last_box_time_ = std::numeric_limits<double>::quiet_NaN\(\);",
                         "no box seen yet: the last box time starts NaN, which the reference reads as not fresh")
        # the 0.5 s is realised in the node: the box time is refreshed on a NEW frame with a box (a
        # frame without one, the tracker's lost-target message, does not refresh it), and the mission
        # reset clears it with the rest of the mission state
        self.assertEqual(code.count("gcmd_last_box_time_ = now.seconds();"), 1, "refreshed in one place: on a new frame with a box")
        self.assertLess(code.index("if (cache.has_bbox && cache.update_time != gcmd_last_box_frame_) {"),
                       code.index("now.seconds(), gcmd_last_box_time_, gimbal_cmd_require_observer_);"),
                       "the refresh precedes the reference call that reads the box time")
        reset = "gcmd_last_box_time_ = std::numeric_limits<double>::quiet_NaN();"
        self.assertEqual(code.count(reset), 1, "the mission reset clears the box time")
        self.assertRegex(header, r"double gcmd_last_box_frame_ = -1\.0;",
                         "the frame stamp the refresh compares against, in the node's header")
        # validity is sticky across frames: the reference takes no per-frame box flag (a frame
        # without a box, or one the observer's gate rejects, must not drop the command - the
        # 2026-12-29 final review found the flag ANDed into it, the two laws alternating on every
        # tracker dropout), and the 0.5 s is read against the last box's time alone
        self.assertNotIn("has_box", law_code, "the law reads no per-frame box flag")
        self.assertRegex(law_code,
                         r"const bool fresh = std::isfinite\(last_box_time\) &&\s*"
                         r"now - last_box_time < kGimbalCommandVisionTimeout && now >= last_box_time;",
                         "fresh: a finite last-box time, not older than the vision timeout, not in the future")
        # the camera pose's age: /fpv/gimbal's arrival is recorded in its callback (the node's clock),
        # copied with the pose under the same lock, and gates the command (the bridge stops publishing
        # the pose when the flight controller's attitude is stale; before this gate the command ran
        # up to 0.5 s open loop on a frozen camera axis - the final review)
        self.assertEqual(code.count("gimbal_pose_arrival_ = this->get_clock()->now().seconds();"), 1,
                         "the pose's arrival time is stamped where the pose is stored")
        self.assertIn("gimbal_received_ = true;\n        gimbal_pose_arrival_ = this->get_clock()->now().seconds();", code,
                      "stamped together with the pose's received flag")
        timer = self.function_text("control_timer_callback")
        self.assertIn("gimbal_rcvd = gimbal_received_;\n        gimbal_pose_arrival = gimbal_pose_arrival_;\n", timer,
                      "copied with the pose, under the odom lock")
        self.assertRegex(header, r"double gimbal_pose_arrival_ = std::numeric_limits<double>::quiet_NaN\(\);",
                         "no pose seen yet: NaN, which the gate reads as not fresh")
        # no command where the observer is not stepped (the final check of 2026-12-29: in the capture
        # hold and the terminal dropout its output is frozen with the terminal rates, and with the
        # sticky validity the feed-forward slewed the camera on them for 0.5 s): the gate is the
        # capture latch or the terminal dropout's own condition, and that condition is the one the
        # dropout branch reads below - one constant, declared before the publish block
        frozen = "const bool gcmd_frozen = captured_ || (!cache.has_bbox && has_frozen_cmd_ && last_good_range_ < coast_range);"
        self.assertEqual(code.count(frozen), 1, "the frozen-observer gate, once, in the publish block")
        self.assertIn(frozen + "\n", timer)
        self.assertLess(timer.index(frozen), timer.index("const bool gcmd_ok = gref.valid && have_gimbal_pose && !gcmd_frozen &&"),
                        "the gate precedes the validity that reads it")
        self.assertEqual(timer.count("const double coast_range = 12.0;"), 1, "the terminal dropout's range, declared once")
        self.assertLess(timer.index("const double coast_range = 12.0;"), timer.index(frozen),
                        "... above the publish block")
        self.assertIn("const bool terminal_dropout = !cache.has_bbox && has_frozen_cmd_ &&\n        (last_good_range_ < coast_range);", timer,
                      "the dropout branch reads the same three terms the gate reads")
        # before the observer is active, a frame without a box carries the measured sight line only to
        # that frame's stamp: the command carries it on to now (the guidance's az_guid is left as it was)
        self.assertEqual(code.count("double gcmd_az = az_guid, gcmd_el = el_guid;"), 1)
        self.assertIn("if (!lout.valid && !cache.has_bbox && cache.valid) {\n"
                      "            const double delay = clamp(now.seconds() - cache.source_time, 0.0, 0.25);\n"
                      "            gcmd_az = wrapAngle(cache.los_az_world + cache.los_rate * delay);\n"
                      "            gcmd_el = cache.los_el + cache.los_el_rate * delay;",
                      code, "the boxless carry, the same formula as the guidance's box branch")
        self.assertEqual(len(re.findall(r"gcmd_az = |gcmd_el = ", code)), 4, "the carried reference is written in two places only")
        # the switch without a camera pose: said once at the load (the pose switch is
        # gimbal.use_gimbal since it moved into the gimbal group: test_gimbal_group)
        warn = '"gimbal.command_enable is true with gimbal.use_gimbal false: the MISSION gimbal command needs the "'
        self.assertEqual(code.count(warn), 1)
        self.assertLess(code.index(warn), code.index("gimbal.command_enable is true with gimbal.use_gimbal false") + 400)
        self.assertIn("if (gimbal_cmd_enable_ && !use_gimbal_)\n        RCLCPP_WARN(", code)
        self.assertIn("inline constexpr double kGimbalCommandPoseTimeout = 0.1;", law_code)
        self.assertRegex(law_code,
                         r"return std::isfinite\(pose_arrival\) && now - pose_arrival < kGimbalCommandPoseTimeout &&\s*"
                         r"now >= pose_arrival;",
                         "the pose gate: a finite arrival, not older than the pose timeout, not in the future")
        # isolation: the law is the node's alone - the controller, the observer and the limits never
        # see it (so the goldens cannot), and compute_control's interface is as before
        for other in (self.CONTROLLER_H, LESO_H, self.GUIDANCE_LIMITS_H):
            text = other.read_text()
            self.assertNotIn("gimbal_command.h", text, f"{other.name} must not include the law")
            self.assertNotIn("GimbalCommand", text, f"{other.name} must not see the law's types")
        self.assertEqual(node.count("leso_in, own_vel_now, f_axis_now);"), 1, "compute_control's call as before")
        self.assertIn("std::vector<double> compute_control(const Eigen::Matrix3d& R_b2n, double az_bore, double los_az_err,",
                      self.CONTROLLER_H.read_text())
        # the main profile: the command law's keys under gimbal (the block's whole key set and its
        # other three keys are test_gimbal_group's), the law's values - the command is ON in the
        # profile (the user's decision of 2026-12-30; the declared default stays off, as the bridge's
        # switch does) - and the command topic is in the profile's topics exactly when the switch is
        # on (the topics test asserts that set exactly)
        gimbal = params.get("gimbal")
        self.assertIsInstance(gimbal, dict, "config/interceptor_params.yaml: a gimbal block")
        self.assertTrue({name.split(".", 1)[1] for name, *_ in self.GIMBAL_PARAMETERS} <= set(gimbal),
                        "the gimbal block carries the command law's five keys")
        self.assertIs(gimbal["command_enable"], True, "the MISSION gimbal command is on in the profile")
        self.assertEqual(params["topics"].get("gimbal_command"), "/fpv/gimbal_command", "on the default topic")
        self.assertEqual(gimbal["tracking_gain"], 3.0, "the profile carries the law's default gain")
        self.assertEqual(gimbal["error_rate_max"], 15.0 * math.pi / 180.0, "the profile carries the law's error-rate bound")
        self.assertEqual(gimbal["body_feedforward"], 0.0, "the profile carries the law's default feed-forward")
        self.assertIs(gimbal["command_require_observer"], False)
        self.assertEqual((not gimbal["command_enable"]), ("gimbal_command" not in params["topics"]),
                         "the profile's topics carry the command key exactly when the command is enabled")
        # the executor's constants: the command's clamp is the bridge's tracking_max_rate (600 deg/s
        # in both profiles), the vision timeout its los_timeout, and the FOR pairing
        self.assertIn("inline constexpr double kGimbalCommandRateMax = 600.0 * M_PI / 180.0;", law_code)
        self.assertIn("inline constexpr double kGimbalCommandVisionTimeout = 0.5;", law_code)
        self.assertIn("inline constexpr double kGimbalCommandMinProjection = 0.2;", law_code)
        self.assertIn("inline constexpr double kGimbalCommandPoseTimeout = 0.1;", law_code)
        if BRIDGE_PARAMETERS is None:
            return   # no bridge beside this package: its pins are skipped
        self.assertEqual(params["gimbal"]["gimbal_window_min_deg"], 45.0)
        for name in BRIDGE_PROFILES:
            with self.subTest(profile=name):
                path = BRIDGE_PARAMETERS / name
                self.assertTrue(path.is_file(), f"{path} is missing")
                doc = yaml.safe_load(path.read_text())
                bridge_gimbal = next(iter(doc.values()))["ros__parameters"]["gimbal"]
                self.assertEqual(bridge_gimbal.get("tracking_max_rate"), 600.0, "kGimbalCommandRateMax, in deg/s")
                self.assertEqual(bridge_gimbal.get("los_timeout"), 0.5, "kGimbalCommandVisionTimeout")
                self.assertEqual(bridge_gimbal.get("pitch_mission_max"), 90.0 - params["gimbal"]["gimbal_window_min_deg"],
                                 "the FOR pairing: gimbal.gimbal_window_min_deg = 90 - gimbal.pitch_mission_max")
                self.assertIs(bridge_gimbal.get("mission_command_from_interceptor"), True, "the executor takes the command")
                self.assertEqual(bridge_gimbal.get("command_timeout"), 0.1, "and drops it 0.1 s stale (kGimbalCommandPoseTimeout)")

    # ---- the camera on its gimbal: three parameters moved into the gimbal group (2026-12-30) --------------
    # (parameter, type, declared default): the defaults are the controller's own members (has_gimbal_,
    # gimbal_window_min_, gimbal_window_keep_frac_), pinned below
    GIMBAL_MOUNT = (
        ("gimbal.use_gimbal", "bool", "false"),
        ("gimbal.gimbal_window_min_deg", "double", "0.0"),
        ("gimbal.gimbal_window_keep_frac", "double", "0.5"),
    )
    # where they lived until 2026-12-30, and nowhere any more: the node ignores a key it does not
    # declare without a word, so a profile or a tool still carrying one of these would run the
    # camera on a fixed mount, or the MISSION window off, and say nothing
    GIMBAL_MOVED_FROM = ("camera.use_gimbal", "controller.gimbal_window_min_deg",
                         "controller.gimbal_window_keep_frac")

    def test_gimbal_group(self):
        """gimbal.use_gimbal / gimbal.gimbal_window_min_deg / gimbal.gimbal_window_keep_frac
        (2026-12-30, the user's instruction): the camera-on-gimbal parameters moved from the camera
        and the controller groups into gimbal, where the MISSION command of that gimbal lives - the
        group in the name changed, the leaf names, the declared defaults and the values did not.
        Pinned here: the declarations (once each, these defaults, together in the gimbal block after
        every controller declaration, ahead of the command law, in the order of the profile's block)
        and their defaults against the controller's own members; each read back exactly once into
        what uses it (the node's flag, the controller's window setter), the flag loaded before its
        two readers; the whole gimbal block of the main profile - exactly these three and the
        command law's five, in that order; the three profiles' values; and the old names gone from
        the node and from every profile (GIMBAL_MOVED_FROM: an undeclared key is ignored silently).
        The run-time side of the flag is the start-up test's: with gimbal.use_gimbal overridden to
        false the command's load warning names this switch."""
        decl = declared()
        node = NODE_CPP.read_text()
        code = strip_comments(node)
        controller = strip_comments(self.CONTROLLER_H.read_text())
        # declared once each, with these defaults...
        for name, type_, default in self.GIMBAL_MOUNT:
            with self.subTest(parameter=name):
                self.assertEqual(decl.get(name), (type_, default), "declared once, with this default")
                self.assertEqual(node.count('declare_parameter<%s>("%s"' % (type_, name)), 1)
        # ...which are the controller's own: a profile that leaves the key out gets the same value
        self.assertRegex(controller, r"bool has_gimbal_ = false;")
        self.assertRegex(controller, r"double gimbal_window_min_ = 0\.0;")
        self.assertRegex(controller, r"double gimbal_window_keep_frac_ = 0\.5;")
        # read back exactly once each, into what uses them
        flag_load = 'use_gimbal_ = this->get_parameter("gimbal.use_gimbal").as_bool();'
        self.assertEqual(code.count(flag_load), 1, "the load writes the node's flag")
        self.assertEqual(len(re.findall(r"use_gimbal_\s*=(?!=)", code)), 1, "one writer of the flag: the load")
        self.assertIn('controller_->set_gimbal_window(\n'
                      '        this->get_parameter("gimbal.gimbal_window_min_deg").as_double(),\n'
                      '        this->get_parameter("gimbal.gimbal_window_keep_frac").as_double());', code,
                      "the window pair reaches the controller's window setter")
        self.assertEqual(code.count("set_gimbal_window("), 1, "one call: the forwarding")
        for name, *_ in self.GIMBAL_MOUNT:
            self.assertEqual(code.count('get_parameter("%s")' % name), 1, "%s: read back exactly once" % name)
        # the flag is loaded before its two readers: the controller's and the command's load warning
        load = strip_comments(self.function_text("load_parameters"))
        self.assertLess(load.index(flag_load), load.index("controller_->set_gimbal(use_gimbal_);"))
        self.assertLess(load.index(flag_load), load.index("if (gimbal_cmd_enable_ && !use_gimbal_)"))
        # declared together in the gimbal block - after every controller declaration - ahead of the
        # command law, in the order of the profile's block
        declared_at = lambda name: node.index('declare_parameter<%s>("%s"' % (decl[name][0], name))
        last_controller = max(m.start() for m in DECLARE.finditer(node) if m.group(2).startswith("controller."))
        group = self.GIMBAL_MOUNT + self.GIMBAL_PARAMETERS
        at = [declared_at(name) for name, *_ in group]
        self.assertEqual(at, sorted(at), "gimbal.use_gimbal, the window pair, then the command law's five")
        self.assertGreater(at[0], last_controller, "the three left the controller block for the gimbal block")
        # the main profile's gimbal block: exactly these eight keys, in that order
        block = yaml.safe_load(YAML.read_text())["interceptor_node"]["ros__parameters"]["gimbal"]
        self.assertEqual(list(block), [name.split(".", 1)[1] for name, *_ in group],
                         "the gimbal block carries the camera's three and the command law's five, in this order")
        # the values, in the three profiles
        real = dict(leaves(yaml.safe_load(YAML.read_text())["interceptor_node"]["ros__parameters"]))
        harness = dict(leaves(yaml.safe_load(HARNESS_PROFILE.read_text())["interceptor_node"]["ros__parameters"]))
        bench = dict(leaves(yaml.safe_load(BENCH_PROFILE.read_text())["interceptor_node"]["ros__parameters"]))
        self.assertIs(real["gimbal.use_gimbal"], True, "the real machine's camera sits on the gimbal")
        self.assertEqual(real["gimbal.gimbal_window_min_deg"], 45.0,
                         "paired with both bridge profiles' pitch_mission_max (test_gimbal_command_settings)")
        self.assertEqual(real["gimbal.gimbal_window_keep_frac"], 0.5)
        self.assertIs(harness["gimbal.use_gimbal"], True)
        self.assertEqual(harness["gimbal.gimbal_window_min_deg"], 20.0, "the harness profile's own window, as it was")
        self.assertEqual(harness["gimbal.gimbal_window_keep_frac"], 0.5)
        self.assertIs(bench["gimbal.use_gimbal"], True)
        self.assertNotIn("gimbal.gimbal_window_min_deg", bench, "the bench profile leaves the window at its default: off")
        self.assertNotIn("gimbal.gimbal_window_keep_frac", bench)
        # the old names survive nowhere - in the node, in every profile - and the two groups they
        # left carry no key of the gimbal block
        for old in self.GIMBAL_MOVED_FROM:
            with self.subTest(old=old):
                self.assertNotIn('"%s"' % old, node, "the node neither declares nor reads it")
                for path, keys in ((YAML, real), (HARNESS_PROFILE, harness), (BENCH_PROFILE, bench)):
                    self.assertNotIn(old, keys, "%s still carries it: the node would ignore it silently" % path.name)
        for path in (YAML, HARNESS_PROFILE, BENCH_PROFILE):
            doc = yaml.safe_load(path.read_text())["interceptor_node"]["ros__parameters"]
            for group_name in ("camera", "controller"):
                self.assertFalse(set(doc.get(group_name, {})) & set(block),
                                 "%s: the %s block still carries a key of the gimbal block" % (path.name, group_name))


if __name__ == "__main__":
    unittest.main()
