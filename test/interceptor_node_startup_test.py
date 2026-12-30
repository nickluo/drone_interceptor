#!/usr/bin/env python3
"""The guidance node starts on the flight profile and gets as far as its [LESO-CFG] record.

The controller's unit tests link the controller, not the node: a mistake that only the running node
makes - a value passed to a log call as a string argument, a parameter read before it is declared -
passes all of them and takes every flight of a batch down with it (2026-12-25: three sorties
"interceptor exited early", exit code -11, from a format literal placed after the comma).

interceptor_node_startup_test.py <node executable> <profile yaml>

Three cases, each on the profile given:
  1. as is - the profile ships the MISSION gimbal command on (2026-12-30): the '[GIMBAL-CMD]
     topic=... gain=... ff=... requireObserver=...' line, its values read from the profile, is
     printed; the node is still alive one second after its [LESO-CFG] record; the record ends with
     the axial push's two fields (axLos, axFrac) and the drag feed-forward's coefficient (drg); the
     load does not warn that gimbal.use_gimbal is false (the profile's key is true, read where it
     lives since it moved into the gimbal group); and about two seconds after the [GIMBAL-CMD] line
     the one-shot warning '[GIMBAL-CMD] no subscriber on ...' follows (no bridge runs here) - once;
  2. with gimbal.command_enable:=false: the record as in case 1, and nothing of the MISSION gimbal
     command is logged ([GIMBAL-CMD]: the switch is off, so no publisher and no warning);
  3. with gimbal.use_gimbal:=false: the record as in case 1, and once the load's warning that names
     this switch - the key is read from a params file under its name in the gimbal group.
Exit 1 otherwise. The node runs in a private ROS domain (NODE_STARTUP_TEST_DOMAIN, default 96) and
is stopped with SIGINT. Cases 1 and 3 need quadrotor_msgs/msg/GimbalCommand at run time: the
workspace the node was built against must be sourced (the overlay that carries the message).
"""

import os
import re
import signal
import subprocess
import sys
import threading
import time

import yaml


COLOUR = re.compile(r"\x1b\[[0-9;]*m")   # console colour codes
USE_GIMBAL_WARN = ("gimbal.command_enable is true with gimbal.use_gimbal false: the MISSION gimbal command "
                   "needs the camera pose and will be published as invalid")


class Node:
    """The node on the profile, its output collected line by line with arrival times."""

    def __init__(self, binary, profile, extra):
        env = dict(os.environ, ROS_DOMAIN_ID=os.environ.get("NODE_STARTUP_TEST_DOMAIN", "96"))
        self.proc = subprocess.Popen([binary, "--ros-args", "--params-file", profile, *extra],
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
        self.started = time.monotonic()
        self.watchdog = threading.Timer(40.0, self.proc.kill, args=[signal.SIGKILL])
        self.watchdog.daemon = True
        self.watchdog.start()
        self.lines = []            # (seconds since the start, the line without colour codes)
        self.condition = threading.Condition()
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def _read(self):
        for line in self.proc.stdout:
            with self.condition:
                self.lines.append((time.monotonic() - self.started, COLOUR.sub("", line)))
                self.condition.notify_all()

    def wait_for(self, needle, timeout):
        """The (arrival time, line) of the first line containing `needle` within `timeout` seconds
        from now, or None."""
        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                for at, line in self.lines:
                    if needle in line:
                        return at, line
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self.condition.wait(remaining)

    def count(self, needle):
        with self.condition:
            return sum(1 for _, line in self.lines if needle in line)

    def alive(self):
        return self.proc.poll() is None

    def stop(self):
        self.watchdog.cancel()
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.reader.join(timeout=5)


def expected_gimbal_line(profile):
    """The [GIMBAL-CMD] line the node prints for the profile's MISSION gimbal command, and its
    no-subscriber warning - from the profile's values."""
    with open(profile) as stream:
        params = yaml.safe_load(stream)["interceptor_node"]["ros__parameters"]
    gimbal = params["gimbal"]
    topic = params["topics"]["gimbal_command"]
    line = "[GIMBAL-CMD] topic=%s gain=%.1f ff=%.2f requireObserver=%d" % (
        topic, gimbal["tracking_gain"], gimbal["body_feedforward"], int(gimbal["command_require_observer"]))
    return line, "[GIMBAL-CMD] no subscriber on %s" % topic


def record_or_reason(node, what):
    """Waits for the [LESO-CFG] record. None when the node is still alive one second after it and
    the record ends with the axial push's two fields (axLos, axFrac) and the drag feed-forward's
    coefficient (drg); otherwise the reason, prefixed with `what`."""
    found = node.wait_for("[LESO-CFG]", 20.0)
    if found is None:
        if not node.alive():
            return "%s: the node ended before printing its [LESO-CFG] record (exit code %s):\n%s" % (
                what, node.proc.returncode, "".join(text for _, text in node.lines))
        return "%s: the node printed no [LESO-CFG] record within 20 s:\n%s" % (
            what, "".join(text for _, text in node.lines))
    record = found[1]
    time.sleep(1.0)
    if not node.alive():
        return "%s: the node ended by itself one second after its record (exit code %s)" % (what, node.proc.returncode)
    tail = record[record.rfind("cap="):].rstrip()
    if not re.search(r" axLos=[01] axFrac=[0-9]+\.[0-9]{2} drg=[0-9]+\.[0-9]{4}$", tail):
        return "%s: the record does not end with the axial push's two fields and the drag coefficient" % what
    return None


def on_case(binary, profile):
    """Case 1: the command as shipped - the [GIMBAL-CMD] line, the node alive after it, the
    record, and the one-shot no-subscriber warning about two seconds after the line."""
    line, warning = expected_gimbal_line(profile)
    node = Node(binary, profile, ())
    try:
        found = node.wait_for(line, 20.0)
        if found is None:
            if not node.alive():
                return ("the profile ships gimbal.command_enable on, yet the node ended before its [GIMBAL-CMD] "
                        "line (exit code %s):\n%s" % (node.proc.returncode,
                                                      "".join(text for _, text in node.lines)))
            return "the profile ships gimbal.command_enable on, yet the node printed no '%s' line within 20 s:\n%s" % (
                line, "".join(text for _, text in node.lines))
        at_line = found[0]
        reason = record_or_reason(node, "gimbal.command_enable on")
        if reason is not None:
            return reason
        # said at the load, so it is there by now if the profile's gimbal.use_gimbal did not reach
        # the node as true
        if node.count(USE_GIMBAL_WARN) != 0:
            return "the profile ships gimbal.use_gimbal true, yet the node warns that it is false: the load did not read the profile's key"
        warned = node.wait_for(warning, 6.0)
        if warned is None:
            return "no '%s' warning within 6 s of the [GIMBAL-CMD] line (no bridge runs here)" % warning
        delay = warned[0] - at_line
        if not 1.0 <= delay <= 4.5:
            return "the no-subscriber warning came %.2f s after the [GIMBAL-CMD] line, not about two" % delay
        # one shot: the timer is a two-second one; a warning that repeats would come back within
        # the next period
        time.sleep(2.5)
        if not node.alive():
            return "the node ended after its warning (exit code %s)" % node.proc.returncode
        if node.count(warning) != 1:
            return "the no-subscriber warning was logged %d times: it is one shot" % node.count(warning)
        if node.count(line) != 1:
            return "the [GIMBAL-CMD] line was logged %d times" % node.count(line)
        return None
    finally:
        node.stop()


def off_case(binary, profile):
    """Case 2: the command switched off from the command line - the record as in case 1, and
    nothing of the command is logged."""
    node = Node(binary, profile, ("-p", "gimbal.command_enable:=false"))
    try:
        reason = record_or_reason(node, "gimbal.command_enable off")
        if reason is not None:
            return reason
        # the one-shot no-subscriber warning would come two seconds after the start: give it time
        node.wait_for("[GIMBAL-CMD]", max(0.0, 3.5 - (time.monotonic() - node.started)))
        logged = node.count("[GIMBAL-CMD]")
        if logged != 0:
            return "gimbal.command_enable is off, yet the node logged [GIMBAL-CMD] %d time(s):\n%s" % (
                logged, "".join(text for _, text in node.lines if "[GIMBAL-CMD]" in text))
        return None
    finally:
        node.stop()


def fixed_mount_case(binary, profile):
    """Case 3: gimbal.use_gimbal overridden to false from the command line - the record as in case 1
    and, once, the load's warning that names this switch (with the command on)."""
    node = Node(binary, profile, ("-p", "gimbal.use_gimbal:=false"))
    try:
        reason = record_or_reason(node, "gimbal.use_gimbal false")
        if reason is not None:
            return reason
        if node.count(USE_GIMBAL_WARN) == 0:
            return "gimbal.use_gimbal is overridden to false with the command on, yet the node logged no warning that names it"
        # said once, at the load
        time.sleep(1.0)
        logged = node.count(USE_GIMBAL_WARN)
        if logged != 1:
            return "the gimbal.use_gimbal warning was logged %d times: it is said once, at the load" % logged
        return None
    finally:
        node.stop()


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    node, profile = sys.argv[1], sys.argv[2]
    reason = on_case(node, profile)
    if reason is not None:
        print("interceptor_node_startup_test: FAIL - %s" % reason)
        return 1
    print("interceptor_node_startup_test: PASS")
    reason = off_case(node, profile)
    if reason is not None:
        print("interceptor_node_startup_test: FAIL (gimbal command off) - %s" % reason)
        return 1
    print("interceptor_node_startup_test: PASS (gimbal command off)")
    reason = fixed_mount_case(node, profile)
    if reason is not None:
        print("interceptor_node_startup_test: FAIL (gimbal.use_gimbal false) - %s" % reason)
        return 1
    print("interceptor_node_startup_test: PASS (gimbal.use_gimbal false)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
