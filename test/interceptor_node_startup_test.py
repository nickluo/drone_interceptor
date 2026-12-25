#!/usr/bin/env python3
"""The guidance node starts on the flight profile and gets as far as its [LESO-CFG] record.

The controller's unit tests link the controller, not the node: a mistake that only the running node
makes - a value passed to a log call as a string argument, a parameter read before it is declared -
passes all of them and takes every flight of a batch down with it (2026-12-25: three sorties
"interceptor exited early", exit code -11, from a format literal placed after the comma).

    interceptor_node_startup_test.py <node executable> <profile yaml>

Exit 0 when the record was printed by a process that was still alive afterwards and the record ends
with the axial push's two fields (axLos, axFrac) and the drag feed-forward's coefficient (drg); 1 otherwise. The node runs in a private ROS domain (NODE_STARTUP_TEST_DOMAIN,
default 96) and is stopped with SIGINT.
"""

import os
import re
import signal
import subprocess
import sys
import threading
import time


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    node, profile = sys.argv[1], sys.argv[2]
    env = dict(os.environ, ROS_DOMAIN_ID=os.environ.get("NODE_STARTUP_TEST_DOMAIN", "96"))
    proc = subprocess.Popen([node, "--ros-args", "--params-file", profile],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
    watchdog = threading.Timer(20.0, proc.kill, args=[signal.SIGKILL])
    watchdog.daemon = True
    watchdog.start()
    record = None
    reason = None
    try:
        while True:
            line = proc.stdout.readline()
            if not line:
                reason = "the node ended before printing its [LESO-CFG] record (exit code %s)" % proc.poll()
                break
            if "[LESO-CFG]" in line:
                record = line
                break
        if record is not None:
            time.sleep(1.0)
            if proc.poll() is not None:
                reason = "the node ended by itself one second after its record (exit code %s)" % proc.returncode
    finally:
        watchdog.cancel()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
    if reason is not None:
        print("interceptor_node_startup_test: FAIL - %s" % reason)
        return 1
    tail = re.sub(r"\x1b\[[0-9;]*m", "", record[record.rfind("cap="):]).rstrip()   # console colour codes
    print("interceptor_node_startup_test: %s" % tail)
    if not re.search(r" axLos=[01] axFrac=[0-9]+\.[0-9]{2} drg=[0-9]+\.[0-9]{4}$", tail):
        print("interceptor_node_startup_test: FAIL - the record does not end with the axial push's two fields "
              "and the drag coefficient")
        return 1
    print("interceptor_node_startup_test: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
