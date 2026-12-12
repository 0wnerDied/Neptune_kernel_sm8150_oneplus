# SPDX-License-Identifier: GPL-2.0-only
"""Measure unambiguous RCU callbacks and idle transitions per CPU."""

import re
from collections import Counter


def collect(log):
    start = re.search(r"\[\s*([\d.]+)\] scsi host0: ufshcd", log)
    end = re.search(r"\[\s*([\d.]+)\] Run /init as init process", log)
    header = "PSCI_TEST\npsci_idle\nY\nqemu-wfi\nTRACE_BEGIN\n"
    _, marker, events = log.partition(header)
    events, done, _ = events.partition("\nTRACE_DONE\n")
    entries = re.search(r"entries-in-buffer/entries-written: (\d+)/(\d+)", events)
    if not start or not end or not marker or not done or "Kernel panic" in log:
        raise ValueError("Incomplete RCU trace")
    if not entries or entries[1] != entries[2]:
        raise ValueError("Missing or overrun trace buffer")
    begin, stop = float(start[1]), float(end[1])
    queue, active = {}, {}
    delays = []
    states = Counter()
    watching = False
    pattern = re.compile(r"\[(\d+)\]\s+(\S+)\s+([\d.]+): (\w+): (.*)")
    for cpu, flags, timestamp, event, params in pattern.findall(events):
        now = float(timestamp)
        if not begin <= now <= stop:
            continue
        if event == "cpu_idle":
            state = int(params.split("=")[1].split()[0])
            if state == 1:
                active[cpu] = []
            elif state == 4294967295 and cpu in active:
                # A pending reschedule can cancel entry before the WFI.
                empty = "resched" if flags[1:2] in ("n", "N", "b", "B") else "missing"
                states[" ".join(active.pop(cpu)) or empty] += 1
        elif event == "rcu_watching":
            transition = params.split()[0]
            if transition in ("Start", "End"):
                watching = True
                if cpu in active:
                    active[cpu].append(transition)
        elif "func=percpu_ref_switch_to_atomic_rcu" in params:
            pointer = params.split("rhp=")[1].split()[0]
            if event == "rcu_callback":
                # Early printk can mask every pointer with the same placeholder.
                if pointer in queue:
                    raise ValueError("Ambiguous percpu_ref RCU callbacks")
                queue[pointer] = now
            elif event == "rcu_invoke_callback":
                if pointer not in queue or now < queue[pointer]:
                    raise ValueError("Unmatched percpu_ref RCU callback")
                delays.append(round((now - queue.pop(pointer)) * 1000, 3))
    if not watching or not states:
        raise ValueError("Missing RCU or CPU idle events")
    return {
        "to_init_s": stop,
        "percpu_ref_switch_to_atomic_rcu_ms": delays,
        "idle_state1_rcu": dict(states),
        "all_queues_done": len(delays) == 6 and not queue,
        "powerdown": "reboot: Power down" in log,
    }
