#!/usr/bin/python3
"""Export an actually discovered publisher/topic/subscriber graph as Graphviz DOT."""

import argparse
from collections import defaultdict
import json
import sys
import time

import rclpy
from rclpy.node import Node


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--discovery-seconds", type=float, default=3)
    opt = p.parse_args()
    rclpy.init()
    node = Node("taccap_graph_export")
    try:
        deadline = time.monotonic() + opt.discovery_seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        groups = defaultdict(list)

        def ids(endpoints):
            return tuple(sorted({e.node_namespace.rstrip("/") + "/" + e.node_name
                                 for e in endpoints}))

        for topic, types in sorted(node.get_topic_names_and_types()):
            if not topic.startswith(("/taccap/left/", "/taccap/right/")):
                continue
            pubs = ids(node.get_publishers_info_by_topic(topic))
            if not pubs:
                continue
            subs = ids(node.get_subscriptions_info_by_topic(topic))
            prefix, leaf = topic.rsplit("/", 1)
            groups[(pubs, prefix, subs)].append(leaf + " : " + ",".join(
                t.split("/")[-1] for t in types))
        if not groups:
            print("No active /taccap/{left,right} publishers found", file=sys.stderr)
            return 1
        q = json.dumps
        print('digraph followers {\nrankdir=LR; node [fontname="sans-serif"];')
        for i, ((pubs, prefix, subs), lines) in enumerate(groups.items()):
            label = prefix + "/\n" + "\n".join(lines)
            print(f'g{i} [shape=box,label={q(label)}];')
            for source in pubs:
                print(f'{q(source)} -> g{i};')
            for target in subs:
                print(f'g{i} -> {q(target)};')
        print("}")
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
