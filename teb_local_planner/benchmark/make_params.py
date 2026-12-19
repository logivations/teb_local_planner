#!/usr/bin/env python3
"""Parameter file for teb_bench from a parameter dump of the controller server.

    ros2 param dump /controller_server > controller_server.yaml      (on the AMR, or a simulation)
    make_params.py controller_server.yaml bench_params.yaml

Keeps the TEB controller plugins with the parameters they run with and adds a local costmap of the
production size without layers (TEB only takes its size and frame from it).
"""
import sys

import yaml


def main():
    dump, out = sys.argv[1], sys.argv[2]
    params = next(iter(yaml.safe_load(open(dump)).values()))["ros__parameters"]
    plugins = {
        name: value
        for name, value in params.items()
        if isinstance(value, dict) and value.get("plugin") == "teb_local_planner::TebLocalPlannerROS"
    }
    for plugin in plugins.values():
        # both work on the wall clock of the drive: a replay runs as fast as it computes
        plugin["control_latency_s"] = 0.0
        plugin["control_accel_feedforward_s"] = 0.0
    footprint = next(iter(plugins.values()))["footprint_model"]["vertices"]
    bench = {
        "controller_server": {
            "ros__parameters": dict(plugins, controller_frequency=params.get("controller_frequency", 20.0))
        },
        "local_costmap": {
            "local_costmap": {
                "ros__parameters": {
                    "global_frame": "odom",
                    "robot_base_frame": "base_link",
                    "rolling_window": True,
                    "width": 10,
                    "height": 10,
                    "resolution": 0.04,
                    "plugins": ["inflation_layer"],
                    "inflation_layer": {"plugin": "nav2_costmap_2d::InflationLayer"},
                    "footprint": footprint,
                }
            }
        },
    }
    yaml.safe_dump(bench, open(out, "w"))
    print("plugins:", ", ".join(sorted(plugins)))


if __name__ == "__main__":
    main()
