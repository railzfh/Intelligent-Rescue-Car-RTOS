"""CLI runner for single-match SIL runs, live OpenCV playback, and dirty-env stress benchmarks."""
from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict
import json
from pathlib import Path
import statistics
import sys
import time
from typing import Any, Dict, List, Optional

from maixcam.protocol import TEAM_BLUE, TEAM_RED

from .config import DISTURBANCE_PROFILES, ScenarioConfig
from .simulator import SilSimulator, SimFrameSnapshot, SimRunReport


def _parse_team(value: str) -> int:
    low = value.strip().lower()
    if low in ("red", "1", "r"):
        return TEAM_RED
    if low in ("blue", "2", "b"):
        return TEAM_BLUE
    raise argparse.ArgumentTypeError(f"Invalid team {value!r}; expected 'red' or 'blue'")


def format_single_report(rep: SimRunReport) -> str:
    team_str = "RED" if rep.scenario.team == TEAM_RED else "BLUE"
    fg = f"{rep.first_green_time_s:.1f}s" if rep.first_green_time_s is not None else "NEVER"
    lines = [
        f"=== SIL Run Report ({team_str} Z{rep.scenario.start_zone} LOAD:{rep.scenario.max_materials_per_trip} "
        f"layout={rep.scenario.layout} profile={rep.scenario.profile_name} seed={rep.scenario.seed}) ===",
        f"  Status        : final={rep.final_state} elapsed={rep.match_elapsed_s:.1f}s launched={rep.launched}"
        + (f" FAULT from {rep.fault_stop_from} @ {rep.fault_stop_time_s:.1f}s" if rep.fault_stop_hit else ""),
        f"  Score (Truth) : {rep.true_score} pts  | FirstGreen={'LEGAL' if rep.first_green_legal else 'NO'} ({fg})",
        f"  Scored (G/B/O): {rep.scored_green}/{rep.scored_black}/{rep.scored_orange}  "
        f"| FW Reported: {rep.fw_delivered_green}/{rep.fw_delivered_black}/{rep.fw_delivered_orange}  "
        f"| Phantom: {rep.phantom_deliveries}",
        f"  Drop Quality  : trips={rep.trips_to_drop} wrong_half={rep.wrong_half_blocks} "
        f"on_ramp={rep.stranded_on_ramp} cyan_in_zone={rep.cyan_in_zone} opp_zone={rep.blocks_in_opp_zone}",
        f"  Liveness      : inspect={rep.inspect_attempts} backout={rep.backout_count} escape={rep.escape_count} "
        f"search_bounce={rep.search_approach_bounces} home_bounce={rep.find_home_approach_bounces} "
        f"longest={rep.longest_state_name}({rep.longest_state_s:.1f}s)",
        f"  Vision Link   : sent={rep.vision_frames_sent} dropped={rep.vision_frames_dropped}",
        f"  State Time(s) : {rep.state_time_s}",
    ]
    if rep.violations:
        lines.append("  Rule Violations:")
        for v in rep.violations:
            lines.append(f"    - [{v.severity.upper()} @ {v.time_ms/1000.0:5.1f}s] {v.code}: {v.detail}")
    else:
        lines.append("  Rule Violations: NONE")
    return "\n".join(lines)


def run_benchmark_matrix(
    seeds: int = 4,
    duration_s: float = 180.0,
    include_multiload: bool = True,
) -> Dict[str, Any]:
    """Run read-only stress benchmark across clean, real, dirty, adversarial, and multi-load scenarios."""
    suite_defs = [
        ("phase1_clean", dict(layout="phase1_greens", profile_name="clean", max_materials_per_trip=1)),
        ("phase1_dirty", dict(layout="phase1_greens", profile_name="dirty_stress", max_materials_per_trip=1)),
        ("official_clean_L1", dict(layout="official_cluster", profile_name="clean", max_materials_per_trip=1)),
        ("official_mild_L1", dict(layout="official_cluster", profile_name="mild_real", max_materials_per_trip=1)),
        ("official_dirty_L1", dict(layout="official_cluster", profile_name="dirty_stress", max_materials_per_trip=1)),
        ("official_opp_L1", dict(layout="official_cluster", profile_name="adversarial_opp", max_materials_per_trip=1)),
        ("cyan_trap_dirty_L1", dict(layout="cyan_trap", profile_name="dirty_stress", max_materials_per_trip=1)),
        ("scattered_dirty_L1", dict(layout="scattered_midgame", profile_name="dirty_stress", max_materials_per_trip=1)),
    ]
    if include_multiload:
        suite_defs.extend(
            [
                ("official_mild_L2", dict(layout="official_cluster", profile_name="mild_real", max_materials_per_trip=2)),
                ("official_dirty_L3", dict(layout="official_cluster", profile_name="dirty_stress", max_materials_per_trip=3)),
            ]
        )

    all_groups: List[Dict[str, Any]] = []
    t_start = time.perf_counter()

    for group_name, kwargs in suite_defs:
        reps: List[SimRunReport] = []
        for i in range(seeds):
            # Rotate across both teams and all 4 start zones to expose any symmetry / quadrant bugs.
            team = TEAM_RED if (i % 2 == 0) else TEAM_BLUE
            start_zone = (i % 4) + 1
            sc = ScenarioConfig(
                team=team,
                start_zone=start_zone,
                seed=100 + i * 17,
                duration_s=duration_s,
                **kwargs,
            )
            reps.append(SilSimulator(sc).run())

        scores = [r.true_score for r in reps]
        fg_ok = sum(1 for r in reps if r.first_green_legal)
        fg_times = [r.first_green_time_s for r in reps if r.first_green_time_s is not None]
        faults = sum(1 for r in reps if r.fault_stop_hit)
        hard_v_runs = sum(1 for r in reps if r.hard_violations)
        viol_counter = Counter(v.code for r in reps for v in r.violations)
        state_avg: Dict[str, float] = {}
        all_states = {st for r in reps for st in r.state_time_s}
        for st in all_states:
            state_avg[st] = round(sum(r.state_time_s.get(st, 0.0) for r in reps) / len(reps), 1)

        all_groups.append(
            {
                "group": group_name,
                "runs": len(reps),
                "avg_score": round(statistics.mean(scores), 1),
                "min_score": min(scores),
                "max_score": max(scores),
                "first_green_rate": round(100.0 * fg_ok / len(reps), 1),
                "avg_first_green_s": round(statistics.mean(fg_times), 1) if fg_times else None,
                "avg_scored_g": round(statistics.mean(r.scored_green for r in reps), 2),
                "avg_scored_b": round(statistics.mean(r.scored_black for r in reps), 2),
                "avg_scored_o": round(statistics.mean(r.scored_orange for r in reps), 2),
                "avg_trips": round(statistics.mean(r.trips_to_drop for r in reps), 2),
                "avg_phantom": round(statistics.mean(r.phantom_deliveries for r in reps), 2),
                "avg_wrong_half": round(statistics.mean(r.wrong_half_blocks for r in reps), 2),
                "avg_on_ramp": round(statistics.mean(r.stranded_on_ramp for r in reps), 2),
                "avg_cyan_in_zone": round(statistics.mean(r.cyan_in_zone for r in reps), 2),
                "avg_backout": round(statistics.mean(r.backout_count for r in reps), 1),
                "avg_escape": round(statistics.mean(r.escape_count for r in reps), 1),
                "avg_longest_state_s": round(statistics.mean(r.longest_state_s for r in reps), 1),
                "fault_stops": faults,
                "hard_violation_runs": hard_v_runs,
                "violation_counts": dict(viol_counter),
                "avg_state_time_s": dict(sorted(state_avg.items(), key=lambda kv: -kv[1])),
            }
        )

    return {
        "wall_time_s": round(time.perf_counter() - t_start, 2),
        "seeds_per_group": seeds,
        "duration_s": duration_s,
        "groups": all_groups,
    }


def print_benchmark_summary(summary: Dict[str, Any]) -> None:
    print(
        f"\n=== Read-Only SIL Dirty-Environment Health Benchmark "
        f"({summary['seeds_per_group']} seeds/group, {summary['duration_s']:.0f}s/match, "
        f"wall={summary['wall_time_s']:.1f}s) ==="
    )
    hdr = (
        f"{'Group':20s} {'Score(min-max)':15s} {'1stG%':6s} {'1stGs':6s} "
        f"{'G/B/O':11s} {'Trips':5s} {'Phant':5s} {'WrHlf':5s} {'Ramp':4s} "
        f"{'CyanZ':5s} {'Back':5s} {'Esc':4s} {'Fault':5s} {'HardV':5s}"
    )
    print(hdr)
    print("-" * len(hdr))
    for g in summary["groups"]:
        score_str = f"{g['avg_score']:4.1f} ({g['min_score']}-{g['max_score']})"
        fg_s = f"{g['avg_first_green_s']:5.1f}" if g["avg_first_green_s"] is not None else "  N/A"
        gbo = f"{g['avg_scored_g']:.1f}/{g['avg_scored_b']:.1f}/{g['avg_scored_o']:.1f}"
        print(
            f"{g['group']:20s} {score_str:15s} {g['first_green_rate']:5.0f}% {fg_s:6s} "
            f"{gbo:11s} {g['avg_trips']:5.1f} {g['avg_phantom']:5.1f} {g['avg_wrong_half']:5.1f} "
            f"{g['avg_on_ramp']:4.1f} {g['avg_cyan_in_zone']:5.1f} {g['avg_backout']:5.1f} "
            f"{g['avg_escape']:4.1f} {g['fault_stops']:5d} {g['hard_violation_runs']:5d}"
        )
        if g["violation_counts"]:
            print(f"    violations: {g['violation_counts']}")
        top_states = list(g["avg_state_time_s"].items())[:5]
        st_str = ", ".join(f"{k}={v:.1f}s" for k, v in top_states)
        print(f"    top states: {st_str} (max streak avg={g['avg_longest_state_s']:.1f}s)")


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--team", type=_parse_team, default=TEAM_RED, help="red or blue (default: red)")
    parser.add_argument("--zone", type=int, choices=[1, 2, 3, 4], default=1, help="Start zone Z1..Z4")
    parser.add_argument("--load", type=int, choices=[1, 2, 3], default=1, help="max_materials_per_trip (1..3)")
    parser.add_argument(
        "--layout",
        choices=["official_cluster", "phase1_greens", "scattered_midgame", "cyan_trap"],
        default="official_cluster",
        help="Arena block layout",
    )
    parser.add_argument(
        "--profile",
        choices=sorted(DISTURBANCE_PROFILES.keys()),
        default="dirty_stress",
        help="Disturbance profile",
    )
    parser.add_argument("--heading", choices=["depth", "center", "side"], default="depth", help="Start heading mode")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic RNG seed")
    parser.add_argument("--duration", type=float, default=180.0, help="Match duration in seconds")
    parser.add_argument("--gui", action="store_true", help="Launch live dual-pane OpenCV window")
    parser.add_argument("--speed", type=float, default=4.0, help="Playback speed multiplier in --gui mode")
    parser.add_argument("--save-snapshot", type=Path, default=None, help="Save final composite PNG frame")
    parser.add_argument("--benchmark", action="store_true", help="Run full dirty-environment stress benchmark suite")
    parser.add_argument("--seeds", type=int, default=4, help="Seeds per benchmark group (default: 4)")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report output")
    args = parser.parse_args(argv)

    if args.benchmark:
        summary = run_benchmark_matrix(seeds=args.seeds, duration_s=args.duration)
        print_benchmark_summary(summary)
        if args.json_out is not None:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
            print(f"\nSaved JSON summary to {args.json_out}")
        return 0

    sc = ScenarioConfig(
        team=args.team,
        start_zone=args.zone,
        max_materials_per_trip=args.load,
        layout=args.layout,
        profile_name=args.profile,
        seed=args.seed,
        duration_s=args.duration,
        start_heading_mode=args.heading,
    )
    sim = SilSimulator(sc)
    last_snap: List[SimFrameSnapshot] = []
    vis_cb = None
    if args.gui:
        from .visualizer import LiveVisualizer

        vis_cb = LiveVisualizer(initial_speed=args.speed)

    def _on_frame(s: SilSimulator, snap: SimFrameSnapshot) -> bool:
        if args.save_snapshot is not None:
            if not last_snap:
                last_snap.append(snap)
            else:
                last_snap[0] = snap
        if vis_cb is not None:
            return vis_cb(s, snap)
        return True

    rep = sim.run(on_frame=_on_frame if (args.gui or args.save_snapshot is not None) else None)
    if vis_cb is not None:
        vis_cb.close()
    if args.save_snapshot is not None and last_snap:
        from .visualizer import save_snapshot_png

        save_snapshot_png(sim, last_snap[0], args.save_snapshot)
        print(f"Saved snapshot PNG to {args.save_snapshot}")

    print(format_single_report(rep))
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        payload = asdict(rep)
        args.json_out.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
