import argparse
from pathlib import Path

from leaderboard.core.io import load_json, load_jsonl, save_json
from leaderboard.core.metrics_csv import save_metrics_csv
from leaderboard.metrics.evaluator import evaluate_leaderboard
from leaderboard.metrics.completion_policy import evaluation_config


def reject_placeholder(path, label):
    text = str(path)
    if "<" in text or ">" in text:
        raise SystemExit(
            f"{label} contains a placeholder: {text}\n"
            "Replace <run> with a real output directory name, for example RTB116_20260617_160038."
        )
    if not Path(text).exists():
        raise SystemExit(f"{label} does not exist: {text}")


def main():
    parser = argparse.ArgumentParser(description="Evaluate leaderboard metrics from frame log and config JSON.")
    parser.add_argument("--frames", required=True)
    parser.add_argument("--config", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--csv-output", default="", help="Optional CSV output path for flattened metric scores.")
    parser.add_argument("--summary", default="", help="Runtime summary (defaults to config-adjacent leaderboard_run_summary.json).")
    parser.add_argument("--log", default="", help="Optional expert scenario stdout for completion evidence.")
    parser.add_argument("--ego-mode", choices=("scene_ego", "agent_ego"), help="Explicitly identify expert replay or model closed loop.")
    args = parser.parse_args()
    reject_placeholder(args.frames, "--frames")
    reject_placeholder(args.config, "--config")
    frames = load_jsonl(args.frames)
    config = load_json(args.config)
    summary_path = Path(args.summary) if args.summary else Path(args.config).parent / "leaderboard_run_summary.json"
    if args.summary:
        reject_placeholder(args.summary, "--summary")
    summary = load_json(summary_path) if summary_path.is_file() else None
    log_text = None
    if args.log:
        reject_placeholder(args.log, "--log")
        log_text = Path(args.log).read_text(encoding="utf-8", errors="replace")
    config = evaluation_config(config, summary, args.ego_mode, log_text)
    result = evaluate_leaderboard(frames, config)
    save_json(args.output, result)
    if args.csv_output:
        save_metrics_csv(args.csv_output, result)
        print(f"[leaderboard] wrote {args.csv_output}", flush=True)
    print(f"[leaderboard] wrote {args.output}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
