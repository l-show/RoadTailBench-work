import argparse
import glob
import json
from collections import Counter
from pathlib import Path


CAM_NAMES = [
    "CAM_FRONT",
    "CAM_FRONT_RIGHT",
    "CAM_FRONT_LEFT",
    "CAM_BACK",
    "CAM_BACK_RIGHT",
    "CAM_BACK_LEFT",
]


def _camera_frame_map(folder):
    paths = sorted(glob.glob(str(folder / "*.jpg")) + glob.glob(str(folder / "*.png")))
    frame_map = {}
    for path in paths:
        try:
            frame_map[int(Path(path).stem)] = path
        except ValueError:
            continue
    return frame_map


def aligned_camera_images(folders, alignment="capture-order", hold_last=False, end_frame=None):
    camera_images = {
        name: sorted(glob.glob(str(folder / "*.jpg")) + glob.glob(str(folder / "*.png")))
        for name, folder in folders.items()
    }
    empty = [name for name, images in camera_images.items() if not images]
    if empty:
        raise RuntimeError(f"No saved frames for 360 synthesis: {', '.join(empty)}")

    if alignment == "frame-id":
        frame_maps = {name: _camera_frame_map(folder) for name, folder in folders.items()}
        frame_ids = sorted(set().union(*(frames.keys() for frames in frame_maps.values())))
        if hold_last and end_frame is not None and frame_ids:
            positive_diffs = [
                right - left for left, right in zip(frame_ids, frame_ids[1:])
                if right > left
            ]
            step = Counter(positive_diffs).most_common(1)[0][0] if positive_diffs else 1
            next_frame = frame_ids[-1] + step
            while next_frame <= int(end_frame):
                frame_ids.append(next_frame)
                next_frame += step
            if frame_ids[-1] != int(end_frame):
                frame_ids.append(int(end_frame))
        groups = []
        last_paths = {}
        for frame_id in frame_ids:
            group = {}
            complete = True
            for name in CAM_NAMES:
                path = frame_maps[name].get(frame_id)
                if path is not None:
                    last_paths[name] = path
                elif hold_last:
                    path = last_paths.get(name)
                if path is None:
                    complete = False
                    break
                group[name] = path
            if complete:
                groups.append(group)
        return groups

    aligned_frame_count = min(len(images) for images in camera_images.values())
    return [
        {name: camera_images[name][frame_index] for name in CAM_NAMES}
        for frame_index in range(aligned_frame_count)
    ]


def synth_360(
    run_dir,
    fps=20.0,
    output_name="360_surround.mp4",
    alignment="capture-order",
    hold_last=False,
    end_frame=None,
):
    video_dir = Path(run_dir) / "video"
    folders = {name: video_dir / name for name in CAM_NAMES}
    missing = [name for name, path in folders.items() if not path.exists()]
    if missing:
        raise FileNotFoundError(f"Missing frame folders for 360 synthesis: {', '.join(missing)}")

    import cv2
    import numpy as np

    frame_groups = aligned_camera_images(
        folders,
        alignment=alignment,
        hold_last=hold_last,
        end_frame=end_frame,
    )

    output_path = video_dir / output_name
    writer = cv2.VideoWriter(str(output_path), cv2.VideoWriter_fourcc(*"mp4v"), float(fps), (1920, 1080))
    crop_l, crop_r, center = 270, 1010, 640
    written = 0
    for frame_group in frame_groups:
        imgs = {}
        ok = True
        for name in CAM_NAMES:
            img = cv2.imread(frame_group[name])
            if img is None:
                ok = False
                break
            imgs[name] = img
        if not ok:
            continue

        pano = np.concatenate([
            imgs["CAM_BACK"][:, center:crop_r],
            imgs["CAM_BACK_LEFT"][:, crop_l:crop_r],
            imgs["CAM_FRONT_LEFT"][:, crop_l:crop_r],
            imgs["CAM_FRONT"][:, crop_l:crop_r],
            imgs["CAM_FRONT_RIGHT"][:, crop_l:crop_r],
            imgs["CAM_BACK_RIGHT"][:, crop_l:crop_r],
            imgs["CAM_BACK"][:, crop_l:center],
        ], axis=1)
        pano_resized = cv2.resize(pano, (1920, int(720 * 1920 / 4440)))
        canvas = np.zeros((1080, 1920, 3), dtype=np.uint8)
        canvas[35:35 + pano_resized.shape[0], 0:1920] = pano_resized
        grid_y = 1080 - 720
        canvas[grid_y:grid_y + 360, 0:640] = cv2.resize(imgs["CAM_FRONT_LEFT"], (640, 360))
        canvas[grid_y:grid_y + 360, 640:1280] = cv2.resize(imgs["CAM_FRONT"], (640, 360))
        canvas[grid_y:grid_y + 360, 1280:1920] = cv2.resize(imgs["CAM_FRONT_RIGHT"], (640, 360))
        canvas[grid_y + 360:1080, 0:640] = cv2.resize(imgs["CAM_BACK_LEFT"], (640, 360))
        canvas[grid_y + 360:1080, 640:1280] = cv2.resize(imgs["CAM_BACK"], (640, 360))
        canvas[grid_y + 360:1080, 1280:1920] = cv2.resize(imgs["CAM_BACK_RIGHT"], (640, 360))
        writer.write(canvas)
        written += 1
    writer.release()
    print(output_path)
    print(f"[leaderboard-video] wrote {written} frames")
    print(f"[leaderboard-video] alignment={alignment} hold_last={hold_last}")
    if end_frame is not None:
        print(f"[leaderboard-video] extended through frame {int(end_frame)}")
    return str(output_path)


def main():
    parser = argparse.ArgumentParser(description="RoadTailBench video utilities.")
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--mode", choices=["synth-360"], default="synth-360")
    parser.add_argument("--fps", default=20.0, type=float)
    parser.add_argument("--output-name", default="360_surround.mp4")
    parser.add_argument("--alignment", choices=["capture-order", "frame-id"], default="capture-order")
    parser.add_argument("--hold-last", action="store_true")
    parser.add_argument("--extend-to-frame", type=int, default=None)
    parser.add_argument("--extend-to-log", action="store_true")
    args = parser.parse_args()
    if args.mode == "synth-360":
        end_frame = args.extend_to_frame
        if args.extend_to_log:
            log_path = Path(args.run_dir) / "leaderboard_frame_log.jsonl"
            if not log_path.exists():
                raise SystemExit(f"Missing frame log for --extend-to-log: {log_path}")
            try:
                with log_path.open("r", encoding="utf-8") as stream:
                    end_frame = max(int(json.loads(line)["frame"]) for line in stream if line.strip())
            except (KeyError, TypeError, ValueError) as exc:
                raise SystemExit(f"Invalid frame log for --extend-to-log: {exc}")
        synth_360(
            args.run_dir,
            args.fps,
            output_name=args.output_name,
            alignment=args.alignment,
            hold_last=args.hold_last,
            end_frame=end_frame,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
