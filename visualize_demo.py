"""
Combines and cleans data from franka arm and realsense cameras.

Outputs
- A video of the demonstration including joint angle plots and RGB cameras
- An .h5 file containing processed data
"""

import os
import pickle as pkl
import re
import shutil
import stat
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

import cv2
import h5py
import matplotlib

matplotlib.use("Agg", force=True)
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg as FigureCanvas
from tqdm import tqdm

# Set global matplotlib settings for better quality
plt.rcParams['text.antialiased'] = True
plt.rcParams['lines.antialiased'] = True
plt.rcParams['patch.antialiased'] = True

import argparse
import warnings

warnings.filterwarnings( "ignore")
DEBUG = False


_BATCH_PROGRESS = None
_BATCH_DEMO = ""


def demo_log(*args, important=False, **kwargs):
    """Keep routine single-demo logs, but only warnings during batch processing."""
    if _BATCH_PROGRESS is None:
        print(*args, **kwargs)
    elif important:
        message = kwargs.get("sep", " ").join(str(arg) for arg in args)
        tqdm.write(f"{_BATCH_DEMO}: {message}", file=_BATCH_PROGRESS.fp)


def batch_stage(stage):
    if _BATCH_PROGRESS is not None:
        _BATCH_PROGRESS.set_postfix_str(f"{_BATCH_DEMO} | {stage}")


H5_KEYS = (
    "rgb_frames", "eef_pos", "eef_quat", "arm_action", "gripper_action",
    "gripper_state", "eef_pose", "joint_pos", "last_dtau_J", "last_tau_J",
    "last_tau_J_d", "last_tau_ext_hat_filtered", "cartesian_pose_cmd",
)


def source_file_paths(demo_path, demo_number):
    """Only inputs consumed by this converter; never glob or delete directories."""
    return [os.path.join(demo_path, f"deoxys_obs_cmd_history_{demo_number}.h5")] + [
        os.path.join(demo_path, f"cam_{camera}_rgb_video.{extension}")
        for camera in range(3) for extension in ("avi", "metadata")
    ]


def snapshot_sources(paths):
    snapshot = {}
    for path in paths:
        info = os.stat(path, follow_symlinks=False)
        if not stat.S_ISREG(info.st_mode):
            raise ValueError(f"Source cleanup requires a regular file, not a symlink: {path}")
        snapshot[path] = (info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns)
    return snapshot


def cleanup_entries(demo_path, demo_number):
    """Allow only this demo's inputs, outputs, and generated preview images."""
    directory = Path(demo_path)
    if directory.is_symlink() or directory.name != f"demonstration_{demo_number}":
        raise ValueError("Cleanup requires a real demonstration_<name> directory.")
    allowed = {Path(path).name for path in source_file_paths(demo_path, demo_number)}
    allowed.update((f"demo_{demo_number}.h5", f"demo_{demo_number}.mp4", "policy_observation_timing.jsonl"))
    files, directories = [], []
    for entry in directory.iterdir():
        if not entry.is_symlink() and entry.is_file() and entry.name in allowed:
            files.append(entry)
        elif not entry.is_symlink() and entry.is_dir() and entry.name in ("joint_state_plots", "combined_frames"):
            for child in entry.iterdir():
                expected = (child.name == "joint_state_plot.png" if entry.name == "joint_state_plots"
                            else re.fullmatch(r"frame_\d+\.png", child.name))
                if child.is_symlink() or not child.is_file() or not expected:
                    raise ValueError(f"Unexpected file; refusing directory cleanup: {child}")
                files.append(child)
            directories.append(entry)
        else:
            raise ValueError(f"Unexpected file; refusing directory cleanup: {entry}")
    return files, directories


def check_cleanup_destinations(demo_path, demo_number):
    for extension in ("h5", "mp4"):
        destination = Path(demo_path).parent / f"demo_{demo_number}.{extension}"
        if os.path.lexists(destination):
            raise FileExistsError(f"Refusing to overwrite existing output: {destination}")


def finish_demo_cleanup(demo_path, demo_number, source_snapshot):
    """Publish outputs in the parent without copying/overwriting, then remove inputs.

    Hard links publish each complete file atomically without allocating another
    HDF5-sized copy. Both outputs are synced before any local files are removed.
    Publication failure rolls back new links and leaves the demo folder intact.
    """
    batch_stage("publishing outputs / cleanup")
    files, directories = cleanup_entries(demo_path, demo_number)
    sources = source_file_paths(demo_path, demo_number)
    present_sources = [path for path in sources if os.path.lexists(path)]
    if snapshot_sources(present_sources) != source_snapshot:
        raise RuntimeError("Source files changed during conversion; keeping all source files.")
    check_cleanup_destinations(demo_path, demo_number)
    directory = Path(demo_path)
    outputs = [directory / f"demo_{demo_number}.h5"]
    video = directory / f"demo_{demo_number}.mp4"
    if video.exists():
        outputs.append(video)
    published = []
    try:
        for output in outputs:
            if not output.is_file() or output.stat().st_size == 0:
                raise ValueError(f"Missing or empty output: {output}")
            with output.open("rb") as saved:
                os.fsync(saved.fileno())
            destination = directory.parent / output.name
            os.link(output, destination)  # Fails if destination exists, including a race.
            published.append(destination)
        parent_fd = os.open(directory.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(parent_fd)
        finally:
            os.close(parent_fd)
    except BaseException:
        for destination in published:
            destination.unlink()
        raise
    # Remove only the inspected files. An unexpected new entry prevents rmdir.
    for path in files:
        path.unlink()
    for path in directories:
        path.rmdir()
    directory.rmdir()
    demo_log(f"Saved outputs in {directory.parent}; removed {directory.name}.")


def validate_processed_h5(path, output_data, attrs):
    """Read every saved value back, in bounded batches, before publishing/deleting."""
    with h5py.File(path, "r") as h5f:
        if set(h5f) != set(H5_KEYS):
            raise ValueError("Processed HDF5 has unexpected or missing datasets.")
        for key in H5_KEYS:
            expected = output_data[key]
            dataset = h5f[key]
            if dataset.shape != expected.shape or dataset.dtype != expected.dtype:
                raise ValueError(f"Processed HDF5 shape/dtype mismatch: {key}")
            row_bytes = max(1, int(np.prod(expected.shape[1:])) * expected.dtype.itemsize)
            batch_size = max(1, (16 * 1024**2) // row_bytes)
            for start in range(0, len(expected), batch_size):
                if not np.array_equal(dataset[start:start + batch_size], expected[start:start + batch_size]):
                    raise ValueError(f"Processed HDF5 read-back mismatch: {key}, frame {start}")
        for key, value in attrs.items():
            np.testing.assert_equal(h5f.attrs[key], value, err_msg=f"Attribute mismatch: {key}")


def validate_processed_arrays(output_data):
    rgb = output_data["rgb_frames"]
    if rgb.ndim != 5 or rgb.shape[0] == 0 or rgb.shape[1] != 3 or rgb.shape[-1] != 3 or rgb.dtype != np.uint8:
        raise ValueError(f"Expected nonempty uint8 RGB frames (N, 3, H, W, 3), got {rgb.shape}, {rgb.dtype}")
    for key in H5_KEYS:
        values = output_data[key]
        # The current converter leaves this legacy field empty.
        if key == "cartesian_pose_cmd" and values.size == 0:
            continue
        if len(values) != len(rgb) or (key != "rgb_frames" and not np.isfinite(values).all()):
            raise ValueError(f"Invalid values or frame count in {key}")


def write_processed_h5(path, output_data, attrs, compression="none"):
    """Write, fully validate, and atomically publish a processed demonstration.

    Compression is lossless and transparent to existing h5py readers. A local
    benchmark (2026-11-21) using the first 60 frames of demo_thread3_0.h5,
    including all three 360x640 cameras, measured:

        mode       size (MiB)    savings    write (s)    read + compare (s)
        none          118.65         0%         0.07                  0.05
        lzf            85.03        28%         0.65                  0.33
        gzip level 1   64.96        45%         2.05                  0.54

    These are single-run RGB-only measurements, using the chunk/checksum
    settings below. Reads immediately followed writes and may hit the OS cache;
    write times exclude fsync, validation, source decoding, and video generation.
    They illustrate the tradeoff, not guaranteed full-demo throughput or savings.

    LZF favors speed; gzip level 1 saved more space but used more CPU here.
    Reading compressed HDF5 requires decompression, including during this
    function's validation, later visualization, and HDF5-to-LeRobot conversion.
    Reads were slower in this sample, although reduced disk/network I/O can
    offset decompression on slower storage. Decoded arrays use the same RAM.
    Once converted, LeRobot training reads its own videos/parquet, so this HDF5
    compression choice does not add decompression work to that training path.
    """
    if compression not in ("none", "lzf", "gzip"):
        raise ValueError(f"Unknown HDF5 compression: {compression}")
    validate_processed_arrays(output_data)
    rgb = output_data["rgb_frames"]
    directory = os.path.dirname(os.path.abspath(path))
    fd, temporary_path = tempfile.mkstemp(prefix=f".{os.path.basename(path)}.", suffix=".tmp", dir=directory)
    os.close(fd)
    try:
        with h5py.File(temporary_path, "w") as h5f:
            for key in H5_KEYS:
                options = {}
                if compression != "none" and output_data[key].size:
                    options = {"compression": compression, "fletcher32": True}
                    if compression == "gzip":
                        options["compression_opts"] = 1
                    if key == "rgb_frames":
                        # Compress each camera/frame independently so reading one
                        # image does not require decompressing neighboring frames.
                        options["chunks"] = (1, 1, *rgb.shape[2:])
                    else:
                        options["shuffle"] = True
                h5f.create_dataset(key, data=output_data[key], **options)
            for key, value in attrs.items():
                h5f.attrs[key] = value
        batch_stage("validating H5")
        demo_log("Validating all processed HDF5 datasets and attributes...")
        validate_processed_h5(temporary_path, output_data, attrs)
        batch_stage("syncing H5")
        with open(temporary_path, "rb") as saved:
            os.fsync(saved.fileno())
        os.replace(temporary_path, path)
        directory_fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        if os.path.exists(temporary_path):
            os.unlink(temporary_path)

# demo numer is the first argument
def main():
    global _BATCH_PROGRESS, _BATCH_DEMO
    parser = argparse.ArgumentParser()
    # add mutually exclusive args "demo_number" and "demo_folder"
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--demo_number", type=str, help="The number of the demonstration to process and visualize")
    group.add_argument("--demo_folder", type=str, help="Process and visualize all demos in folder.")
    parser.add_argument("--no_video", action="store_true", help="Process and visualize all demos in folder without creating video.")
    parser.add_argument("--video-only", "--video_only", action="store_true", help="Only generate the video from an existing processed h5.")
    parser.add_argument("--delete-source-files", "--delete_source_files", action="store_true",
                        help="Validate HDF5, save it and any preview MP4 in the parent folder, then remove the demonstration folder and sources. Use only on stopped recordings. Refuses output collisions or unexpected files.")
    parser.add_argument("--h5-compression", "--h5_compression", choices=("none", "lzf", "gzip"), default="gzip",
                        help="Lossless HDF5 compression: none, fast lzf, or gzip level 1 (default). No reader changes needed.")
    parser.add_argument("--camera-workers", "--camera_workers", type=int, choices=(1, 2, 3), default=3,
                        help="RGB cameras to decode concurrently (default: 3). Use 1 for sequential loading and lower peak RAM.")
    args = parser.parse_args()
    if args.video_only and args.delete_source_files:
        parser.error("--delete-source-files cannot be used with --video-only")

    if args.demo_number:
        for demo_number in args.demo_number.split(","):
            make_combined_video(None, demo_number.strip(), make_video=not args.no_video, video_only=args.video_only,
                                delete_source_files=args.delete_source_files, h5_compression=args.h5_compression,
                                camera_workers=args.camera_workers)

    elif args.demo_folder:
        data_root = f"{os.path.expanduser('~')}/openteach/extracted_data/{args.demo_folder}"
        if not os.path.exists(data_root):
            raise FileNotFoundError(f"Folder {data_root} does not exist. Please check the folder name and try again.")
        pending = []
        skipped = 0
        for file in sorted(os.listdir(data_root)):
            if not file.startswith("demonstration_") or not os.path.isdir(os.path.join(data_root, file)):
                continue
            demo_number = file[14:]
            if os.path.exists(os.path.join(data_root, file, f"demo_{demo_number}.h5")) and not args.video_only and not args.delete_source_files:
                skipped += 1
                continue
            pending.append(demo_number)
        description = f"Demos ({skipped} already processed)" if skipped else "Demos"
        with tqdm(total=len(pending), desc=description, unit="demo", dynamic_ncols=True) as progress:
            _BATCH_PROGRESS = progress
            try:
                for demo_number in pending:
                    _BATCH_DEMO = demo_number
                    batch_stage("checking inputs")
                    make_combined_video(args.demo_folder, demo_number, make_video=not args.no_video,
                                        video_only=args.video_only, delete_source_files=args.delete_source_files,
                                        h5_compression=args.h5_compression, camera_workers=args.camera_workers)
                    progress.update(1)
                progress.set_postfix_str("done" if pending else "nothing to process")
            finally:
                _BATCH_PROGRESS = None
                _BATCH_DEMO = ""

    else:
        raise ValueError("Either --demo_number or --demo_folder must be provided")


def make_combined_video(folder, demo_number, make_video=True, video_only=False,
                        delete_source_files=False, h5_compression="gzip", camera_workers=3):
    if video_only and delete_source_files:
        raise ValueError("Source cleanup requires conversion, not --video-only.")
    root_folder = f"{os.path.expanduser('~')}/openteach/extracted_data"
    if folder is None and demo_number.endswith(".h5"):
        demo_path = os.path.dirname(demo_number) or "."
        demo_number = os.path.basename(demo_number)[:-3]
        demo_number = demo_number[5:] if demo_number.startswith("demo_") else demo_number
    elif folder is None and os.path.isabs(demo_number):
        demo_path = demo_number
        demo_number = os.path.basename(demo_path)[14:] if os.path.basename(demo_path).startswith("demonstration_") else os.path.basename(demo_path)
    elif folder is None:
        demo_path = os.path.join(root_folder, f"demonstration_{demo_number}")
    else:
        demo_path = os.path.join(root_folder, f"{folder}/demonstration_{demo_number}")
    demo_path = os.path.abspath(demo_path)
    if video_only:
        make_video_from_h5(demo_path, demo_number)
        return
    sources = source_file_paths(demo_path, demo_number)
    if delete_source_files:
        if not os.path.exists(demo_path) and os.path.isfile(os.path.join(os.path.dirname(demo_path), f"demo_{demo_number}.h5")):
            demo_log(f"Demo {demo_number}: already saved in parent folder; skipping.")
            return
        cleanup_entries(demo_path, demo_number)
        check_cleanup_destinations(demo_path, demo_number)
    if delete_source_files and not any(os.path.lexists(path) for path in sources):
        # Support folders already cleaned by earlier versions. With no raw inputs
        # left, validate the existing file's structure and read all its values.
        path = os.path.join(demo_path, f"demo_{demo_number}.h5")
        with h5py.File(path, "r") as h5f:
            if set(h5f) != set(H5_KEYS):
                raise ValueError(f"Unexpected or missing datasets in {path}")
            output_data = {key: h5f[key][:] for key in H5_KEYS}
        validate_processed_arrays(output_data)
        if make_video:
            make_video_from_data(demo_path, demo_number, output_data)
        finish_demo_cleanup(demo_path, demo_number, {})
        return
    source_snapshot = snapshot_sources(sources) if delete_source_files else None
    cmds_path = os.path.join(demo_path, f"deoxys_obs_cmd_history_{demo_number}.h5")
    demo_log(demo_path)
    # freq = 15.0

    batch_stage("loading history")
    demo_log('loading observations and commands ...')
    try:
        current_commit = subprocess.check_output(
            ["git", "rev-parse", "HEAD"],
            cwd=os.path.dirname(os.path.abspath(__file__)),
            text=True,
        ).strip()
    except (subprocess.CalledProcessError, FileNotFoundError):
        current_commit = "unknown"
    with h5py.File(cmds_path, "r") as f:
        cmd_data = {}
        for key in f.keys():
            cmd_data[key] = np.array(f[key])
        cmd_attrs = {}
        for attr in f.attrs.keys():
            cmd_attrs[attr] = f.attrs[attr]
    cmd_attrs["openteach current commit"] = current_commit

    batch_stage("loading RGB")
    rgb_frames, rgb_timestamps = load_rgb_cameras(demo_path, camera_workers)
    batch_stage("aligning frames")

    output_data = {
        "cartesian_pose_cmd": [],
        "arm_action": [],
        "gripper_action": [],
        "gripper_state": [],
        "eef_quat": [],
        "eef_pos": [],
        "eef_pose": [],
        "joint_pos": [],
        "last_dtau_J": [],
        "last_tau_J": [],
        "last_tau_J_d": [],
        "last_tau_ext_hat_filtered": [],
        "rgb_frames": [],
        "timestamp": [],
    }
    all_cams_started_time = np.max([x[0] for x in rgb_timestamps])
    cam_stopped = np.min([x[-1] for x in rgb_timestamps])
    x = rgb_timestamps[0]
    dt = np.diff(x)
    demo_log(
        f"cam_0 rgb dt stats (s): "
        f"count={dt.size}, min={dt.min():.6f}, median={np.median(dt):.6f}, "
        f"mean={dt.mean():.6f}, max={dt.max():.6f}"
    )
#    breakpoint()
    for i in tqdm(range(len(cmd_data['index'])), desc="Processing data...", disable=_BATCH_PROGRESS is not None):
        # once the robot is stopped (by releasing deadman switch), the robot state stops updating but the commands continue
        # detect this and skip these frames
        # print()
        # print(f"Processing frame {i}/{len(cmd_data['index'])} with timestamp {cmd_data['timestamp'][i]:.3f}...")
        if i != 0 and (cmd_data['joint_pos'][i] == cmd_data['joint_pos'][i - 1]).all():
            # print("Robot state has stopped updating. Skipping frame...")
            continue

        if cmd_data['timestamp'][i] < all_cams_started_time or cmd_data['timestamp'][i] > cam_stopped:  # throws away the last frame but thats fine
            # print(f"Frame timestamp {cmd_data['timestamp'][i]:.3f} is outside of camera recording range of {all_cams_started_time:.3f} to {cam_stopped:.3f}. Skipping frame...")
            continue

        if np.isnan(cmd_data['gripper_state'][i]):
            demo_log(f"Frame {i} has NaN gripper state. Skipping frame...", important=True)
            continue

        for key in ("arm_action", "gripper_action", "gripper_state", "eef_quat", "eef_pos", "eef_pose", "joint_pos", "last_dtau_J", "last_tau_J", "last_tau_J_d", "last_tau_ext_hat_filtered", "timestamp"):
            value = cmd_data[key][i]
            try:
                has_nan = np.isnan(value).any()
            except (TypeError, ValueError) as e:
                raise ValueError(f"Frame {i} has None or non-numeric value in {key}.") from e
            if has_nan:
                raise ValueError(f"Frame {i} has NaN value in {key}.")
            output_data[key].append(value)

        # Pick the latest RGB frame available by the command time (capture time in older recordings).
        curr_rgb_frames = []
        for j in range(3):
            # pick the smallest value that is not negative
            temp = cmd_data['timestamp'][i] - rgb_timestamps[j]
            temp[temp < 0] = np.inf
            idx = np.argmin(temp)
            curr_rgb_frames.append(rgb_frames[j][idx])
        output_data["rgb_frames"].append(curr_rgb_frames)

    # # Debug: save timestamp alignment plot and exit early.
    # timestamp_plot_path = os.path.join(demo_path, f"timestamp_debug_{demo_number}.png")
    # fig, ax = plt.subplots(figsize=(14, 7))
    # cmd_ts = np.asarray(cmd_data["timestamp"])
    # ax.plot(cmd_ts[:10], label="cmd_data.timestamp", linewidth=2.0, color="black")
    # for j in range(3):
    #     rgb_ts = rgb_timestamps[j][:10]
    #     ax.plot(rgb_ts, label=f"cam_{j}_rgb_timestamps", linewidth=1.2, alpha=0.9, linestyle="--")
    #     ax.scatter(len(rgb_ts) - 1, rgb_ts[-1], s=24, marker="o")
    # ax.set_title(f"Timestamp Debug Plot - demo_{demo_number}")
    # ax.set_xlabel("Frame Index")
    # ax.set_ylabel("Timestamp")
    # ax.grid(True, alpha=0.3)
    # ax.legend(loc="best", fontsize=8)
    # fig.tight_layout()
    # fig.savefig(timestamp_plot_path, dpi=200)
    # plt.close(fig)
    # print(f"Saved timestamp debug plot to {timestamp_plot_path}")
    # print("Exiting early after timestamp debug plot.")
    # return

    for k, v in output_data.items():
        output_data[k] = np.array(v)
    path = f"{demo_path}/demo_{demo_number}.h5"
    demo_log(f"Saving processed data to {path}...")
    batch_stage(f"writing H5 ({h5_compression})")
    write_processed_h5(path, output_data, cmd_attrs, compression=h5_compression)
    # make video
    if make_video:
        make_video_from_data(demo_path, demo_number, output_data)
    else:
        demo_log("No video flag passed. Skipping video creation.")
    if source_snapshot is not None:
        finish_demo_cleanup(demo_path, demo_number, source_snapshot)


def make_video_from_h5(demo_path, demo_number):
    batch_stage("loading H5")
    path = f"{demo_path}/demo_{demo_number}.h5"
    if not os.path.exists(path):
        raise FileNotFoundError(f"Missing processed h5: {path}")
    demo_log(f"Loading processed data from {path}...")
    with h5py.File(path, "r") as h5f:
        # Load only datasets consumed by the visualization.
        keys = ("rgb_frames", "joint_pos", "last_tau_ext_hat_filtered", "gripper_state", "gripper_action")
        output_data = {key: np.array(h5f[key]) for key in keys}
    make_video_from_data(demo_path, demo_number, output_data)


def make_video_from_data(demo_path, demo_number, output_data):
    batch_stage("rendering preview")
    joint_plots_dir = f"{demo_path}/joint_state_plots"
    if not os.path.exists(joint_plots_dir):
        os.makedirs(joint_plots_dir)
    else:
        subprocess.run(f"rm -r {joint_plots_dir}", shell=True)
        os.makedirs(joint_plots_dir)

    num_frames = len(output_data["rgb_frames"])
    demo_log(f"Total number of final frames in demo: {num_frames}")

    demo_log("\nGenerating joint state plot...\n")
    joint_state_plot, joint_line_bounds = make_joint_state_plot(
        output_data["joint_pos"],
        output_data["last_tau_ext_hat_filtered"],
        output_data["gripper_state"],
        output_data["gripper_action"],
        f"{joint_plots_dir}/joint_state_plot.png",
    )

    # clear and recreate frames dir
    frames_dir = f"{demo_path}/combined_frames"
    if not os.path.exists(frames_dir):
        os.makedirs(frames_dir)
    else:
        run_cmd(f"rm -r {frames_dir}")
        os.makedirs(frames_dir)

    with ThreadPoolExecutor() as executor:
        futures = []
        progress_bar = tqdm(total=num_frames, desc="Saving combined frames...", disable=_BATCH_PROGRESS is not None)
        for i in range(num_frames):

            futures.append(executor.submit(
                make_combined_frame,
                [output_data["rgb_frames"][i, 0], output_data["rgb_frames"][i, 1], output_data["rgb_frames"][i, 2]],
                None,
                joint_state_plot,
                joint_line_bounds,
                i,
                frames_dir,
                ))

        for future in as_completed(futures):
            future.result()
            progress_bar.update(1)

    # compile video
    if compile_video(f"demo_{demo_number}", frames_dir, demo_path).returncode != 0:
        raise RuntimeError(f"Preview encoding failed for demo_{demo_number}; keeping source files.")
    shutil.rmtree(frames_dir)


def make_combined_frame(rgb_frames, cartesian_frames, joint_state_plot, joint_line_bounds, i, frames_dir):
    if isinstance(joint_state_plot, str):
        joint_state_plot = cv2.imread(joint_state_plot)[:, :, ::-1]
    joint_state_plot = joint_state_plot.copy()
    for x0, y0, x1, y1, xmin, xmax in joint_line_bounds:
        if xmax == xmin:
            x = round((x0 + x1) / 2)
        else:
            x = round(x0 + (i - xmin) * (x1 - x0) / (xmax - xmin))
        x = int(np.clip(x, x0, x1 - 1))
        cv2.line(joint_state_plot, (x, y0), (x, y1 - 1), (255, 0, 0), 2, cv2.LINE_AA)

    # get shape of rgb frames
    h, w, _ = rgb_frames[0].shape
    # create a new frame
    plot_start = h
    frame = np.zeros((plot_start + 480, w * 3, 3), dtype=np.uint8)

    # add rgb frames
    for j, x in enumerate(rgb_frames):
        frame[0:h, j*w:(j+1)*w] = x[:, :, ::-1]

    # add cartesian frames
    # frame[h*2:, :w] = (cartesian_frames[:, :, :3]).astype(np.uint8)


    joint_state_plot = np.pad(
    joint_state_plot,
    ((0, max(0, frame[plot_start:, w:].shape[0] - joint_state_plot.shape[0])),
     (0, max(0, frame[plot_start:, w:].shape[1] - joint_state_plot.shape[1])),
     (0, 0)),
    mode='constant')
    # add joint state_frame
    frame[plot_start:, w:] = (joint_state_plot[..., :3]).astype(np.uint8)

    # save_combined frames
    save_image(f"{frames_dir}/frame_{i:03d}.png", frame)


def make_joint_state_plot(angles, tau_ext_hat_filtered, gripper_pos, gripper_cmd, path):
    # make 2 x 4 subplots for 7 joints. Figure size should have a height of 480 and width of 1280. Return fig as an np array.

    fig, axs = plt.subplots(2, 4, figsize=(1280/100, 480/100))
    legend_lines = []
    line_axes = []
    canvas = FigureCanvas(fig)
    for i in range(8):
        ax = axs[i // 4, i % 4]
        if i ==7:
            ax.plot(gripper_pos, antialiased=True)
            ax.plot(gripper_cmd, antialiased=True)
            ax.set_title("Gripper")
        else:
            pos_line, = ax.plot(angles[:, i], antialiased=True)
            ax2 = ax.twinx()
            tau_line, = ax2.plot(tau_ext_hat_filtered[:, i], color="tab:orange", antialiased=True)
            ax2.set_ylabel("tau")
            if i == 0:
                legend_lines = [pos_line, tau_line]
            # ax.plot(q_d[:, i], antialiased=True)
            ax.set_title(f"Joint {i+1}")
        ax.grid()
        line_axes.append(ax)
    plt.tight_layout()
    # Convert the plot to a NumPy array
    # make a super legend for the whole figure: ["actual", "commanded"]
    # fig.legend(["pos", "cmd pos"], loc='upper right')
    fig.legend(legend_lines, ["pos", "tau"], loc='upper right')
    canvas.draw()
    image = np.asarray(canvas.buffer_rgba())[:, :, :3].copy()
    h = image.shape[0]
    line_bounds = []
    for ax in line_axes:
        bbox = ax.bbox
        xmin, xmax = ax.get_xlim()
        line_bounds.append((
            int(round(bbox.x0)),
            int(round(h - bbox.y1)),
            int(round(bbox.x1)),
            int(round(h - bbox.y0)),
            float(xmin),
            float(xmax),
        ))
    save_image(path, image)

    plt.close(fig)
    return image, line_bounds


def load_rgb_camera(demo_path, camera):
    """Decode and validate one camera using its own VideoCapture instance."""
    demo_log(f"Loading rgb images from cam_{camera}...")
    video_path = os.path.join(demo_path, f"cam_{camera}_rgb_video.avi")
    if not os.path.exists(video_path):
        raise FileNotFoundError(f"Missing camera video: {video_path}")
    frames = load_video_to_numpy_array(video_path)
    with open(os.path.join(demo_path, f"cam_{camera}_rgb_video.metadata"), "rb") as f:
        metadata = pkl.load(f)
    if DEBUG:
        for key, value in metadata.items():
            if key != "timestamps":
                demo_log(key.ljust(25), value)
    # Milliseconds: recorder receive/decode time, or camera time in old recordings.
    timestamps = np.array(metadata["timestamps"]) / 1000
    # Ctrl+C can land after the final video write but before its timestamp append.
    if timestamps.ndim == 1 and len(frames) == len(timestamps) + 1:
        frames = frames[:-1]
    if (timestamps.ndim != 1 or len(timestamps) < 2
            or len(timestamps) != len(frames)
            or not np.isfinite(timestamps).all() or np.any(np.diff(timestamps) < 0)):
        raise ValueError(f"cam_{camera}: invalid timestamps or decoded frame count does not match metadata.")
    return frames, timestamps


def load_rgb_cameras(demo_path, camera_workers=3):
    """Load cameras concurrently, preserving camera 0/1/2 order and validation.

    Threads share the decoded arrays without process-transfer copies. Each
    decoder retains OpenCV's default internal threading. Concurrent decoding can
    increase peak RAM while frame lists are converted to arrays; use one worker
    for the original sequential behavior on memory-constrained machines.
    """
    if camera_workers not in (1, 2, 3):
        raise ValueError("camera_workers must be 1, 2, or 3")
    if camera_workers == 1:
        cameras = [load_rgb_camera(demo_path, camera) for camera in range(3)]
    else:
        with ThreadPoolExecutor(max_workers=camera_workers) as executor:
            # map returns results in input order, regardless of completion order.
            cameras = list(executor.map(lambda camera: load_rgb_camera(demo_path, camera), range(3)))
    frames, timestamps = zip(*cameras, strict=True)
    return list(frames), list(timestamps)


def load_video_to_numpy_array(video_path):
    cap = cv2.VideoCapture(video_path)
    frames = []
    try:
        if not cap.isOpened():
            raise OSError(f"Could not open camera video: {video_path}")
        while cap.isOpened():
            ret, frame = cap.read()
            if not ret:
                break
            frames.append(frame)
    finally:
        cap.release()
    return np.array(frames)


def make_cartesian_frame(pos, quats):
    cartesian_frames = []
    fig = plt.figure()
    canvas = FigureCanvas(fig)
    ax = fig.add_subplot(111, projection='3d')
    ax.set_xlim(-0.75, 0.75)
    ax.set_ylim(-0.75, 0.75)
    ax.set_zlim(-0.75, 0.75)
    ax.set_aspect('equal')
    # tight layout
    plt.tight_layout()
    # add title
    # label axes
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    plt.title("cartesian Pose")
    # calculate end point of cartesian. Multiple x unit vector by quaternion
    # for base_vec in [np.array([0.0, 0.0, 0.1]),np.array([0.0, 0.1, 0.0]),np.array([0.1, 0.0, 0.0])]:
    # zdiff = end[2] - pos[2]  # I want the largest negative z -diff
    # print(zdiff)

    # permute axes
    # pos = pos[[2, 0, 1]]
    # end = end[[2, 0, 1]]
    # pos = pos[[0, 1, 2]]
    # end = end[[0, 1, 2]]
    # pos = pos[[1, 2, 0]]
    # end = end[[1, 2, 0]]
    # pos *= -1
    # end *= -1

    # arrow = end - pos
    items = None
    for i in range(pos.shape[0]):
        base_vec = np.array([0.0, 0.0, -0.23])
        end = qv_mult(quats[i], base_vec)
        # rotate 90 deg about z-axis
        end = np.array([-end[1], end[0], end[2]])

        if items is not None:
            for item in items:
                item.remove()
        items = []
        items.append(ax.quiver(pos[i, 0], pos[i, 1], pos[i, 2], end[0], end[1], end[2], color='r'))
        alpha = 0.3
        for vec, color in zip([pos[i], pos[i] + end], ['g', 'r'], strict=True):
            # plot the z-plane transparently
            items.append(
                ax.plot_surface(
                np.array([[-0.75, -0.75], [0.75, 0.75]]),
                np.array([[-0.75, 0.75], [-0.75, 0.75]]),
                np.array([[vec[2], vec[2]], [vec[2], vec[2]]]),
                color=color,
                alpha=alpha,
                )
            )
            # plot the x-plane transparently
            items.append(
            ax.plot_surface(
                np.array([[vec[0], vec[0]], [vec[0], vec[0]]]),
                np.array([[-0.75, 0.75], [-0.75, 0.75]]),
                np.array([[-0.75, -0.75], [0.75, 0.75]]),
                color=color,
                alpha=alpha,
                )
            )
        canvas.draw()
        image = np.asarray(canvas.buffer_rgba())[:, :, :3].copy()
        cartesian_frames.append(image)
    plt.close(fig)

    return cartesian_frames


def q_mult(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
    x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
    y = w1 * y2 + y1 * w2 + z1 * x2 - x1 * z2
    z = w1 * z2 + z1 * w2 + x1 * y2 - y1 * x2
    return w, x, y, z


def qv_mult(q1, v1):
    # q2 = (0.0,) + v1
    q2 = np.zeros(4)
    q2[1:] = v1
    return q_mult(q_mult(q1, q2), q_conjugate(q1))[1:]


def q_conjugate(q):
    w, x, y, z = q
    return (w, -x, -y, -z)


def save_image(path, image):
    if image.ndim == 2:
        output = image
    elif image.ndim == 3 and image.shape[2] == 3:
        output = cv2.cvtColor(image[..., :3], cv2.COLOR_RGB2BGR)
    else:
        raise ValueError(f"Expected a grayscale or RGB image for {path}, got shape {image.shape}")

    if not cv2.imwrite(path, output):
        raise IOError(f"Failed to write image to {path}")


def run_cmd(command, env=None):
    demo_log('------------------------------------------')
    demo_log("Running command:", command)

    full_env = os.environ.copy()
    if env is not None:
        full_env.update(env)

    completed_process = subprocess.run(
        command,
        shell=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=full_env,
    )

    demo_log("Standard Output:")
    demo_log(completed_process.stdout)

    if completed_process.returncode != 0:
        demo_log("Standard Error:", important=True)
        demo_log(completed_process.stderr, important=True)

    demo_log("Return Code:", completed_process.returncode)
    demo_log('------------------------------------------')
    demo_log()
    return completed_process


def compile_video(vid_name, frames_dir, results_dir):
    batch_stage("encoding preview")
    command = f"yes | ffmpeg -framerate 40 -i {frames_dir}/frame_%03d.png -c:v libx264 -crf 18 -preset slow -pix_fmt yuv420p {results_dir}/{vid_name}.mp4"
    return run_cmd(command)


if __name__ == "__main__":
    main()
