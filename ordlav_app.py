# -*- coding: utf-8 -*-
"""
Single entry point for the packaged ORDLAV application.

A frozen executable cannot start the two halves by re-running .py files, so
this module can host both in one process: the frame processor runs on its own
daemon threads while the Qt visualizer owns the main thread, exactly as they
do when started separately. They still talk over localhost:5001, so nothing
about the protocol or either half changes.

    ORDLAV.exe                                   Orion bridge + visualizer (default)
    ORDLAV.exe --firmware legacy                 old firmware: frame processor + visualizer
    ORDLAV.exe --firmware legacy --source replay:bench_log.csv     replay a logged run
    ORDLAV.exe --play SESSION.jsonl              replay a RECORDed session (with its camera)
    ORDLAV.exe --review SESSION.jsonl [--video]  camera frames + radar overlay -> SESSION_review\\
    ORDLAV.exe --mode processor                  headless capture only
    ORDLAV.exe --mode visualizer                 attach to a processor elsewhere
"""

import argparse
import os
import sys
import tempfile
import threading
import time
import traceback

import can_source


def build_parser():
    parser = argparse.ArgumentParser(
        prog="ORDLAV",
        description="Orion radar data logger, analyzer and visualizer.")
    parser.add_argument("--firmware", choices=("orion", "legacy"), default="orion",
                        help="Radar firmware on the bus: orion (0x700-0x77F, default) "
                             "or legacy (the original MRR firmware)")
    parser.add_argument("--mode", choices=("combined", "processor", "visualizer"),
                        default="combined",
                        help="Which halves to run (default: combined)")

    source = parser.add_argument_group("CAN source")
    source.add_argument("--source", default=None,
                        help="kvaser | virtual | replay:<log.csv> | any "
                             "python-can interface (default: kvaser on "
                             "Windows/Linux, virtual elsewhere)")
    source.add_argument("--channel", default="0", help="CAN channel (default: 0)")
    source.add_argument("--bitrate", type=int, default=500000,
                        help="CAN bitrate (default: 500000)")
    source.add_argument("--speed", type=float, default=1.0,
                        help="Replay speed multiplier; 0 = as fast as possible")
    source.add_argument("--loop", action="store_true",
                        help="Restart a replayed log when it ends")
    source.add_argument("--no-raw-log", action="store_true",
                        help="Skip the raw CAN CSV (useful when replaying one)")
    source.add_argument("--wait-for-visualizer", type=float, default=0.0,
                        metavar="SECONDS",
                        help="Hold the source until the visualizer connects, "
                             "up to SECONDS (useful when replaying a log)")

    view = parser.add_argument_group("View")
    view.add_argument("--play", metavar="SESSION.jsonl", default=None,
                      help="Replay a session recorded with RECORD (no radar needed)")
    view.add_argument("--review", metavar="SESSION.jsonl", default=None,
                      help="Draw the radar on the recorded camera frames and write "
                           "SESSION_review/ (overlay JPEGs, objects.csv), then exit")
    view.add_argument("--video", action="store_true", help="with --review: also write review.mp4")
    view.add_argument("--truth", default="", help='with --review: tape references, e.g. "wall:3.7"')
    view.add_argument("--record-dir", default=None,
                      help="Where RECORD saves sessions and camera frames "
                           "(default: Documents\\ORDLAV\\recordings)")
    view.add_argument("--theme", choices=("dark", "light"), default=None,
                      help="Start in this appearance (default: last used)")
    return parser


def run_processor(args, block=True):
    """Start the capture side. Returns the processor, or None if it failed."""
    from can_frame_processor import CANFrameProcessor

    processor = CANFrameProcessor(
        channel=args.channel,
        bitrate=args.bitrate,
        source=args.source,
        replay_speed=args.speed,
        replay_loop=args.loop,
        raw_log=not args.no_raw_log,
        wait_for_visualizer=args.wait_for_visualizer,
    )

    if not processor.start_processing():
        print("Failed to start CAN processing")
        return None

    if block:
        try:
            while not processor.source_exhausted.wait(timeout=1.0):
                pass
            print("End of replayed log reached")
        except KeyboardInterrupt:
            print("\nShutting down...")
        finally:
            processor.stop_processing()
    return processor


# ── Logging for the windowed exe ─────────────────────────────────────────
# A windowed PyInstaller build has no console: print() goes nowhere and an
# exception just ends the process. Everything is written to ORDLAV.log beside
# the exe (or in %TEMP% if that folder is read-only) and fatal errors are
# shown in a message box.

def log_path():
    folder = os.path.dirname(sys.executable if getattr(sys, "frozen", False)
                             else os.path.abspath(__file__))
    path = os.path.join(folder, "ORDLAV.log")
    try:
        with open(path, "a", encoding="utf-8"):
            pass
        return path
    except OSError:
        return os.path.join(tempfile.gettempdir(), "ORDLAV.log")


LOG_PATH = None
_log_lock = threading.Lock()


def log(text):
    line = time.strftime("%Y-%m-%d %H:%M:%S ") + str(text)
    if sys.stdout is not None:
        try:
            print(line, flush=True)
        except Exception:
            pass
    if LOG_PATH:
        with _log_lock:
            try:
                with open(LOG_PATH, "a", encoding="utf-8") as f:
                    f.write(line + "\n")
            except OSError:
                pass


def show_error(title, text):
    """Message box in the windowed exe (no console), else just the log: a
    modal box would hang a console or CI run with nobody to click it."""
    log("%s: %s" % (title, text))
    if sys.stdout is not None:
        return
    try:
        from PyQt5.QtWidgets import QApplication, QMessageBox
        app = QApplication.instance() or QApplication(sys.argv[:1])  # noqa: F841
        QMessageBox.critical(None, title, text + "\n\nLog: %s" % LOG_PATH)
    except Exception:
        pass


def install_excepthook():
    def hook(kind, value, tb):
        show_error("ORDLAV stopped", "".join(traceback.format_exception(kind, value, tb)))
    sys.excepthook = hook
    threading.excepthook = lambda a: log("thread %s failed:\n%s" % (
        a.thread.name if a.thread else "?",
        "".join(traceback.format_exception(a.exc_type, a.exc_value, a.exc_traceback))))


# ── Orion bridge ──────────────────────────────────────────────────────────

class BridgeStatus:
    """Last thing the bridge reported, for the window title."""
    def __init__(self):
        self.text = "starting"
        self._last = 0

    def __call__(self, text):
        log("bridge: " + text)
        if "open failed" in text:
            self.text = "Kvaser not found - retrying (check adapter and driver)"
        elif "orion_bridge:" in text:
            self.text = "Kvaser ch %s connected" % text.split("ch ")[1].split(" ")[0]
            self._last = 0
        elif text.startswith("frames ") and not self.text.startswith("Kvaser not found"):
            n = int(text.split()[1].rstrip(","))
            new, self._last = n - self._last, n
            self.text = ("receiving Orion frames (%.1f/s)" % (new / 5.0) if new > 0
                         else "Kvaser connected - no radar frames (radar powered?)")


def start_orion_bridge(args, stop):
    """Start the bridge thread. Returns its status, or raises OSError when
    port 5001 is taken (another ORDLAV or orion_bridge is running)."""
    tools = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    import orion_bridge
    status = BridgeStatus()
    ready = threading.Event()
    failure = []

    def body():
        try:
            orion_bridge.run(int(args.channel), args.bitrate, False, stop=stop,
                             log=lambda t: (status(t), ready.set()))
        except OSError as ex:
            failure.append(ex)
        finally:
            ready.set()
    threading.Thread(target=body, name="orion_bridge", daemon=True).start()
    ready.wait(3.0)
    if failure:
        raise failure[0]
    return status


def run_visualizer(args, processor=None, status=None, warning=None):
    """Run the Qt application on the main thread; returns its exit code."""
    from PyQt5.QtCore import QTimer
    from PyQt5.QtWidgets import QApplication, QMessageBox
    import orion_radar_visualizer as viz

    app = QApplication.instance() or QApplication(sys.argv[:1])
    app.setStyle('Fusion')

    record_dir = args.record_dir or os.path.join(os.path.expanduser("~"), "Documents",
                                                 "ORDLAV", "recordings")
    window = viz.RadarVisualizerMainWindow(theme=args.theme, play=args.play,
                                           record_dir=record_dir)
    log("visualizer: recordings go to %s%s" % (record_dir, ", replaying %s" % args.play
                                                if args.play else ""))
    base_title = window.windowTitle()
    window.show()
    app.radar_interface = viz.RadarDataInterface(window)

    if status is not None:
        def show_status():
            window.setWindowTitle("%s  -  %s" % (base_title, status.text))
        timer = QTimer(window)
        timer.timeout.connect(show_status)
        timer.start(1000)
        show_status()
    # Every 10 s: what the scene shows and what frame stitching did, so the
    # log proves stitching runs in this build.
    def log_scene():
        scene, st = window.scene, window.scene.stitcher
        cam = window.camera_worker
        log("scene: frames %d, objects %d, stitching %s (re-links %d, merged %d), camera %s" % (
            window._frames_seen, len(scene.objects),
            "on" if scene.config.stitch_enabled else "OFF", st.rebirths, st.merged,
            ("replay, %d frames" % len(window.camera_replay)) if window.camera_replay
            else "off" if cam is None else "%d%s%s" % (
                cam.index, " REC %d" % cam.frames_recorded if cam.recording else "",
                " (%s)" % cam.error if cam.error else "")))
    scene_timer = QTimer(window)
    scene_timer.timeout.connect(log_scene)
    scene_timer.start(10000)
    QTimer.singleShot(3000, log_scene)

    if warning:
        QTimer.singleShot(300, lambda: QMessageBox.warning(
            window, "ORDLAV", warning + "\n\nLog: %s" % LOG_PATH))

    try:
        return app.exec_()
    finally:
        if processor is not None:
            processor.stop_processing()


def main(argv=None):
    global LOG_PATH
    LOG_PATH = log_path()
    install_excepthook()
    args = build_parser().parse_args(argv)
    log("ORDLAV start: firmware=%s mode=%s source=%s channel=%s" % (
        args.firmware, args.mode, args.source, args.channel))

    if args.review:
        tools = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools")
        if tools not in sys.path:
            sys.path.insert(0, tools)
        import session_review
        lines = []
        def note(text):
            lines.append(text)
            log(text)
        try:
            out, _ = session_review.review(args.review, truth=args.truth, video=args.video, log=note)
        except Exception as ex:
            show_error("ORDLAV review", "Could not review %s:\n%s" % (args.review, ex))
            return 1
        if sys.stdout is None:            # double-clicked / windowed: show the result
            try:
                from PyQt5.QtWidgets import QApplication, QMessageBox
                app = QApplication.instance() or QApplication(sys.argv[:1])  # noqa: F841
                QMessageBox.information(None, "ORDLAV review", "\n".join(lines[:30]))
            except Exception:
                pass
        return 0

    if args.mode == "visualizer" or args.play:
        return run_visualizer(args)

    if args.firmware == "orion" and args.source and not args.source.startswith("kvaser"):
        # Replay logs and other sources are read by the legacy processor
        log("--source %s: using the legacy frame processor" % args.source)
        args.firmware = "legacy"

    if args.firmware == "orion":
        stop = threading.Event()
        try:
            status = start_orion_bridge(args, stop)
        except OSError as ex:
            if args.mode == "processor":
                log("port 5001 busy: %s" % ex)
                return 1
            # Another bridge already serves the port: just show its data.
            return run_visualizer(args, warning=(
                "Port 5001 is already in use (another ORDLAV or orion_bridge is running).\n"
                "Showing the data it serves."))
        if args.mode == "processor":
            try:
                while True:
                    time.sleep(1)
            except KeyboardInterrupt:
                stop.set()
            return 0
        try:
            return run_visualizer(args, status=status)
        finally:
            stop.set()

    if args.mode == "processor":
        return 0 if run_processor(args, block=True) is not None else 1

    # Legacy combined: capture in the background, GUI on the main thread.
    processor = run_processor(args, block=False)
    if processor is None:
        # Still open the window: a silent exit looks like the exe is broken.
        return run_visualizer(args, warning=(
            "Could not start CAN capture (source %s, channel %s).\n"
            "Check the Kvaser adapter is plugged in and its driver is installed."
            % (args.source or "kvaser", args.channel)))
    # Give the socket server a moment to bind before the GUI dials in.
    time.sleep(0.2)
    return run_visualizer(args, processor=processor)


if __name__ == "__main__":
    sys.exit(main())
