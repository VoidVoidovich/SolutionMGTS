"""Launch RViz and the Humble bag player in the same interactive terminal."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import termios
import time

import yaml


def has_recorded_clock(bag):
    with (bag / "metadata.yaml").open(encoding="utf-8") as stream:
        info = yaml.safe_load(stream)["rosbag2_bagfile_information"]
    for entry in info["topics_with_message_count"]:
        if entry["topic_metadata"]["name"] == "/clock" and entry["message_count"] > 0:
            return True
    return False


def stop(process):
    if process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def main():
    parser = argparse.ArgumentParser(description="Показ записи Go2 в RViz2.")
    parser.add_argument("bag", type=Path, help="каталог с metadata.yaml и файлами данных")
    parser.add_argument("rate", type=float, nargs="?", default=1.0, help="скорость, по умолчанию 1.0")
    parser.add_argument("--loop", "-l", action="store_true", help="повторять запись")
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error("Скорость должна быть положительным конечным числом.")
    if not os.environ.get("DISPLAY"):
        parser.error("Переменная DISPLAY пуста. Откройте VS Code из графической сессии Ubuntu.")
    if not sys.stdin.isatty():
        parser.error("Запустите команду в интерактивном терминале. Для старта потребуется пробел.")
    try:
        clock_args = [] if has_recorded_clock(args.bag) else ["--clock", "100"]
    except (OSError, KeyError, ValueError, TypeError, yaml.YAMLError) as exc:
        parser.error(f"Не удалось прочитать metadata.yaml в {args.bag}: {exc}")

    config = Path(__file__).with_name("go2.rviz")
    play = ["ros2", "bag", "play", str(args.bag), "--rate", str(args.rate), "--start-paused", *clock_args]
    if args.loop:
        play.append("--loop")

    terminal = termios.tcgetattr(sys.stdin.fileno())
    processes = []
    try:
        rviz = subprocess.Popen(["rviz2", "-d", str(config), "--ros-args", "-p", "use_sim_time:=true"])
        processes.append(rviz)
        print("Когда откроется RViz2, нажмите пробел в ЭТОМ терминале. Ctrl+C завершит просмотр.", flush=True)
        player = subprocess.Popen(play)
        processes.append(player)
        while player.poll() is None and rviz.poll() is None:
            time.sleep(0.15)
        if player.returncode == 0 and rviz.poll() is None:
            print("Запись закончилась. Закройте RViz2 или нажмите Ctrl+C.", flush=True)
            return rviz.wait()
        return rviz.returncode if rviz.returncode is not None else player.returncode
    except KeyboardInterrupt:
        return 130
    except OSError as exc:
        print(f"Ошибка запуска: {exc}", file=sys.stderr)
        return 1
    finally:
        for process in reversed(processes):
            stop(process)
        try:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSANOW, terminal)
        except termios.error:
            pass  # Терминал мог закрыться вместе с окном VS Code.


def on_terminate(signum, frame):
    raise SystemExit(128 + signum)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, on_terminate)
    sys.exit(main())
