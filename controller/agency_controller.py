#!/usr/bin/env python3
"""
Interactive terminal controller for the Agency Object Arduino sketches.

Workflow:
1. Type M1, M2, S2, or S3, then press Enter. The matching sketch is compiled and uploaded.
2. Press the top-row number keys for instant commands:
   1 -> A
   2 -> BR
   3 -> BL
   4 -> CR
   5 -> CL
   6 -> D
   0 -> N
"""

from __future__ import annotations

import argparse
import json
import os
from dataclasses import dataclass
from pathlib import Path
import shutil
import subprocess
import sys
import termios
import time
import tty


WORKSPACE = Path(__file__).resolve().parents[1]
DEFAULT_CLI = Path("/Users/user/Documents/Arduino/arduino-cli_1.4.1_macOS_ARM64/arduino-cli")
DEFAULT_FQBN = "arduino:avr:uno"
DEFAULT_PORT = "/dev/cu.usbmodem11101"
DEFAULT_BAUD = 115200
LOCAL_AUDIO_DIR = WORKSPACE / "5th_test" / "mp3"

SKETCHES = {
    "M1": WORKSPACE / "4th_test" / "M1",
    "M2": WORKSPACE / "4th_test" / "M2",
    "S2": WORKSPACE / "5th_test" / "S2",
    "S3": WORKSPACE / "5th_test" / "S3",
}
SKETCH_PREFIXES = {name[0] for name in SKETCHES}

KEY_COMMANDS = {
    "1": "A",
    "2": "BR",
    "3": "BL",
    "4": "CR",
    "5": "CL",
    "6": "D",
    "0": "N",
}

MODE_AUDIO_TRACKS = {
    "S2": {
        "BR": "0001.mp3",
        "BL": "0001.mp3",
        "CR": "0002.mp3",
        "CL": "0002.mp3",
        "D": "0003.mp3",
    },
    "S3": {
        "BR": "0004.mp3",
        "BL": "0004.mp3",
        "CR": "0005.mp3",
        "CL": "0005.mp3",
        "D": "0006.mp3",
    },
}


@dataclass
class BoardInfo:
    port: str
    fqbn: str
    board_name: str


class SerialLink:
    def __init__(self, port: str, baud: int) -> None:
        self.port = port
        self.baud = baud
        self.fd: int | None = None

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            finally:
                self.fd = None

    def open(self, retries: int = 30, delay_s: float = 0.5) -> None:
        self.close()
        last_error: OSError | None = None
        for _ in range(retries):
            try:
                fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                self._configure(fd)
                os.set_blocking(fd, True)
                self.fd = fd
                return
            except OSError as exc:
                last_error = exc
                time.sleep(delay_s)
        raise RuntimeError(f"Could not open serial port {self.port}: {last_error}")

    def write_line(self, text: str) -> None:
        if self.fd is None:
            raise RuntimeError("Serial port is not open.")
        payload = (text + "\n").encode("ascii")
        os.write(self.fd, payload)

    def _configure(self, fd: int) -> None:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] &= ~termios.CSIZE
        attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[2] &= ~termios.PARENB
        attrs[2] &= ~termios.CSTOPB
        if hasattr(termios, "CRTSCTS"):
            attrs[2] &= ~termios.CRTSCTS
        attrs[3] = 0
        speed = getattr(termios, f"B{self.baud}")
        attrs[4] = speed
        attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcflush(fd, termios.TCIOFLUSH)
        termios.tcsetattr(fd, termios.TCSANOW, attrs)


class RawTerminal:
    def __enter__(self) -> "RawTerminal":
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setraw(self.fd)
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)


class LocalAudioPlayer:
    def __init__(self, audio_dir: Path) -> None:
        self.audio_dir = audio_dir
        self.process: subprocess.Popen[bytes] | None = None

    def stop(self) -> None:
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=1.0)
        self.process = None

    def play(self, filename: str) -> None:
        audio_path = self.audio_dir / filename
        if not audio_path.exists():
            raise FileNotFoundError(f"Local audio file not found: {audio_path}")

        self.stop()
        self.process = subprocess.Popen(
            ["/usr/bin/afplay", str(audio_path)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )


class ControllerApp:
    def __init__(self, cli_path: Path, preferred_port: str | None, fqbn: str, baud: int) -> None:
        self.cli_path = cli_path
        self.preferred_port = preferred_port
        self.fqbn = fqbn
        self.baud = baud
        self.interactive = False
        self.selected_mode: str | None = None
        self.board: BoardInfo | None = None
        self.serial_link: SerialLink | None = None
        self.audio_player = LocalAudioPlayer(LOCAL_AUDIO_DIR)
        self.command_buffer = ""

    def print_banner(self) -> None:
        print("Agency Object terminal controller")
        print("Type M1, M2, S2, or S3, then press Enter to upload that sketch.")
        print("Or press c to connect to the sketch already running on the Arduino.")
        print("After that, use top-row keys: 1=A 2=BR 3=BL 4=CR 5=CL 6=D 0=N")
        print("When S2/S3 is active, B/C/D commands also play local audio from 5th_test/mp3.")
        print("Extra keys: c=current sketch, h=help, q=quit, Backspace=delete typed command")
        print()

    def render_prompt(self) -> None:
        if not self.interactive:
            return
        active = self.selected_mode or "--"
        port = self.board.port if self.board else (self.preferred_port or "--")
        prompt = f"[mode {active}] [port {port}] > {self.command_buffer}"
        sys.stdout.write("\r\x1b[2K" + prompt)
        sys.stdout.flush()

    def log(self, message: str) -> None:
        if self.interactive:
            sys.stdout.write("\r\x1b[2K" + message + "\n")
        else:
            sys.stdout.write(message + "\n")
        self.render_prompt()

    def show_help(self) -> None:
        self.log("Commands: c=current sketch, M1/M2/S2/S3 Enter, 1=A, 2=BR, 3=BL, 4=CR, 5=CL, 6=D, 0=N, q=quit")

    def run_interactive(self) -> None:
        self.interactive = True
        self.print_banner()
        self.render_prompt()
        with RawTerminal():
            while True:
                ch = sys.stdin.read(1)
                if ch in ("\x03", "\x04"):
                    raise KeyboardInterrupt
                if ch in ("\r", "\n"):
                    self._submit_buffer()
                    continue
                if ch in ("\x7f", "\b"):
                    if self.command_buffer:
                        self.command_buffer = self.command_buffer[:-1]
                        self.render_prompt()
                    continue
                if not self.command_buffer and ch in ("q", "Q"):
                    self.log("Exiting controller.")
                    return
                if not self.command_buffer and ch in ("h", "H", "?"):
                    self.show_help()
                    continue
                if not self.command_buffer and ch in ("c", "C"):
                    self.connect_current()
                    continue
                if self.command_buffer or ch.upper() in SKETCH_PREFIXES:
                    if ch.isprintable():
                        self.command_buffer += ch.upper()
                        self.render_prompt()
                    continue
                if ch in KEY_COMMANDS:
                    self.send_key(ch)

    def run_sequence(self, sequence: list[str]) -> None:
        for token in sequence:
            normalized = token.upper()
            if normalized in SKETCHES:
                self.switch_mode(normalized)
            elif normalized in ("C", "CURRENT"):
                self.connect_current()
            elif token in KEY_COMMANDS:
                self.send_key(token)
            else:
                raise ValueError(f"Unsupported sequence token: {token}")

    def _submit_buffer(self) -> None:
        if not self.command_buffer:
            self.render_prompt()
            return
        token = self.command_buffer.upper()
        self.command_buffer = ""
        self.render_prompt()
        if token in SKETCHES:
            self.switch_mode(token)
        else:
            self.log(f"Unknown command: {token}. Use M1, M2, S2, or S3.")

    def connect_current(self) -> None:
        self.log("Connecting to the sketch currently running on the Arduino...")
        board = self.detect_board()

        if self.serial_link is not None:
            self.serial_link.close()
            self.serial_link = None
        self.audio_player.stop()

        link = SerialLink(board.port, self.baud)
        link.open()

        # Opening the serial port resets an Arduino UNO, so wait once before sending commands.
        time.sleep(2.0)

        self.board = board
        self.serial_link = link
        self.selected_mode = "CURRENT"
        self.log("Current sketch is ready. Press 1/2/3/4/5/6/0 for instant commands.")

    def switch_mode(self, mode: str) -> None:
        sketch_dir = SKETCHES[mode]
        if not sketch_dir.exists():
            raise FileNotFoundError(f"Sketch directory not found: {sketch_dir}")

        self.log(f"Switching to {mode}: detecting board...")
        board = self.detect_board()

        if self.serial_link is not None:
            self.serial_link.close()
            self.serial_link = None
        self.audio_player.stop()

        self.log(f"Compiling {mode} for {board.board_name} on {board.port}...")
        self.run_cli(["compile", "--fqbn", board.fqbn, str(sketch_dir)])

        self.log(f"Uploading {mode} to {board.port}...")
        self.run_cli(["upload", "-p", board.port, "--fqbn", board.fqbn, str(sketch_dir)])

        time.sleep(2.0)
        board = self.detect_board()
        link = SerialLink(board.port, self.baud)
        link.open()

        # Opening the serial port resets an Arduino UNO, so wait once more.
        time.sleep(2.0)

        self.board = board
        self.serial_link = link
        self.selected_mode = mode
        self.log(f"{mode} is ready. Press 1/2/3/4/5/6/0 for instant commands.")

    def send_key(self, key: str) -> None:
        if self.selected_mode is None or self.serial_link is None:
            self.log("Press c to use the current sketch, or select M1, M2, S2, or S3 first.")
            return
        command = KEY_COMMANDS[key]
        self.serial_link.write_line(command)
        self.play_local_audio_for_command(command)
        self.log(f"[{self.selected_mode}] sent {command}")

    def play_local_audio_for_command(self, command: str) -> None:
        if self.selected_mode is None:
            return

        mode_tracks = MODE_AUDIO_TRACKS.get(self.selected_mode)
        if mode_tracks is None:
            return

        filename = mode_tracks.get(command)
        if filename is None:
            return

        try:
            self.audio_player.play(filename)
        except FileNotFoundError as exc:
            self.log(str(exc))

    def run_cli(self, args: list[str]) -> None:
        cmd = [str(self.cli_path), *args]
        completed = subprocess.run(cmd, capture_output=True, text=True)
        if completed.returncode != 0:
            output = "\n".join(part for part in (completed.stdout.strip(), completed.stderr.strip()) if part)
            raise RuntimeError(f"Command failed: {' '.join(cmd)}\n{output}")

    def detect_board(self) -> BoardInfo:
        completed = subprocess.run(
            [str(self.cli_path), "board", "list", "--json"],
            check=True,
            capture_output=True,
            text=True,
        )
        payload = json.loads(completed.stdout)
        detected_ports = payload.get("detected_ports", [])
        matches: list[BoardInfo] = []

        for entry in detected_ports:
            matching_boards = entry.get("matching_boards") or []
            if not matching_boards:
                continue
            port_info = entry.get("port", {})
            port_address = port_info.get("address")
            if not port_address:
                continue
            for board in matching_boards:
                matches.append(
                    BoardInfo(
                        port=port_address,
                        fqbn=board.get("fqbn") or self.fqbn,
                        board_name=board.get("name") or "Unknown board",
                    )
                )

        if self.preferred_port:
            for board in matches:
                if board.port == self.preferred_port:
                    return board
            return BoardInfo(port=self.preferred_port, fqbn=self.fqbn, board_name="Configured board")

        if len(matches) == 1:
            return matches[0]
        if not matches:
            return BoardInfo(port=DEFAULT_PORT, fqbn=self.fqbn, board_name="Fallback board")
        raise RuntimeError(
            "Multiple boards detected. Re-run with --port to choose one: "
            + ", ".join(f"{board.board_name}@{board.port}" for board in matches)
        )


def resolve_cli_path(cli_override: str | None) -> Path:
    if cli_override:
        cli_path = Path(cli_override).expanduser()
    elif DEFAULT_CLI.exists():
        cli_path = DEFAULT_CLI
    else:
        found = shutil.which("arduino-cli")
        if not found:
            raise FileNotFoundError("arduino-cli was not found.")
        cli_path = Path(found)

    if not cli_path.exists():
        raise FileNotFoundError(f"arduino-cli not found at: {cli_path}")
    return cli_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Interactive controller for Agency Object sketches.")
    parser.add_argument("--cli", help="Path to arduino-cli.")
    parser.add_argument("--port", help="Serial port to use, for example /dev/cu.usbmodem11101.")
    parser.add_argument("--fqbn", default=DEFAULT_FQBN, help="Board FQBN. Default: arduino:avr:uno")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="Serial baud rate. Default: 115200")
    parser.add_argument(
        "--sequence",
        nargs="+",
        help="Non-interactive test sequence, for example: --sequence M1 1 0 S2 6",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    cli_path = resolve_cli_path(args.cli)
    app = ControllerApp(cli_path=cli_path, preferred_port=args.port, fqbn=args.fqbn, baud=args.baud)

    try:
        if args.sequence:
            app.run_sequence(args.sequence)
        else:
            app.run_interactive()
        return 0
    except KeyboardInterrupt:
        print("\nStopped.")
        return 130
    except Exception as exc:  # noqa: BLE001
        print(f"\nError: {exc}", file=sys.stderr)
        return 1
    finally:
        if app.serial_link is not None:
            app.serial_link.close()
        app.audio_player.stop()


if __name__ == "__main__":
    raise SystemExit(main())
