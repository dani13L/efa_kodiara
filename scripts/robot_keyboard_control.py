w#!/usr/bin/env python3
"""
Keyboard controller for ESP32 robot over UDP.

Default target matches firmware AP mode:
  host: 192.168.4.1
  port: 4210
"""

import argparse
import select
import socket
import sys
import termios
import tty


DEFAULT_HOST = "192.168.4.1"
DEFAULT_PORT = 4210
MIN_SPEED = 0
MAX_SPEED = 255
MIN_TURN = 0
MAX_TURN = 100


def clamp(value: int, low: int, high: int) -> int:
    return max(low, min(high, value))


def print_help(speed: int, turn_rate: int, host: str, port: int) -> None:
    print("\n=== Robot Keyboard Control (UDP) ===")
    print(f"Target: {host}:{port}")
    print(f"Speed: {speed} | Turn rate: {turn_rate}%")
    print("")
    print("Movement:")
    print("  w  -> Forward (F)")
    print("  x  -> Backward (B)")
    print("  a  -> Strafe left (L)")
    print("  d  -> Strafe right (R)")
    print("  q  -> Forward-left (Q)")
    print("  e  -> Forward-right (E)")
    print("  z  -> Backward-left (Z)")
    print("  c  -> Backward-right (C)")
    print("  b  -> Brake (K)")
    print("  space -> Stop (S)")
    print("")
    print("Tuning:")
    print("  + / = -> Speed +10")
    print("  -     -> Speed -10")
    print("  ]     -> Turn rate +5")
    print("  [     -> Turn rate -5")
    print("")
    print("Other:")
    print("  h     -> Show help")
    print("  ESC   -> Quit")
    print("  Ctrl+C-> Quit")
    print("")


def send_command(sock: socket.socket, target: tuple[str, int], cmd: str) -> None:
    sock.sendto(cmd.encode("utf-8"), target)
    print(f"-> {cmd}")


def read_key_nonblocking(timeout_s: float = 0.05) -> str | None:
    rlist, _, _ = select.select([sys.stdin], [], [], timeout_s)
    if not rlist:
        return None
    return sys.stdin.read(1)


def main() -> int:
    parser = argparse.ArgumentParser(description="Control ESP32 robot via UDP keyboard")
    parser.add_argument("--host", default=DEFAULT_HOST, help="ESP32 IP address")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="ESP32 UDP port")
    parser.add_argument("--speed", type=int, default=180, help="Initial speed (0-255)")
    parser.add_argument("--turn", type=int, default=50, help="Initial turn rate (0-100)")
    args = parser.parse_args()

    speed = clamp(args.speed, MIN_SPEED, MAX_SPEED)
    turn_rate = clamp(args.turn, MIN_TURN, MAX_TURN)
    target = (args.host, args.port)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    old_settings = termios.tcgetattr(sys.stdin.fileno())
    tty.setcbreak(sys.stdin.fileno())

    key_to_cmd = {
        "w": "F",
        "x": "B",
        "a": "L",
        "d": "R",
        "q": "Q",
        "e": "E",
        "z": "Z",
        "c": "C",
        "b": "K",
        " ": "S",
    }

    try:
        print_help(speed, turn_rate, args.host, args.port)
        send_command(sock, target, f"V{speed}")
        send_command(sock, target, f"T{turn_rate}")

        while True:
            key = read_key_nonblocking()
            if key is None:
                continue

            if key == "\x1b":  # ESC
                print("Quit.")
                break

            if key.lower() == "h":
                print_help(speed, turn_rate, args.host, args.port)
                continue

            if key in ("+", "="):
                speed = clamp(speed + 10, MIN_SPEED, MAX_SPEED)
                send_command(sock, target, f"V{speed}")
                continue
            if key == "-":
                speed = clamp(speed - 10, MIN_SPEED, MAX_SPEED)
                send_command(sock, target, f"V{speed}")
                continue
            if key == "]":
                turn_rate = clamp(turn_rate + 5, MIN_TURN, MAX_TURN)
                send_command(sock, target, f"T{turn_rate}")
                continue
            if key == "[":
                turn_rate = clamp(turn_rate - 5, MIN_TURN, MAX_TURN)
                send_command(sock, target, f"T{turn_rate}")
                continue

            cmd = key_to_cmd.get(key.lower())
            if cmd is None:
                continue

            # Diagonal commands carry turn rate directly (Qnn/Enn/Znn/Cnn)
            if cmd in {"Q", "E", "Z", "C"}:
                send_command(sock, target, f"{cmd}{turn_rate}")
            else:
                send_command(sock, target, cmd)

    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        # Safety stop before exit.
        try:
            send_command(sock, target, "S")
        except OSError:
            pass
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_settings)
        sock.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
