"""Run a short recording or the complete course benchmark via the project server."""

import argparse
import json
from urllib.request import urlopen

from websockets.sync.client import connect


ROOT_URL = "http://127.0.0.1:8000"


def send(socket, action, **fields):
    socket.send(json.dumps({"action": action, **fields}))


def receive_until(socket, wanted):
    while True:
        message = json.loads(socket.recv(timeout=45))
        message_type = message["type"]
        if message_type in {"error", "eval_error", "record_error"}:
            raise RuntimeError(message["message"])
        if message_type == "eval_progress":
            current, total = message["current"], message["total"]
            if current % 100 == 1 or current == total:
                print(f"Evaluated {current}/{total}", flush=True)
        if message_type in wanted:
            return message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port that has returned READY")
    parser.add_argument("--team", default="whx_test", help="Prefix for the benchmark CSVs")
    parser.add_argument("--record-samples", type=int, default=0, help="Record instead of evaluating")
    args = parser.parse_args()
    if args.record_samples < 0:
        parser.error("--record-samples must be non-negative")

    with urlopen(f"{ROOT_URL}/api/serial/ports", timeout=5) as response:
        ports = json.load(response)["ports"]
    if args.port not in {port["port"] for port in ports}:
        raise RuntimeError(f"{args.port} is absent from the server port list")

    with connect("ws://127.0.0.1:8000/ws") as socket:
        send(socket, "connect_card", port=args.port)
        receive_until(socket, {"card_connected"})
        print(f"{args.port} returned READY", flush=True)
        try:
            if args.record_samples:
                send(socket, "start_recording", port=args.port)
                receive_until(socket, {"record_started"})
                try:
                    for _ in range(args.record_samples):
                        receive_until(socket, {"record_sample"})
                finally:
                    send(socket, "stop_recording")
                result = receive_until(socket, {"record_stopped"})
            else:
                send(socket, "start_eval", port=args.port, team_name=args.team)
                try:
                    receive_until(socket, {"eval_started"})
                    result = receive_until(socket, {"eval_completed"})
                finally:
                    send(socket, "stop_eval")
        finally:
            send(socket, "disconnect_card", port=args.port)
            receive_until(socket, {"card_disconnected"})
        print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
