"""Open a live camera preview over the user's verified SSH connection."""

import argparse
import base64
from http.client import HTTPConnection, HTTPException
import json
from pathlib import Path
import re
import shlex
import subprocess


def ssh_command(target, port, remote_port, topic):
    # A remote terminal lets Ctrl+C stop this specific subscriber. The source
    # travels in the SSH command so stdin is free for the interactive terminal.
    source = Path(__file__).with_name("ros_camera_preview.py").read_bytes()
    encoded = base64.b64encode(source).decode("ascii")
    run = f"import base64;exec(compile(base64.b64decode('{encoded}'), 'ros_camera_preview.py', 'exec'))"
    python = shlex.join(["/usr/bin/python3", "-B", "-u", "-c", run, "--port", str(remote_port),
                         "--workbench-port", str(port), "--topic", topic])
    remote = "source /opt/ros/humble/setup.bash && exec " + python
    return ["ssh", "-t", "-o", "StrictHostKeyChecking=yes", "-o", "UpdateHostKeys=no",
            "-o", "ConnectTimeout=8", "-o", "ExitOnForwardFailure=yes",
            "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=3",
            "-R", f"127.0.0.1:{remote_port}:127.0.0.1:{port}", target, shlex.join(["bash", "-lc", remote])]


def main(argv=None):
    parser = argparse.ArgumentParser(description="在电脑上订阅香橙派相机，Ctrl+C 结束预览。")
    parser.add_argument("target", help="已核验的 SSH 主机别名或 user@host")
    parser.add_argument("--port", type=int, default=8765, help="本机工作台端口")
    parser.add_argument("--remote-port", type=int, default=18771, help="板端 SSH 隧道回环端口")
    parser.add_argument("--topic", default="/camera/color/image_raw",
                        choices=["/camera/color/image_raw", "/semantic_map/rgb_detections"])
    args = parser.parse_args(argv)
    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_@.\-]{0,200}", args.target):
        parser.error("请使用有效的 SSH 主机别名或 user@host。")
    if not all(1 <= port <= 65535 for port in (args.port, args.remote_port)):
        parser.error("端口须在 1 到 65535 之间。")
    connection = HTTPConnection("127.0.0.1", args.port, timeout=4)
    try:
        connection.request("GET", "/api/scene/version")
        response = connection.getresponse()
        if response.status != 200 or not isinstance(json.loads(response.read(2048)).get("revision"), int):
            raise ValueError("unexpected workbench response")
    except (OSError, HTTPException, ValueError, AttributeError):
        parser.exit(1, f"找不到本机工作台，请先启动 cloud_agent.vision --port {args.port}。\n")
    finally:
        connection.close()
    print(f"预览 {args.topic} → http://127.0.0.1:{args.port}/#overview 。Ctrl+C 结束。", flush=True)
    try:
        return subprocess.call(ssh_command(args.target, args.port, args.remote_port, args.topic))
    except FileNotFoundError:
        parser.exit(1, "请在装有 OpenSSH 客户端的电脑上运行。\n")
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
