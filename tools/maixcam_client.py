"""PC-side HTTP client, SSH tunnel manager, and offline snapshot I/O for MaixCAM debug GUI."""
from __future__ import annotations

import base64
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple
from urllib import error as urllib_error
from urllib import request as urllib_request

DISCOVERY_UDP_PORT = 8766
DISCOVERY_PROBE = b"MAIXCAM_RESCUE_DISCOVER_V1"


class MaixClientError(RuntimeError):
    """Raised when an HTTP request to MaixCAM debug server fails."""

    def __init__(self, message: str, status_code: Optional[int] = None) -> None:
        super().__init__(message)
        self.status_code = status_code


class MaixDebugClient:
    """Zero-dependency HTTP client for MaixDebugServer (bypasses Windows system proxy)."""

    def __init__(self, base_url: str, timeout_s: float = 3.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout_s = max(0.3, float(timeout_s))
        # Bypass OS/registry proxies so localhost tunnels and LAN IPs connect directly.
        self._opener = urllib_request.build_opener(urllib_request.ProxyHandler({}))

    def _request_json(self, method: str, path: str, payload: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        url = f"{self.base_url}{path}"
        data: Optional[bytes] = None
        headers = {"Accept": "application/json"}
        if payload is not None:
            data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json; charset=utf-8"

        req = urllib_request.Request(url, data=data, headers=headers, method=method)
        try:
            with self._opener.open(req, timeout=self.timeout_s) as resp:
                raw = resp.read().decode("utf-8", errors="replace")
                return json.loads(raw) if raw else {}
        except urllib_error.HTTPError as exc:
            body_text = ""
            try:
                body_text = exc.read().decode("utf-8", errors="replace")
                parsed = json.loads(body_text)
                msg = parsed.get("error") or body_text
            except Exception:
                msg = body_text or str(exc)
            raise MaixClientError(f"HTTP {exc.code}: {msg}", status_code=exc.code) from exc
        except urllib_error.URLError as exc:
            raise MaixClientError(f"连接失败 ({url}): {exc.reason}") from exc
        except TimeoutError as exc:
            raise MaixClientError(f"请求超时 ({url})") from exc
        except OSError as exc:
            raise MaixClientError(f"网络错误 ({url}): {exc}") from exc

    def get_status(
        self,
        *,
        since_seq: int = 0,
        since_tel_seq: Optional[int] = None,
    ) -> Dict[str, Any]:
        params: List[str] = []
        if since_seq > 0:
            params.append(f"since_seq={int(since_seq)}")
        if since_tel_seq is not None and int(since_tel_seq) >= 0:
            params.append(f"since_tel_seq={int(since_tel_seq)}")
        if params:
            return self._request_json("GET", f"/api/status?{'&'.join(params)}")
        return self._request_json("GET", "/api/status")

    def get_event_snapshots(self, *, since_event_seq: int = 0, limit: int = 4) -> Dict[str, Any]:
        seq = max(0, int(since_event_seq))
        lim = max(1, min(12, int(limit)))
        resp = self._request_json("GET", f"/api/event_snapshots?since_event_seq={seq}&limit={lim}")
        events = resp.get("events")
        if isinstance(events, list):
            for item in events:
                if isinstance(item, dict):
                    b64 = item.get("image_jpeg_b64") or ""
                    item["image_bytes"] = base64.b64decode(b64) if b64 else b""
        return resp

    def get_config(self) -> Dict[str, Any]:
        return self._request_json("GET", "/api/config")

    def get_snapshot(self, quality: int = 82) -> Dict[str, Any]:
        q = max(20, min(95, int(quality)))
        resp = self._request_json("GET", f"/api/snapshot?quality={q}")
        b64 = resp.get("image_jpeg_b64") or ""
        image_bytes = base64.b64decode(b64) if b64 else b""
        resp["image_bytes"] = image_bytes
        return resp

    def send_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        return self._request_json("POST", "/api/control", payload)

    def update_config(self, updates: Dict[str, Any], *, save: bool = False) -> Dict[str, Any]:
        return self._request_json("POST", "/api/config", {"updates": updates, "save": bool(save)})


def _local_bind_ipv4s() -> List[str]:
    ips: List[str] = ["0.0.0.0"]
    seen = {"0.0.0.0"}
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = str(info[4][0])
            if ip and not ip.startswith("127.") and ip not in seen:
                seen.add(ip)
                ips.append(ip)
    except OSError:
        pass
    return ips


def discover_maixcam_devices(
    *,
    timeout_s: float = 1.2,
    discovery_port: int = DISCOVERY_UDP_PORT,
    target_hosts: Optional[Sequence[str]] = None,
) -> List[Dict[str, Any]]:
    """Broadcast a UDP probe across local interfaces to discover running MaixCAM debug servers."""
    sockets: List[socket.socket] = []
    bind_ips = ["127.0.0.1"] if target_hosts else _local_bind_ipv4s()
    try:
        for bind_ip in bind_ips:
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                sock.bind((bind_ip, 0))
                sock.setblocking(False)
                sockets.append(sock)
            except OSError:
                continue

        if not sockets:
            return []

        for sock in sockets:
            if target_hosts:
                targets = list(target_hosts)
            else:
                targets = ["255.255.255.255"]
                local_ip = sock.getsockname()[0]
                parts = local_ip.split(".")
                if len(parts) == 4 and local_ip != "0.0.0.0":
                    targets.append(f"{parts[0]}.{parts[1]}.{parts[2]}.255")
            for dst in targets:
                try:
                    sock.sendto(DISCOVERY_PROBE, (dst, int(discovery_port)))
                except OSError:
                    continue

        deadline = time.monotonic() + max(0.15, float(timeout_s))
        found: Dict[Tuple[str, int], Dict[str, Any]] = {}
        while time.monotonic() < deadline:
            got_any = False
            for sock in sockets:
                while True:
                    try:
                        data, addr = sock.recvfrom(1024)
                    except BlockingIOError:
                        break
                    except OSError:
                        break
                    got_any = True
                    try:
                        payload = json.loads(data.decode("utf-8", errors="replace"))
                    except Exception:
                        continue
                    if not isinstance(payload, dict) or payload.get("service") != "maixcam_rescue":
                        continue
                    sender_ip = str(addr[0])
                    port = int(payload.get("port") or 8765)
                    key = (sender_ip, port)
                    if key not in found:
                        found[key] = {
                            "ip": sender_ip,
                            "port": port,
                            "hostname": str(payload.get("hostname") or "maixcam"),
                            "ips": list(payload.get("ips") or [sender_ip]),
                        }
            if not got_any:
                time.sleep(0.03)
        return sorted(found.values(), key=lambda d: (d["ip"], d["port"]))
    finally:
        for sock in sockets:
            try:
                sock.close()
            except OSError:
                pass


def _tcp_port_open(host: str, port: int, timeout_s: float = 0.2) -> bool:
    try:
        with socket.create_connection((host, int(port)), timeout=timeout_s):
            return True
    except OSError:
        return False


class SshTunnelManager:
    """Manages local SSH port forwarding (`ssh -N -L local:127.0.0.1:remote user@host`)."""

    def __init__(self) -> None:
        self._proc: Optional[subprocess.Popen] = None
        self.local_port: int = 8765
        self.remote_host: str = ""
        self.remote_port: int = 8765

    @property
    def is_running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def build_ssh_args(
        self,
        host: str,
        *,
        user: str = "root",
        local_port: int = 8765,
        remote_port: int = 8765,
        ssh_port: int = 22,
        batch_mode: bool = True,
    ) -> list[str]:
        ssh_bin = shutil.which("ssh") or "ssh"
        args = [
            ssh_bin,
            "-N",
            "-o",
            "ExitOnForwardFailure=yes",
            "-o",
            "ServerAliveInterval=10",
            "-o",
            "ServerAliveCountMax=3",
            "-o",
            "ConnectTimeout=5",
            "-o",
            "StrictHostKeyChecking=accept-new",
            "-p",
            str(int(ssh_port)),
            "-L",
            f"127.0.0.1:{int(local_port)}:127.0.0.1:{int(remote_port)}",
        ]
        if batch_mode:
            args.extend(["-o", "BatchMode=yes"])
        args.append(f"{user}@{host}")
        return args

    def start_background(
        self,
        host: str,
        *,
        user: str = "root",
        local_port: int = 8765,
        remote_port: int = 8765,
        ssh_port: int = 22,
        wait_s: float = 4.0,
    ) -> Tuple[bool, str]:
        """Start non-interactive SSH tunnel (requires key-based auth)."""
        self.stop()
        if not host.strip():
            return False, "请先填写 MaixCAM IP 地址"
        cmd = self.build_ssh_args(
            host.strip(),
            user=user.strip() or "root",
            local_port=local_port,
            remote_port=remote_port,
            ssh_port=ssh_port,
            batch_mode=True,
        )
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0) if os.name == "nt" else 0
        try:
            proc = subprocess.Popen(
                cmd,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                creationflags=creationflags,
            )
        except OSError as exc:
            return False, f"启动 ssh 失败: {exc}"

        self._proc = proc
        self.local_port = int(local_port)
        self.remote_host = host.strip()
        self.remote_port = int(remote_port)

        deadline = time.monotonic() + max(0.5, float(wait_s))
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                err_text = (proc.stderr.read() if proc.stderr else "").strip()
                self._proc = None
                hint = (
                    "（若未配置免密登录，请点“终端开隧道”输入一次密码 root）"
                    if "Permission denied" in err_text or "publickey" in err_text
                    else ""
                )
                return False, f"SSH 隧道退出: {err_text or f'code={proc.returncode}'} {hint}".strip()
            if _tcp_port_open("127.0.0.1", local_port, timeout_s=0.15):
                return True, f"SSH 隧道已就绪: 127.0.0.1:{local_port} -> {host}:{remote_port}"
            time.sleep(0.1)

        if proc.poll() is None:
            return True, f"SSH 隧道已启动（等待转发就绪）: 127.0.0.1:{local_port} -> {host}:{remote_port}"
        err_text = (proc.stderr.read() if proc.stderr else "").strip()
        self._proc = None
        return False, f"SSH 隧道失败: {err_text or f'code={proc.returncode}'}"

    def open_terminal_tunnel(
        self,
        host: str,
        *,
        user: str = "root",
        local_port: int = 8765,
        remote_port: int = 8765,
        ssh_port: int = 22,
    ) -> Tuple[bool, str]:
        """Launch an interactive SSH tunnel window so the user can enter the SSH password once."""
        if not host.strip():
            return False, "请先填写 MaixCAM IP 地址"
        cmd = self.build_ssh_args(
            host.strip(),
            user=user.strip() or "root",
            local_port=local_port,
            remote_port=remote_port,
            ssh_port=ssh_port,
            batch_mode=False,
        )
        self.stop()
        try:
            if os.name == "nt":
                proc = subprocess.Popen(cmd, creationflags=subprocess.CREATE_NEW_CONSOLE)
            else:
                proc = subprocess.Popen(cmd)
        except OSError as exc:
            return False, f"打开 SSH 终端失败: {exc}"
        self._proc = proc
        self.local_port = int(local_port)
        self.remote_host = host.strip()
        self.remote_port = int(remote_port)
        return (
            True,
            f"已弹出 SSH 隧道窗口（默认密码通常为 root），认证后即可通过 127.0.0.1:{local_port} 通信",
        )

    def stop(self) -> None:
        proc = self._proc
        self._proc = None
        if proc is None:
            return
        if proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=1.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass


def pixel_bearing_mrad(
    px_x: float,
    camera_meta: Optional[Dict[str, Any]],
) -> int:
    """Compute horizontal bearing_mrad (left-positive) for a camera pixel matching vision.py."""
    cam = camera_meta or {}
    frame_w = max(1.0, float(cam.get("width", 320)))
    hfov_deg = float(cam.get("hfov_deg", 57.0))
    half_w = 0.5 * frame_w
    norm = (half_w - float(px_x)) / max(1.0, half_w)
    return int(round(norm * 0.5 * math.radians(hfov_deg) * 1000.0))


def save_snapshot_bundle(
    out_root: Path,
    snapshot: Dict[str, Any],
    *,
    overlay_png_bytes: Optional[bytes] = None,
    prefix: str = "snap",
) -> Path:
    """Save raw.jpg, meta.json, and optional overlay.png into a unique timestamped directory."""
    out_root = Path(out_root)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
    bundle_dir = out_root / f"{prefix}_{stamp}"
    suffix = 1
    while bundle_dir.exists():
        bundle_dir = out_root / f"{prefix}_{stamp}_{suffix}"
        suffix += 1
    bundle_dir.mkdir(parents=True, exist_ok=True)

    meta = snapshot.get("meta") or {}
    (bundle_dir / "meta.json").write_text(
        json.dumps(meta, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )

    image_bytes = snapshot.get("image_bytes")
    if image_bytes is None and snapshot.get("image_jpeg_b64"):
        image_bytes = base64.b64decode(snapshot["image_jpeg_b64"])
    if image_bytes:
        (bundle_dir / "raw.jpg").write_bytes(image_bytes)

    if overlay_png_bytes:
        (bundle_dir / "overlay.png").write_bytes(overlay_png_bytes)

    return bundle_dir


def load_snapshot_bundle(path: Path) -> Dict[str, Any]:
    """Load a previously saved snapshot directory or meta.json file."""
    target = Path(path)
    meta_path = target / "meta.json" if target.is_dir() else target
    if not meta_path.exists():
        raise FileNotFoundError(f"找不到快照文件: {meta_path}")
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    raw_path = meta_path.parent / "raw.jpg"
    image_bytes = raw_path.read_bytes() if raw_path.exists() else b""
    return {
        "ok": True,
        "meta": meta,
        "image_bytes": image_bytes,
        "source_path": str(meta_path),
    }
