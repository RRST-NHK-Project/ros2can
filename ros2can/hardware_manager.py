"""ハードウェア(シリアルポート)を直接専有して serial_bridge プロトコルを
喋るための管理クラス群。ポートスキャンは重い(1ポートあたり最大 数秒)ため
GUIスレッドをブロックしないよう別スレッド(QThread)で実行する。

[serial_bridge/src/main.cpp のスキャナスレッド構成を移植]

1本のポートに複数の DEVICE_ID (2026-12-24追加):
  BR独ステ4輪のDamiao中継HOSTは、自分のフレーム(例: 201)に加えて、CANでつないだ
  ノードのフレーム(例: 207〜209)も同じUSBで送受信する。そこで、DEVICE_IDごとの
  SerialLink を、同じポートなら1つのオブジェクトで共有する(self.links の値が同じ)。
  - ポートを開いた後に新しい DEVICE_ID のフレームが届いたら、その場で追加で専有する
    (ノードが後から起動した場合など)。
  - 一部の DEVICE_ID だけフレームが途絶えた時(ノードが止まった等)は、ポートは開いた
    まま、その DEVICE_ID だけ切断扱い(linkStateChanged False)にし、届けば接続に戻す。
  - 全部の DEVICE_ID が途絶えた時は、今までどおりポートを閉じて再接続を待つ。
  DEVICE_IDが1つだけのマイコンの動きは今までと同じ。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Set

from PyQt5.QtCore import QObject, QThread, pyqtSignal

from .serial_link import SerialLink, SerialLinkError, list_serial_ports, probe_port_ids


@dataclass
class HardwareConfig:
    excluded_ports: Set[str] = field(default_factory=set)
    scan_interval_sec: float = 5.0
    probe_timeout_sec: float = 2.0
    probe_settle_sec: float = 0.5
    rx_timeout_sec: float = 2.0
    reconnect_interval_sec: float = 3.0


class _ScannerThread(QThread):
    """未専有のポートを定期的にプローブし続けるバックグラウンドスレッド。"""

    deviceDetected = pyqtSignal(int, str)  # device_id, port

    def __init__(self, config: HardwareConfig, parent=None):
        super().__init__(parent)
        self.config = config
        self._running = True
        self._skip_ports_provider: Callable[[], Set[str]] = lambda: set()

    def set_skip_ports_provider(self, fn: Callable[[], Set[str]]) -> None:
        self._skip_ports_provider = fn

    def stop(self) -> None:
        self._running = False

    def run(self) -> None:
        while self._running:
            skip = self._skip_ports_provider() | set(self.config.excluded_ports)
            for port in list_serial_ports():
                if not self._running:
                    return
                if port in skip:
                    continue
                device_ids = probe_port_ids(
                    port,
                    timeout_sec=self.config.probe_timeout_sec,
                    settle_sec=self.config.probe_settle_sec)
                for device_id in device_ids:
                    self.deviceDetected.emit(device_id, port)

            waited = 0.0
            while waited < self.config.scan_interval_sec and self._running:
                time.sleep(0.1)
                waited += 0.1


class HardwareManager(QObject):
    """専有中デバイスの一覧管理と、定期的な送受信サービスを行う。

    [serial_bridge::SerialBridgeNode::update()/tx_callback() の役割を統合して移植]
    """

    frameReceived = pyqtSignal(int, list)     # device_id, values(24)
    linkStateChanged = pyqtSignal(int, bool)  # device_id, connected
    deviceClaimed = pyqtSignal(int, str)      # device_id, port (新規専有時)
    logMessage = pyqtSignal(str)              # 接続/切断/フレーム異常などの通知ログ

    def __init__(self, config: Optional[HardwareConfig] = None, parent=None):
        super().__init__(parent)
        self.config = config or HardwareConfig()
        # DEVICE_ID -> SerialLink。同じポートの DEVICE_ID は同じ SerialLink を共有する。
        self.links: Dict[int, SerialLink] = {}
        self._last_reconnect_attempt: Dict[str, float] = {}  # ポートごと
        self._last_rx_time: Dict[int, float] = {}
        # ポートは開いているが、その DEVICE_ID のフレームだけ途絶えている(共有ポートのみ)
        self._stale_ids: Set[int] = set()
        # 新規ファームウェア開発時の通信テストでフレーム同期ずれに気付けるよう、
        # FrameParser(frame_codec.py)が数えている checksum_errors/dropped_bytes の
        # 増分をログ化する際の基準値(ポートごと)。SerialLink.open()のたびにパーサが
        # 作り直されカウントは0に戻るため、再接続時にリセットする。
        self._last_checksum_errors: Dict[str, int] = {}
        self._last_dropped_bytes: Dict[str, int] = {}
        # firmware_dialog.py がpio書き込み中に一時的にスキャン/再接続の対象から
        # 外すポート。書き込み用サブプロセスとros2can自身のオープンが競合しないため。
        self._flash_locked_ports: Set[str] = set()

        self._scanner = _ScannerThread(self.config)
        self._scanner.set_skip_ports_provider(self._owned_ports)
        self._scanner.deviceDetected.connect(self._on_device_detected)

    # ---------------- lifecycle ----------------

    def start(self) -> None:
        self._scanner.start()

    def stop(self) -> None:
        self._scanner.stop()
        self._scanner.wait(2000)
        for link in self._unique_links():
            link.close()

    def _unique_links(self) -> List[SerialLink]:
        seen: List[SerialLink] = []
        for link in self.links.values():
            if not any(link is s for s in seen):
                seen.append(link)
        return seen

    def _ids_of(self, link: SerialLink) -> List[int]:
        return [device_id for device_id, other in self.links.items() if other is link]

    def _link_for_port(self, port: str) -> Optional[SerialLink]:
        for link in self._unique_links():
            if link.port == port:
                return link
        return None

    def _owned_ports(self) -> Set[str]:
        return {link.port for link in self._unique_links() if link.is_open} \
            | self._flash_locked_ports

    # ---------------- detection ----------------

    def _on_device_detected(self, device_id: int, port: str) -> None:
        existing = self.links.get(device_id)

        if existing is not None and existing.is_open:
            return  # 既に接続中: 何もしない

        if existing is not None and not existing.is_open and existing.port == port:
            # 同じポートでの再検出: 自前の再接続ロジック(_maybe_reconnect)に任せる
            return

        shared = self._link_for_port(port)
        if shared is not None and shared.is_open:
            # 同じポートを既に開いている(1本のポートに複数のDEVICE_ID): 共有する
            self._claim_on_link(device_id, shared)
            return

        link = SerialLink(port, device_id)
        try:
            link.open()
        except Exception:
            return

        if existing is not None:
            self._release_link_if_unused(existing, ignore_id=device_id)

        self.links[device_id] = link
        self._last_rx_time[device_id] = time.monotonic()
        self._stale_ids.discard(device_id)
        self._last_checksum_errors[port] = 0
        self._last_dropped_bytes[port] = 0
        self.deviceClaimed.emit(device_id, port)
        self.linkStateChanged.emit(device_id, True)
        self.logMessage.emit(f"[HW] id={device_id} port={port} を検出し接続しました")

    def _claim_on_link(self, device_id: int, link: SerialLink) -> None:
        """開いているポートに、新しい DEVICE_ID を追加で専有する。"""
        old = self.links.get(device_id)
        if old is not None and old is not link:
            self._release_link_if_unused(old, ignore_id=device_id)
        self.links[device_id] = link
        self._last_rx_time[device_id] = time.monotonic()
        self._stale_ids.discard(device_id)
        self.deviceClaimed.emit(device_id, link.port)
        self.linkStateChanged.emit(device_id, True)
        self.logMessage.emit(
            f"[HW] id={device_id} port={link.port} を検出し接続しました(同じポートの別DEVICE_ID)")

    def _release_link_if_unused(self, link: SerialLink, ignore_id: int) -> None:
        if not any(other is link for i, other in self.links.items() if i != ignore_id):
            link.close()

    # ---------------- periodic IO ----------------

    def service(self) -> None:
        """高頻度に呼び出し、全リンクの受信処理・切断検知・再接続を行う。"""
        now = time.monotonic()
        for link in self._unique_links():
            if not link.is_open:
                self._maybe_reconnect(link, now)
                continue

            try:
                frames = link.read_frames()
            except SerialLinkError as exc:
                self.logMessage.emit(f"[HW] port={link.port} でI/Oエラー: {exc}")
                self._handle_disconnect(link)
                continue

            for frame_id, values in frames:
                owner = self.links.get(frame_id)
                if owner is None:
                    # 開いているポートに新しいDEVICE_IDが現れた(ノードが後から起動した等)
                    self._claim_on_link(frame_id, link)
                elif owner is not link:
                    continue  # 別のポートが持つIDと重なったフレームは破棄
                self._last_rx_time[frame_id] = now
                if frame_id in self._stale_ids:
                    self._stale_ids.discard(frame_id)
                    self.linkStateChanged.emit(frame_id, True)
                    self.logMessage.emit(
                        f"[HW] id={frame_id} port={link.port} からのRXが戻りました")
                self.frameReceived.emit(frame_id, values)

            self._check_parser_errors(link)
            self._check_rx_timeouts(link, now)

    def _check_rx_timeouts(self, link: SerialLink, now: float) -> None:
        ids = self._ids_of(link)
        timed_out = [i for i in ids
                     if now - self._last_rx_time.get(i, now) >= self.config.rx_timeout_sec]
        if not timed_out:
            return
        if len(timed_out) == len(ids):
            # 全部途絶えた: 今までどおりポートごと切断扱い
            self.logMessage.emit(
                f"[HW] id={','.join(str(i) for i in ids)} port={link.port} からのRXが"
                f"{self.config.rx_timeout_sec:.1f}秒途絶えたため切断扱いにします")
            self._handle_disconnect(link)
            return
        # 共有ポートの一部だけ途絶えた: ポートは開いたまま、そのIDだけ切断扱い
        for i in timed_out:
            if i not in self._stale_ids:
                self._stale_ids.add(i)
                self.linkStateChanged.emit(i, False)
                self.logMessage.emit(
                    f"[HW] id={i} port={link.port} からのRXが{self.config.rx_timeout_sec:.1f}秒"
                    f"途絶えたため切断扱いにします(同じポートの他のDEVICE_IDは接続中)")

    def _check_parser_errors(self, link: SerialLink) -> None:
        """フレーム同期ずれ(チェックサム不一致/同期外れバイト破棄)が増えていたら
        通知する。新規ファームウェア開発時の通信テストで、フレーミング仕様の
        バグ(長さ計算ミス、チェックサム計算ミス等)に気付く手掛かりになる。"""
        port = link.port
        checksum_errors = link.parser.checksum_errors
        last_checksum = self._last_checksum_errors.get(port, 0)
        checksum_delta = checksum_errors - last_checksum
        if checksum_delta > 0:
            self._last_checksum_errors[port] = checksum_errors
            self.logMessage.emit(
                f"[HW] port={port} チェックサム不一致 x{checksum_delta} "
                f"(フレーム同期ずれの可能性、累計{checksum_errors})")

        # dropped_bytes はチェックサム不一致でも1byteずつ加算されるため、それ以外の
        # 原因(START_BYTE不一致/LENGTH異常による再同期)で増えた分だけを別掲する。
        dropped_bytes = link.parser.dropped_bytes
        last_dropped = self._last_dropped_bytes.get(port, 0)
        dropped_delta = dropped_bytes - last_dropped
        if dropped_delta > 0:
            self._last_dropped_bytes[port] = dropped_bytes
            extra = dropped_delta - checksum_delta
            if extra > 0:
                self.logMessage.emit(
                    f"[HW] port={port} 不正な同期バイトを{extra}byte破棄 "
                    f"(START_BYTE不一致 or LENGTH異常、累計{dropped_bytes})")

    def _handle_disconnect(self, link: SerialLink) -> None:
        link.close()
        self._last_reconnect_attempt[link.port] = time.monotonic()
        for i in self._ids_of(link):
            self._stale_ids.discard(i)
            self.linkStateChanged.emit(i, False)
        self.logMessage.emit(f"[HW] port={link.port} から切断されました")

    def _maybe_reconnect(self, link: SerialLink, now: float) -> None:
        if link.port in self._flash_locked_ports:
            return
        last_attempt = self._last_reconnect_attempt.get(link.port, 0.0)
        if now - last_attempt < self.config.reconnect_interval_sec:
            return
        self._last_reconnect_attempt[link.port] = now
        try:
            link.open()
            self._last_checksum_errors[link.port] = 0
            self._last_dropped_bytes[link.port] = 0
            for i in self._ids_of(link):
                self._last_rx_time[i] = now
                self._stale_ids.discard(i)
                self.linkStateChanged.emit(i, True)
            self.logMessage.emit(f"[HW] port={link.port} へ再接続しました")
        except Exception:
            pass

    def release(self, device_id: int) -> None:
        """デバイスの管理自体を終了する(GUI側で明示的に削除された場合)。"""
        link = self.links.pop(device_id, None)
        if link is not None and not any(other is link for other in self.links.values()):
            link.close()  # そのポートを使うDEVICE_IDが他に無ければ閉じる
        self._last_rx_time.pop(device_id, None)
        self._stale_ids.discard(device_id)

    def lock_port_for_flash(self, port: str) -> None:
        """firmware_dialog.py がpio書き込みを始める前に呼ぶ。

        既存の接続があれば閉じ、スキャナ(_owned_ports経由)・再接続ロジック
        (_maybe_reconnect)の両方から一時的に除外する。
        """
        self._flash_locked_ports.add(port)
        for link in self._unique_links():
            if link.port == port and link.is_open:
                link.close()
                for i in self._ids_of(link):
                    self._stale_ids.discard(i)
                    self.linkStateChanged.emit(i, False)
                self.logMessage.emit(f"[HW] port={port} を書き込みのため一時的に解放しました")

    def unlock_port_for_flash(self, port: str) -> None:
        """書き込み完了(成功/失敗/中断いずれも)後に必ず呼ぶ。以後は通常通り

        スキャン/再接続の対象に戻る。
        """
        self._flash_locked_ports.discard(port)
        self.logMessage.emit(f"[HW] port={port} の書き込み用ロックを解除しました")

    def write(self, device_id: int, data: List[int]) -> None:
        link = self.links.get(device_id)
        if link is None or not link.is_open:
            return
        try:
            link.write_data(data, device_id)
        except SerialLinkError:
            self._handle_disconnect(link)
