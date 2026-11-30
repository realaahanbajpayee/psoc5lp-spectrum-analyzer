"""Background USB-CDC serial worker for the PSoC spectrum-analyzer dashboard.

This module uses the packet definitions and stream parser in protocol.py.
The baud rate is a conventional pyserial setting; for USB CDC it is generally
not the physical USB link speed.
"""

from __future__ import annotations

import os
import queue
import time
from typing import Any

import serial
from serial.tools import list_ports
from PyQt5.QtCore import QThread, pyqtSignal

from protocol import (
    CMD_SET_CONFIG,
    COMMAND_SIZE,
    COMMAND_SYNC,
    PROTOCOL_VERSION,
    TelemetryParser,
    ConfigAck,
    DiagnosticFrame,
    ACK_APPLIED,
    verify_crc,
)


SERIAL_BAUDRATE = 115200
SIMULATOR_PORT_LINK = "/tmp/psoc_spectrum_sim"
SERIAL_TIMEOUT_S = 0.02
SERIAL_WRITE_TIMEOUT_S = 1.0
MAX_READ_CHUNK = 4096
COMMAND_QUEUE_DEPTH = 32


def list_serial_ports() -> list[dict[str, Any]]:
    """Return available serial ports, sorted by device name.

    Each item can be used directly to populate a GUI combo box. The `device`
    field is the value to pass to SerialWorker.connect_to_port().
    """
    results: list[dict[str, Any]] = []

    for info in sorted(list_ports.comports(), key=lambda item: item.device):
        results.append(
            {
                "device": info.device,
                "description": info.description or "Serial device",
                "hwid": info.hwid or "",
                "manufacturer": getattr(info, "manufacturer", None),
                "product": getattr(info, "product", None),
                "serial_number": getattr(info, "serial_number", None),
                "vid": getattr(info, "vid", None),
                "pid": getattr(info, "pid", None),
            }
        )

    # Linux pseudo-terminals are not normally returned by list_ports. Expose
    # the explicitly named PTY created by serial_simulator.py for loopback tests.
    if os.path.exists(SIMULATOR_PORT_LINK) and not any(
        item["device"] == SIMULATOR_PORT_LINK for item in results
    ):
        results.append(
            {
                "device": SIMULATOR_PORT_LINK,
                "description": "PSoC spectrum simulator (virtual serial)",
                "hwid": "VIRTUAL-PTY",
                "manufacturer": "Project simulator",
                "product": "Spectrum telemetry loopback",
                "serial_number": None,
                "vid": None,
                "pid": None,
            }
        )

    return results


class SerialWorker(QThread):
    """Own the serial connection in a worker thread.

    Connect the signals before calling start(). Then use:
        worker.start()
        worker.connect_to_port("COM7")       # Windows example
        worker.connect_to_port("/dev/ttyACM0")  # Linux/WSL example

    All serial open/read/write/close operations happen inside run(). Public
    methods place requests on a thread-safe queue rather than touching the
    serial object from the GUI thread.

    Signals:
        telemetry_received(frame): a protocol.TelemetryFrame
        connection_changed(connected, port): connection-state notification
        status_message(message): user-facing status text
        error_occurred(message): recoverable serial/protocol error
        statistics_updated(stats): periodic counters as a dictionary
        command_sent(packet): emitted after the complete command is written
    """

    telemetry_received = pyqtSignal(object)
    config_ack_received = pyqtSignal(object)
    diagnostic_received = pyqtSignal(object)
    connection_changed = pyqtSignal(bool, str)
    status_message = pyqtSignal(str)
    error_occurred = pyqtSignal(str)
    statistics_updated = pyqtSignal(dict)
    command_sent = pyqtSignal(bytes)

    def __init__(
        self,
        baudrate: int = SERIAL_BAUDRATE,
        parent=None,
    ) -> None:
        super().__init__(parent)

        if baudrate <= 0:
            raise ValueError("baudrate must be positive")

        self._baudrate = int(baudrate)
        self._commands: queue.Queue[tuple[str, Any]] = queue.Queue(
            maxsize=COMMAND_QUEUE_DEPTH
        )

        # These fields are owned by the worker thread once run() starts.
        self._serial: serial.Serial | None = None
        self._port: str | None = None
        self._parser = TelemetryParser()
        self._stop_requested = False

        self._bytes_received = 0
        self._bytes_transmitted = 0
        self._next_stats_time = 0.0

    # ------------------------------------------------------------------
    # Public, thread-safe request methods
    # ------------------------------------------------------------------

    def connect_to_port(self, port: str) -> bool:
        """Queue a connection request. Returns False if the queue is full."""
        if not isinstance(port, str) or not port.strip():
            self.error_occurred.emit("Select a valid serial port first.")
            return False

        return self._enqueue("connect", port.strip())

    def disconnect_device(self) -> bool:
        """Queue a normal disconnect request."""
        return self._enqueue("disconnect", None)

    def send_command(self, packet: bytes | bytearray) -> bool:
        """Queue one validated 38-byte SET_CONFIG command.

        The command is not reported as sent until pyserial has written all
        38 bytes successfully. A True return means only that it was queued.
        """
        try:
            command = bytes(packet)
        except (TypeError, ValueError) as exc:
            self.error_occurred.emit(f"Invalid command data: {exc}")
            return False

        try:
            self._validate_command(command)
        except ValueError as exc:
            self.error_occurred.emit(str(exc))
            return False

        return self._enqueue("send", command)

    def stop_worker(self) -> None:
        """Ask the thread to close the port and exit its event loop."""
        try:
            self._commands.put_nowait(("stop", None))
        except queue.Full:
            # Shutdown takes priority over pending UI requests.
            try:
                while True:
                    self._commands.get_nowait()
            except queue.Empty:
                pass
            try:
                self._commands.put_nowait(("stop", None))
            except queue.Full:
                # This should not occur after draining, but keep shutdown safe.
                self._stop_requested = True

    def _enqueue(self, action: str, payload: Any) -> bool:
        try:
            self._commands.put_nowait((action, payload))
            return True
        except queue.Full:
            self.error_occurred.emit(
                "Serial worker command queue is full; try again."
            )
            return False

    # ------------------------------------------------------------------
    # Command validation
    # ------------------------------------------------------------------

    @staticmethod
    def _validate_command(packet: bytes) -> None:
        if len(packet) != COMMAND_SIZE:
            raise ValueError(
                f"Configuration command must be {COMMAND_SIZE} bytes; "
                f"received {len(packet)}."
            )

        if packet[:2] != COMMAND_SYNC:
            raise ValueError("Configuration command has an invalid sync word.")

        if packet[2] != PROTOCOL_VERSION:
            raise ValueError("Configuration command uses an unsupported version.")

        if packet[3] != CMD_SET_CONFIG:
            raise ValueError("Unsupported command ID.")

        if packet[4] != 30:
            raise ValueError("Configuration command payload length must be 30.")

        if not verify_crc(packet, 36):
            raise ValueError("Configuration command CRC check failed.")

    # ------------------------------------------------------------------
    # QThread event loop
    # ------------------------------------------------------------------

    def run(self) -> None:
        self._stop_requested = False
        self._next_stats_time = time.monotonic() + 1.0
        self.status_message.emit("Serial worker started.")

        while not self._stop_requested:
            self._process_pending_commands()

            if self._stop_requested:
                break

            if self._serial is not None and self._serial.is_open:
                self._read_available()
            else:
                time.sleep(0.01)

            self._emit_statistics_if_due()

        self._close_port(reason="Serial worker stopped.")
        self.status_message.emit("Serial worker stopped.")

    def _process_pending_commands(self) -> None:
        while True:
            try:
                action, payload = self._commands.get_nowait()
            except queue.Empty:
                return

            if action == "connect":
                self._open_port(payload)
            elif action == "disconnect":
                self._close_port(reason="Disconnected by user.")
            elif action == "send":
                self._write_command(payload)
            elif action == "stop":
                self._stop_requested = True
                return

    # ------------------------------------------------------------------
    # Serial connection management (worker thread only)
    # ------------------------------------------------------------------

    def _open_port(self, port: str) -> None:
        self._close_port(reason="Switching serial port.")
        self._port = port
        self._parser.reset()

        try:
            self._serial = serial.Serial(
                port=port,
                baudrate=self._baudrate,
                timeout=SERIAL_TIMEOUT_S,
                write_timeout=SERIAL_WRITE_TIMEOUT_S,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
            )
        except (serial.SerialException, OSError, ValueError) as exc:
            self._serial = None
            self.connection_changed.emit(False, port)
            message = f"Could not open {port}: {exc}"
            self.error_occurred.emit(message)
            self.status_message.emit(message)
            return

        self.connection_changed.emit(True, port)
        self.status_message.emit(f"Connected to {port}.")

    def _close_port(self, reason: str = "Disconnected.") -> None:
        old_port = self._port or ""
        was_open = self._serial is not None and self._serial.is_open
        current = self._serial
        self._serial = None
        self._port = None

        if current is not None:
            try:
                current.close()
            except (serial.SerialException, OSError):
                pass

        if was_open:
            self.connection_changed.emit(False, old_port)
            self.status_message.emit(reason)

    # ------------------------------------------------------------------
    # Receive and transmit paths (worker thread only)
    # ------------------------------------------------------------------

    def _read_available(self) -> None:
        current = self._serial
        if current is None:
            return

        try:
            waiting = current.in_waiting
            if waiting <= 0:
                time.sleep(0.002)
                return

            data = current.read(min(waiting, MAX_READ_CHUNK))
            if not data:
                return

            self._bytes_received += len(data)
            frames = self._parser.feed(data)
            newest = None
            for frame in frames:
                if isinstance(frame, ConfigAck):
                    if frame.status == ACK_APPLIED:
                        newest = None
                    self.config_ack_received.emit(frame)
                elif isinstance(frame, DiagnosticFrame):
                    self.diagnostic_received.emit(frame)
                else:
                    newest = frame
            if newest is not None:
                self.telemetry_received.emit(newest)

        except (serial.SerialException, OSError) as exc:
            failed_port = self._port or "the selected port"
            self._close_port(reason=f"Connection to {failed_port} was lost.")
            message = f"Serial receive error on {failed_port}: {exc}"
            self.error_occurred.emit(message)
            self.status_message.emit(message)

    def _write_command(self, packet: bytes) -> None:
        current = self._serial
        if current is None or not current.is_open:
            self.error_occurred.emit(
                "Cannot send configuration: the device is not connected."
            )
            return

        try:
            total_written = 0
            while total_written < len(packet):
                written = current.write(packet[total_written:])
                if written is None or written <= 0:
                    raise serial.SerialTimeoutException(
                        "Serial write returned without making progress."
                    )
                total_written += written

            # write() has a finite timeout; flush() can block on Windows CDC.
            self._bytes_transmitted += total_written
            self.command_sent.emit(packet)
            self.status_message.emit("Configuration command transmitted.")

        except (serial.SerialException, OSError) as exc:
            failed_port = self._port or "the selected port"
            self._close_port(reason=f"Connection to {failed_port} was lost.")
            message = f"Serial transmit error on {failed_port}: {exc}"
            self.error_occurred.emit(message)
            self.status_message.emit(message)

    # ------------------------------------------------------------------
    # Periodic diagnostics
    # ------------------------------------------------------------------

    def _emit_statistics_if_due(self) -> None:
        now = time.monotonic()
        if now < self._next_stats_time:
            return

        self._next_stats_time = now + 1.0
        stats = {
            "timestamp_monotonic": now,
            "connected": self._serial is not None and self._serial.is_open,
            "port": self._port or "",
            "bytes_received": self._bytes_received,
            "bytes_transmitted": self._bytes_transmitted,
            "valid_frames": self._parser.valid_frames,
            "crc_errors": self._parser.crc_errors,
            "format_errors": self._parser.format_errors,
            "sequence_gaps": self._parser.sequence_gaps,
            "last_sequence": self._parser.last_sequence,
        }
        self.statistics_updated.emit(stats)
