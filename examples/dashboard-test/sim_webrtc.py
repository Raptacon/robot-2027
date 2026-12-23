"""A pretend camera streamed over WebRTC, for testing a dashboard (simulation only).

WebRTC sends H.264 video, which needs far less of the network than motion JPEG:
each picture says only what changed since the last. A dashboard asks for it by
WHEP, a standard way to ask: it POSTs an offer (what it can receive, as SDP
text) to the camera's address, and gets the answer back. The video then comes
over UDP, and a DELETE to the address in the answer's ``Location`` ends it. A
dashboard that vanishes without one is dropped within a minute.

NetworkTables lists the camera as WPILib's camera server lists its own, with
``whep:`` before the address in ``/CameraPublisher/<name>/streams``. That's how
we expect SystemCore and Limelight to list theirs; it hasn't been compared
with a real one yet.

The package ``aiortc`` (in ``requirements.txt``) does the WebRTC.
"""

from __future__ import annotations

import asyncio
import logging
import threading
import time
import uuid
from fractions import Fraction
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import aioice.ice
import ifaddr
import ntcore
import numpy as np
from aiortc import MediaStreamTrack, RTCConfiguration, RTCPeerConnection, RTCRtpSender, RTCSessionDescription
from av import VideoFrame

PORT = 8889
"""Where to ask for the video (TCP): the port other WHEP servers use."""
PATH = "/front"
_LONGEST_OFFER = 65_536
"""Bytes; a real offer is a few thousand."""
_ANSWER_S = 10.0
"""The longest making an answer may take."""
_LOOPBACK = "127.0.0.1"
_CLOCK = 90_000
"""Video times are in 90,000ths of a second."""


class WebRtcStream:
    """Streams pictures to every dashboard that asks.

    It's used as a ``cscore`` source is: :meth:`put_frame` while
    :meth:`is_enabled`.

    Args:
        port: the TCP port to answer on; 0 picks a free one.

    Raises:
        OSError: the port is taken.
    """

    def __init__(self, port: int = PORT) -> None:
        _offer_this_computer()
        logging.getLogger("aioice").setLevel(logging.WARNING)  # it logs every address it tries
        self._viewers: dict[str, tuple[RTCPeerConnection, _Pictures]] = {}
        self._server = ThreadingHTTPServer(("", port), _handler(self))
        self._server.daemon_threads = True
        self.port: int = self._server.server_address[1]
        self._loop = asyncio.new_event_loop()
        threading.Thread(target=self._loop.run_forever, name="sim webrtc", daemon=True).start()
        threading.Thread(target=self._server.serve_forever, name="sim whep", daemon=True).start()

    def is_enabled(self) -> bool:
        """Whether anything is watching."""
        return bool(self._viewers)

    def put_frame(self, picture: np.ndarray) -> None:
        """Send a picture: rows from the top, each pixel blue, green, red. Don't change it afterwards."""
        self._loop.call_soon_threadsafe(self._show, picture, time.monotonic())

    def close(self) -> None:
        """Stop answering and end every stream."""
        self._server.shutdown()
        self._server.server_close()
        for viewer in list(self._viewers):
            self.hang_up(viewer)

    def answer(self, offer: str) -> tuple[str, str]:
        """Start a stream for a dashboard's ``offer``: the stream's id, and the answer to send back."""
        return asyncio.run_coroutine_threadsafe(self._answer(offer), self._loop).result(_ANSWER_S)

    def hang_up(self, viewer: str) -> None:
        """End the stream with this id, if there is one."""
        asyncio.run_coroutine_threadsafe(self._end(viewer), self._loop).result(_ANSWER_S)

    # These run on the WebRTC thread.

    def _show(self, picture: np.ndarray, seconds: float) -> None:
        for _, pictures in self._viewers.values():
            pictures.show(picture, seconds)

    async def _answer(self, offer: str) -> tuple[str, str]:
        # No servers: without this, aiortc asks one on the internet for our address.
        connection = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        viewer, pictures = uuid.uuid4().hex, _Pictures()

        @connection.on("connectionstatechange")
        async def changed() -> None:
            if connection.connectionState in ("failed", "closed"):
                await self._end(viewer)

        try:
            # Before reading the offer, which is when aiortc picks the kind of video.
            connection.addTransceiver(pictures, direction="sendonly").setCodecPreferences(_h264())
            await connection.setRemoteDescription(RTCSessionDescription(offer, "offer"))
            await connection.setLocalDescription(await connection.createAnswer())
        except Exception:
            await connection.close()
            raise
        self._viewers[viewer] = connection, pictures
        return viewer, connection.localDescription.sdp

    async def _end(self, viewer: str) -> None:
        if (gone := self._viewers.pop(viewer, None)) is not None:
            await gone[0].close()


class _Pictures(MediaStreamTrack):
    """One dashboard's video: always the newest picture, skipping any it had no time for."""

    kind = "video"

    def __init__(self) -> None:
        super().__init__()
        self._newest: tuple[np.ndarray, float] | None = None
        self._came = asyncio.Event()

    def show(self, picture: np.ndarray, seconds: float) -> None:
        self._newest = picture, seconds
        self._came.set()

    async def recv(self) -> VideoFrame:
        """The next picture, when there is one (aiortc calls this)."""
        await self._came.wait()
        self._came.clear()
        picture, seconds = self._newest
        # In the encoder's own colors, or it'd convert the frame and lose a request for a whole picture.
        frame = VideoFrame.from_ndarray(picture, format="bgr24").reformat(format="yuv420p")
        frame.pts, frame.time_base = int(seconds * _CLOCK), Fraction(1, _CLOCK)
        return frame


def _h264() -> list:
    """The kinds of video to send: H.264 only, as robots' cameras do, and lost packets again."""
    kinds = RTCRtpSender.getCapabilities("video").codecs
    return [kind for kind in kinds if kind.mimeType in ("video/H264", "video/rtx")]


def _handler(stream: WebRtcStream) -> type[BaseHTTPRequestHandler]:
    """What answers WHEP's requests for ``stream``."""

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        timeout = 10

        def do_POST(self) -> None:
            length = self.headers.get("Content-Length", "")
            if not length.isdecimal() or int(length) > _LONGEST_OFFER:
                self.close_connection = True  # what it sent is still unread
                return self._reply(400)
            offer = self.rfile.read(int(length)).decode(errors="replace")
            if self.path != PATH:
                return self._reply(404)
            try:
                viewer, answer = stream.answer(offer)
            except Exception as error:  # aiortc raises many kinds for an offer it can't use
                logging.warning("DashTest WebRTC camera: can't use a dashboard's offer (%r)", error)
                return self._reply(400)
            self._reply(201, answer.encode(), {"Content-Type": "application/sdp", "Location": f"{PATH}/{viewer}"})

        def do_DELETE(self) -> None:
            stream.hang_up(self.path.removeprefix(f"{PATH}/"))
            self._reply(200)

        def _reply(self, status: int, body: bytes = b"", headers: dict[str, str] | None = None) -> None:
            self.send_response(status)
            for name, value in (headers or {}).items():
                self.send_header(name, value)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format: str, *args: object) -> None:
            """Requests aren't logged."""

    return Handler


def _offer_this_computer() -> None:
    """Have WebRTC offer ``127.0.0.1`` too, so a dashboard here works with no network. aioice leaves it out."""
    found = aioice.ice.get_host_addresses
    if getattr(found, "with_loopback", False):
        return

    def addresses(use_ipv4: bool, use_ipv6: bool) -> list[str]:
        return found(use_ipv4, use_ipv6) + ([_LOOPBACK] if use_ipv4 else [])

    addresses.with_loopback = True
    aioice.ice.get_host_addresses = addresses


def addresses(port: int) -> list[str]:
    """The camera's ``streams``: this computer's addresses, the one only it can use last.

    >>> addresses(8889)[-1]
    'whep:http://127.0.0.1:8889/front'
    """
    hosts = [ip.ip for adapter in ifaddr.get_adapters() for ip in adapter.ips if ip.is_IPv4 and ip.ip != _LOOPBACK]
    return [f"whep:http://{host}:{port}{PATH}" for host in [*hosts, _LOOPBACK]]


def list_camera(inst: ntcore.NetworkTableInstance, name: str, mode: str, port: int) -> list[ntcore.Publisher]:
    """List the camera in NetworkTables, as WPILib's camera server does. Keep what's returned: it's listed until then.

    Args:
        inst: where to list it.
        name: its name on the dashboard.
        mode: what it sends, such as ``640x480 H264 30 fps``.
        port: where its :class:`WebRtcStream` answers.
    """
    table = inst.get_table(f"/CameraPublisher/{name}")
    texts = {"source": "cv:", "description": "WebRTC", "mode": mode}
    lists = {"modes": [mode], "streams": addresses(port)}
    connected = table.get_boolean_topic("connected").publish()
    connected.set(True)
    kept: list[ntcore.Publisher] = [connected]
    for key, text in texts.items():
        kept.append(publisher := table.get_string_topic(key).publish())
        publisher.set(text)
    for key, values in lists.items():
        kept.append(publisher := table.get_string_array_topic(key).publish())
        publisher.set(values)
    return kept
