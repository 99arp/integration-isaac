from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable

from textual.app import App, ComposeResult
from textual.containers import Horizontal, Vertical, VerticalScroll
from textual.message import Message
from textual.widgets import Label, RichLog


@dataclass(frozen=True)
class _Stream:
    tab_id: str
    title: str


class LogMux(App):
    """Terminal log multiplexer (panes). Start it with `run_async()`."""
    CSS = """
    Horizontal.log-grid {
        height: 100%;
    }

    VerticalScroll.log-column {
        width: 1fr;
        height: 100%;
    }

    .log-pane {
        border: round $surface;
        padding: 0 1;
        margin: 1 0;
    }

    .log-title {
        text-style: bold;
        padding: 0 0 1 0;
    }

    .log-pane RichLog {
        height: 10;
    }
    """

    class Line(Message):
        def __init__(self, stream: str, text: str) -> None:
            super().__init__()
            self.stream = stream
            self.text = text

    def __init__(self, stream_names: Iterable[str], *, title: str = "LogMux") -> None:
        super().__init__()
        self.title = title
        self._streams: Dict[str, _Stream] = {}
        for name in stream_names:
            tab_id = self._safe_id(name)
            self._streams[name] = _Stream(tab_id=tab_id, title=name)

    @staticmethod
    def _safe_id(name: str) -> str:
        # Textual IDs must be CSS-ish. Keep it simple.
        out = []
        for c in name:
            out.append(c.lower() if c.isalnum() else "_")
        return "s_" + "".join(out)

    def compose(self) -> ComposeResult:
        stream_items = list(self._streams.items())
        left_items = stream_items[::2]
        right_items = stream_items[1::2]

        with Horizontal(classes="log-grid"):
            with VerticalScroll(classes="log-column"):
                for stream_name, meta in left_items:
                    with Vertical(id=f"pane_{meta.tab_id}", classes="log-pane"):
                        yield Label(meta.title, classes="log-title")
                        # RichLog is made for realtime append via .write() :contentReference[oaicite:1]{index=1}
                        yield RichLog(id=f"log_{meta.tab_id}", wrap=True, highlight=False, markup=False)
            with VerticalScroll(classes="log-column"):
                for stream_name, meta in right_items:
                    with Vertical(id=f"pane_{meta.tab_id}", classes="log-pane"):
                        yield Label(meta.title, classes="log-title")
                        # RichLog is made for realtime append via .write() :contentReference[oaicite:1]{index=1}
                        yield RichLog(id=f"log_{meta.tab_id}", wrap=True, highlight=False, markup=False)

    def write(self, stream: str, text: str) -> None:
        """Thread-safe-ish entry point: post a message, UI updates happen in app loop."""
        # If you ever call this from a non-Textual thread, post_message is the safe route.
        self.post_message(self.Line(stream, text))

    def on_log_mux_line(self, msg: "LogMux.Line") -> None:
        meta = self._streams.get(msg.stream)
        if meta is None:
            return
        log = self.query_one(f"#log_{meta.tab_id}", RichLog)
        log.write(msg.text)  # appends to the log :contentReference[oaicite:2]{index=2}
        try:
            # Ensure latest message is visible even in small windows
            log.scroll_end(animate=False)
        except Exception:
            pass
