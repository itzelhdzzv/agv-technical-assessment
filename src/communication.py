"""Interchangeable telemetry transports: console, file, MQTT and HTTP."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional


class Publisher:
    def publish(self, topic: str, payload: Dict[str, Any]) -> None:
        raise NotImplementedError

    def close(self) -> None:
        """Release the connection or file. Optional for subclasses."""


class ConsolePublisher(Publisher):
    def __init__(self, verbose: bool = False, stream=sys.stdout) -> None:
        self.verbose = verbose
        self.stream = stream

    def publish(self, topic: str, payload: Dict[str, Any]) -> None:
        if topic.endswith("/telemetry") and not self.verbose:
            return

        if topic.endswith("/events"):
            icon = {"INFO": "  ", "WARNING": "! ", "CRITICAL": "!!"}.get(
                str(payload.get("severity")), "  ")
            self.stream.write(
                f"{icon} [t={payload.get('tick'):>4}] "
                f"{payload.get('code')}: {payload.get('message')}\n")
        else:
            self.stream.write(f"   {topic} {json.dumps(payload, default=str)}\n")


class JsonLinesPublisher(Publisher):
    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = self.path.open("w", encoding="utf-8")

    def publish(self, topic: str, payload: Dict[str, Any]) -> None:
        record = {"topic": topic, **payload}
        self._fh.write(json.dumps(record, default=str) + "\n")

    def close(self) -> None:
        if not self._fh.closed:
            self._fh.close()


class MqttPublisher(Publisher):
    def __init__(self, host: str = "localhost", port: int = 1883,
                 client_id: str = "agv-sim", qos: int = 0) -> None:
        try:
            import paho.mqtt.client as mqtt
        except ImportError as exc:
            raise RuntimeError(
                "MQTT transport requires paho-mqtt. Install it with "
                "'pip install paho-mqtt', or run with --transport file."
            ) from exc

        self.qos = qos
        self._client = mqtt.Client(client_id=client_id)
        self._client.connect(host, port, keepalive=30)
        self._client.loop_start()

    def publish(self, topic: str, payload: Dict[str, Any]) -> None:
        self._client.publish(topic, json.dumps(payload, default=str), qos=self.qos)

    def close(self) -> None:
        self._client.loop_stop()
        self._client.disconnect()


class HttpPublisher(Publisher):
    def __init__(self, endpoint: str, timeout: float = 2.0) -> None:
        self.endpoint = endpoint
        self.timeout = timeout

    def publish(self, topic: str, payload: Dict[str, Any]) -> None:
        from urllib import request

        body = json.dumps({"topic": topic, **payload}, default=str).encode("utf-8")
        req = request.Request(
            self.endpoint, data=body,
            headers={"Content-Type": "application/json"}, method="POST")
        with request.urlopen(req, timeout=self.timeout):
            pass


class CompositePublisher(Publisher):
    def __init__(self, publishers: List[Publisher]) -> None:
        self.publishers = publishers

    def publish(self, topic: str, payload: Dict[str, Any]) -> None:
        for publisher in self.publishers:
            publisher.publish(topic, payload)

    def close(self) -> None:
        for publisher in self.publishers:
            publisher.close()


class TelemetryBus:
    """Publishes on agv/{vehicle_id}/telemetry, /events and /mission."""

    def __init__(self, publisher: Publisher, vehicle_id: str = "agv-01") -> None:
        self.publisher = publisher
        self.vehicle_id = vehicle_id

    def _topic(self, channel: str) -> str:
        return f"agv/{self.vehicle_id}/{channel}"

    def telemetry(self, status: Dict[str, Any]) -> None:
        self.publisher.publish(self._topic("telemetry"), status)

    def event(self, event: Dict[str, Any]) -> None:
        self.publisher.publish(self._topic("events"), event)

    def mission(self, payload: Dict[str, Any]) -> None:
        self.publisher.publish(self._topic("mission"), payload)

    def close(self) -> None:
        self.publisher.close()


def build_publisher(transport: str, log_path: str | Path,
                    broker: str = "localhost", endpoint: Optional[str] = None,
                    verbose: bool = False) -> Publisher:
    console = ConsolePublisher(verbose=verbose)

    if transport == "console":
        return console
    if transport == "file":
        return CompositePublisher([console, JsonLinesPublisher(log_path)])
    if transport == "mqtt":
        return CompositePublisher([console, MqttPublisher(host=broker)])
    if transport == "http":
        if not endpoint:
            raise ValueError("--endpoint is required for the http transport")
        return CompositePublisher([console, HttpPublisher(endpoint)])

    raise ValueError(f"Unknown transport: {transport}")
