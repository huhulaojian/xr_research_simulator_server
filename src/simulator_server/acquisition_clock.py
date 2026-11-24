"""Read-only UTC/monotonic probe, independent of control and robot sessions."""

import json
import socket
import time
import uuid

import grpc
from google.protobuf.wrappers_pb2 import StringValue

SERVICE = "research_acquisition.ResearchAcquisitionService"


class AcquisitionClock:
    def __init__(self, role):
        self.role = role
        self.instance_id = uuid.uuid4().hex
        self.domain = "system_utc/" + socket.gethostname()

    async def probe(self, request, context):
        receive_monotonic = time.monotonic_ns()
        receive_utc = time.time_ns()
        try:
            payload = json.loads(request.value)
            probe_id = payload["probe_id"]
            if not isinstance(probe_id, str) or not 1 <= len(probe_id) <= 100:
                raise ValueError("invalid probe id")
        except (ValueError, TypeError, KeyError):
            await context.abort(grpc.StatusCode.INVALID_ARGUMENT, "invalid clock probe")
        response = {
            "schema_version": "research_clock_reply_v1",
            "probe_id": probe_id,
            "role": self.role,
            "clock_domain_id": self.domain,
            "server_instance_id": self.instance_id,
            "receive_utc_ms": receive_utc / 1e6,
            "receive_monotonic_ns": str(receive_monotonic),
            "resolution_ms": max(time.get_clock_info("time").resolution * 1000, 0.001),
        }
        response["send_monotonic_ns"] = str(time.monotonic_ns())
        response["send_utc_ms"] = time.time_ns() / 1e6
        return StringValue(value=json.dumps(response, separators=(",", ":"), allow_nan=False))


def register_acquisition(server, clock, snapshot=None, import_assets=None):
    handlers = {
        "ProbeClock": grpc.unary_unary_rpc_method_handler(
            clock.probe,
            request_deserializer=StringValue.FromString,
            response_serializer=StringValue.SerializeToString,
        )
    }
    if snapshot is not None:
        handlers["GetSnapshot"] = grpc.unary_unary_rpc_method_handler(
            snapshot,
            request_deserializer=StringValue.FromString,
            response_serializer=StringValue.SerializeToString,
        )
    if import_assets is not None:
        handlers["ImportSimulationAssets"] = grpc.unary_unary_rpc_method_handler(
            import_assets,
            request_deserializer=StringValue.FromString,
            response_serializer=StringValue.SerializeToString,
        )
    server.add_generic_rpc_handlers((grpc.method_handlers_generic_handler(SERVICE, handlers),))
