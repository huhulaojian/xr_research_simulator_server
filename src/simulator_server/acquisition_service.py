"""Read-only asset metadata and clock probes on the existing simulation port."""

import asyncio
import json

import grpc
from google.protobuf.wrappers_pb2 import StringValue

from simulator_server.acquisition_clock import AcquisitionClock, register_acquisition


def register_metadata(server, config, engine):
    clock = AcquisitionClock("simulation")

    async def snapshot(request, context):
        try:
            manifest = await asyncio.to_thread(engine.acquisition_asset_manifest)
            manifest["metadata"]["clock_domain_id"] = clock.domain
            return StringValue(value=json.dumps(manifest, default=str, allow_nan=False))
        except (RuntimeError, KeyError, OSError, ValueError) as error:
            await context.abort(grpc.StatusCode.FAILED_PRECONDITION, str(error))

    register_acquisition(server, clock, snapshot)
