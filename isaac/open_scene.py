import asyncio
import sys

import omni.usd


async def _open(path):
    await omni.usd.get_context().open_stage_async(path)


asyncio.ensure_future(_open(sys.argv[1]))
