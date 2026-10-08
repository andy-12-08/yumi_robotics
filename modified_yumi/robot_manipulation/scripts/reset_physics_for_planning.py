import asyncio, builtins
import omni.kit.app, omni.timeline

async def reset():
    timeline=omni.timeline.get_timeline_interface()
    timeline.stop()
    for _ in range(3):
        await omni.kit.app.get_app().next_update_async()

builtins._reset_physics_for_planning=asyncio.ensure_future(reset())
CONNECTOR_RESULT={"accepted":True}
