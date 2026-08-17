"""Remove obsolete green placement markers from the currently open stage."""

import omni.usd


stage = omni.usd.get_context().get_stage()
for path in ("/World/Stage4_Place_Target", "/World/Stage4B_Place_Target"):
    if stage.GetPrimAtPath(path):
        stage.RemovePrim(path)
