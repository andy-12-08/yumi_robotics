"""Bridge utility: stop the current Isaac Sim timeline."""

import omni.timeline


omni.timeline.get_timeline_interface().stop()
