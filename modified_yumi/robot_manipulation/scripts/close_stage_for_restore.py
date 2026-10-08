"""Close USD so its large binary layer can be replaced from backup."""
import omni.usd
omni.usd.get_context().close_stage()
CONNECTOR_RESULT = {"accepted": True}
