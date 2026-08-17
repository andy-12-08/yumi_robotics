"""Non-transmitting ABB YuMi command translation for offline commissioning."""

from typing import Optional, Tuple

from pydantic import BaseModel, Field

from .control import RobotCommand


class AbbYuMiSetpoint(BaseModel):
    axes_deg: Tuple[float, float, float, float, float, float, float]
    gripper_opening_mm: float = Field(ge=0.0, le=50.0)


class AbbTransportConfig(BaseModel):
    host: str
    rws_port: int = Field(default=80, ge=1, le=65535)
    egm_port: int = Field(default=6510, ge=1, le=65535)
    robotware_major: int = Field(ge=6, le=7)
    mechanism: str = "ROB_R"


class AbbControllerState(BaseModel):
    authenticated: bool = False
    motors_on: bool = False
    automatic_mode: bool = False
    rapid_running: bool = False
    egm_configured: bool = False
    safety_chain_ok: bool = False


class AbbCommissioningDecision(BaseModel):
    allowed: bool
    reason: Optional[str] = None


class AbbCommissioningGate:
    """Fail-closed readiness contract for a future RWS/EGM transport."""

    def check(self, state: AbbControllerState) -> AbbCommissioningDecision:
        checks = (
            (state.authenticated, "rws_not_authenticated"),
            (state.motors_on, "motors_off"),
            (state.automatic_mode, "controller_not_in_automatic_mode"),
            (state.rapid_running, "rapid_not_running"),
            (state.egm_configured, "egm_not_configured"),
            (state.safety_chain_ok, "controller_safety_chain_not_ok"),
        )
        for ready, reason in checks:
            if not ready:
                return AbbCommissioningDecision(allowed=False, reason=reason)
        return AbbCommissioningDecision(allowed=True)


class AbbDryRunController:
    """Records ABB-formatted setpoints and deliberately has no transport."""

    def __init__(self):
        self.commands = []

    def translate(self, command: RobotCommand) -> AbbYuMiSetpoint:
        # The simulator command uses signed finger-joint position; clamp the
        # physical opening representation to a non-negative millimetre value.
        opening_mm = max(0.0, float(command.gripper.opening_m) * 1000.0)
        return AbbYuMiSetpoint(
            axes_deg=tuple(float(value) for value in command.arm.positions_deg),
            gripper_opening_mm=opening_mm,
        )

    def apply(self, command: RobotCommand) -> AbbYuMiSetpoint:
        setpoint = self.translate(command)
        self.commands.append(setpoint)
        return setpoint

    def connect(self):
        raise RuntimeError("Dry-run adapter cannot connect or transmit to ABB hardware")
