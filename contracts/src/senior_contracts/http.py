"""HTTP bodies and data; 204 responses have no model and no JSON body."""

from pydantic import ConfigDict, Field

from senior_contracts.base import StrictModel


class LoginBody(StrictModel):
    # //Compatible: FastAPI's original bodies were coercing, extra-forbidden models.
    model_config = ConfigDict(strict=False)
    password: str = Field(min_length=1, max_length=256)


class PairBody(StrictModel):
    model_config = ConfigDict(strict=False)
    code: str = Field(min_length=1, max_length=64)
    name: str = Field(min_length=1, max_length=64)


class SessionData(StrictModel):
    csrf_token: str


class PairingCodeData(StrictModel):
    code: str
    expires_in: int


class PairedDeviceData(StrictModel):
    robot_id: str
    device_token: str


class RobotSummary(StrictModel):
    id: str
    name: str
    online: bool
    reconnecting: bool


class RobotsData(StrictModel):
    robots: list[RobotSummary]


class HttpErrorData(StrictModel):
    detail: str
