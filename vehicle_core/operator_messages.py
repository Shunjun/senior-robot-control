"""Existing normalized operator packets and receipts; no service/agent envelope."""

from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, TypeAdapter


class OperatorModel(BaseModel):
    # //Compatible: normalized Shell packets and Docker inspection tolerate extra fields.
    model_config = ConfigDict(strict=True, extra="ignore", populate_by_name=True)


class DockerMount(OperatorModel):
    kind: str = Field(alias="Type")
    source: str | None = Field(default=None, alias="Source")
    destination: str | None = Field(default=None, alias="Destination")
    writable: bool | None = Field(default=None, alias="RW")


class DockerState(OperatorModel):
    running: bool = Field(alias="Running")


class DockerInspection(OperatorModel):
    mounts: list[DockerMount] = Field(alias="Mounts")
    state: DockerState | None = Field(default=None, alias="State")


class OperatorBinding(OperatorModel):
    host_root: str
    runtime_root: str
    inspection: DockerInspection
    container: str
    docker: str


class DockerReadRequest(OperatorBinding):
    properties: str = ""
    action: Literal["metadata", "unit", "preview", "install", "doctor", "start-check"]


class DeploymentArtifact(OperatorModel):
    name: str
    device: int
    inode: int


class DockerRollbackRequest(OperatorBinding):
    action: Literal["rollback"]
    receipt: list[DeploymentArtifact]


class DockerPairRequest(OperatorBinding):
    action: Literal["pair", "pair-preflight"]
    cloud_url: str
    name: str


class DockerStatusRequest(OperatorBinding):
    action: Literal["status"]
    properties: str | None
    event: str | None


class OperatorMetadata(OperatorModel):
    unit: str
    user: bool


DockerOperatorRequest = (
    DockerReadRequest | DockerRollbackRequest | DockerPairRequest | DockerStatusRequest
)
DOCKER_OPERATOR_REQUEST = TypeAdapter(
    Annotated[DockerOperatorRequest, Field(discriminator="action")]
)
