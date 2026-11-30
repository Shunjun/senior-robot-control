"""Shared video protocol DTOs."""

from typing import Literal

from pydantic import Field

from senior_contracts.base import StrictModel
from senior_contracts.manual import EmptyPayload
from senior_contracts.transport import EnvelopeBase

MAX_SDP_CHARS = 16384
MAX_CANDIDATE_CHARS = 512


class SdpPayload(StrictModel):
    sdp: str = Field(min_length=1, max_length=MAX_SDP_CHARS)


class CandidatePayload(StrictModel):
    candidate: str = Field(min_length=1, max_length=MAX_CANDIDATE_CHARS, pattern=r"^candidate:")


class VideoSdpEnvelope(EnvelopeBase):
    """Video signaling. The controller sends the offer; the vehicle sends the answer."""

    type: Literal["video.offer", "video.answer"]
    payload: SdpPayload


class VideoCandidateEnvelope(EnvelopeBase):
    """An ICE candidate, in either direction."""

    type: Literal["video.candidate"]
    payload: CandidatePayload


class VideoCloseEnvelope(EnvelopeBase):
    """Ends the video of one signaling id. The relay sends it when the viewer goes away."""

    type: Literal["video.close"]
    payload: EmptyPayload


class VideoOfferRequest(VideoSdpEnvelope):
    type: Literal["video.offer"]


class VideoAnswerRequest(VideoSdpEnvelope):
    type: Literal["video.answer"]
