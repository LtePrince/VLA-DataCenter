from fastapi import APIRouter, Depends, HTTPException, Request, Response

from vla_datacenter.api.home import _NO_STORE, _validate_post
from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm.base import ArmNotReady
from vla_datacenter.drivers.arm.control import ArmBusy
from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.runtime.arm_mode import ModeChange
from vla_datacenter.runtime.collection import Conflict

router = APIRouter(tags=["人工控制"])


@router.post(
    "/api/arms/{side}/mode",
    dependencies=[Depends(_validate_post)],
    summary="人工确认后单次切换一只机械臂的控制来源与运动模式",
)
def switch_mode(side: Side, body: ModeChange, request: Request, response: Response):
    """速度百分比随模式一同下发。仅在收到新的控制来源与运动模式反馈后返回成功。"""
    response.headers.update(_NO_STORE)
    try:
        request.app.state.collection.switch_mode(side, body)
    except (Conflict, ArmBusy, ArmNotReady) as exc:
        raise HTTPException(409, str(exc), headers=_NO_STORE) from exc
    except (FeedbackUnavailable, RuntimeError, OSError) as exc:
        raise HTTPException(
            503, "切换结果未确认，请检查设备反馈", headers=_NO_STORE
        ) from exc
    return {"control_mode": body.control_mode, "mode_feedback": body.mode_feedback}
