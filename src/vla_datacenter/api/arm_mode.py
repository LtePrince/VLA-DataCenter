from typing import Annotated

from fastapi import APIRouter, Depends, HTTPException, Response

from vla_datacenter.api.dependencies import get_arm_manager
from vla_datacenter.api.validation import NO_STORE, validate_post
from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm.base import ArmNotReady
from vla_datacenter.drivers.arm.control import ArmBusy
from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.runtime.arm import ArmInitialization, ArmManager
from vla_datacenter.runtime.arm_mode import ModeChange
from vla_datacenter.runtime.resources import Conflict

router = APIRouter(tags=["人工控制"])


@router.post(
    "/api/arms/{side}/initialize",
    dependencies=[Depends(validate_post)],
    summary="人工确认后初始化所选机械臂并短时原位保持",
)
def initialize_arm(
    side: Side,
    body: ArmInitialization,
    response: Response,
    arms: Annotated[ArmManager, Depends(get_arm_manager)],
):
    """核验反馈，按需使能并执行一秒 MIT 原位保持。结束时停止发送并释放锁。"""
    response.headers.update(NO_STORE)
    try:
        arms.initialize_arm(side, body)
    except (Conflict, ArmBusy, ArmNotReady) as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
    except (RuntimeError, OSError) as exc:
        raise HTTPException(
            503, "机械臂初始化结果未确认，请核对现场状态", headers=NO_STORE
        ) from exc
    return {
        "side": side,
        "initialized": True,
        "control_mode": "CAN_CTRL",
        "mode_feedback": "MOVE_MIT",
    }


@router.post(
    "/api/arms/{side}/mode",
    dependencies=[Depends(validate_post)],
    summary="人工确认后单次切换一只机械臂的控制来源与运动模式",
)
def switch_mode(
    side: Side,
    body: ModeChange,
    response: Response,
    arms: Annotated[ArmManager, Depends(get_arm_manager)],
):
    """速度百分比随模式一同下发。仅在收到新的控制来源与运动模式反馈后返回成功。"""
    response.headers.update(NO_STORE)
    try:
        arms.switch_mode(side, body)
    except (Conflict, ArmBusy, ArmNotReady) as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
    except (FeedbackUnavailable, RuntimeError, OSError) as exc:
        raise HTTPException(
            503, "切换结果未确认，请检查设备反馈", headers=NO_STORE
        ) from exc
    return {"control_mode": body.control_mode, "mode_feedback": body.mode_feedback}
