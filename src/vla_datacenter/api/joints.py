from dataclasses import dataclass
from typing import Annotated

from fastapi import APIRouter, Depends, HTTPException, Request, Response

from vla_datacenter.api.dependencies import get_arm_manager
from vla_datacenter.api.validation import NO_STORE, validate_origin
from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.drivers.arm.parameters import ParameterUnavailable
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.arm_mode import mode_issue
from vla_datacenter.runtime.joints import JointSnapshot
from vla_datacenter.runtime.parameters import ParameterSnapshot, QueryBusy
from vla_datacenter.runtime.readiness import startup_issue

router = APIRouter(tags=["机械臂状态"])


@dataclass(frozen=True)
class JointStatus(JointSnapshot):
    startup_issue: str | None
    mode_issue: str | None


@router.get(
    "/api/arms/{side}/joints",
    summary="读取单臂七轴关节反馈和末端位姿",
    responses={503: {"description": "CAN 通道或完整七轴反馈暂不可用"}},
)
def joints(
    side: Side,
    response: Response,
    arms: Annotated[ArmManager, Depends(get_arm_manager)],
) -> JointStatus:
    """被动读取关节角度、速度、估算力矩、使能、电机诊断和控制器状态。

    每轴分别返回母线电流和有符号电机电流（毫安）、母线电压（伏）、
    驱动与电机温度（摄氏度）及驱动保护标志，缺失的反馈为 null。
    末端法兰在基座坐标系中的位置以米表示，姿态按 Rx、Ry、Rz 返回弧度。
    startup_issue 是该臂当前未满足的启动条件。为 null 时仍需复核双臂锁与任务条件。
    mode_issue 是人工切换控制来源与运动模式的单臂限制原因。
    三组位姿反馈不完整或无效时，位置和姿态同时返回 null。
    """
    response.headers.update(NO_STORE)
    try:
        snapshot = arms.read_joints(side)
        return JointStatus(
            **vars(snapshot),
            startup_issue=startup_issue(snapshot),
            mode_issue=mode_issue(snapshot),
        )
    except FeedbackUnavailable as exc:
        raise HTTPException(status_code=503, detail=str(exc), headers=NO_STORE) from exc


@router.post(
    "/api/arms/{side}/parameters",
    summary="手动读取单臂关节限制、碰撞等级与末端参数",
    responses={
        400: {"description": "该查询不接受参数或请求体"},
        403: {"description": "禁止跨源请求"},
        429: {"description": "当前侧正在查询或刷新过快"},
        503: {"description": "通道不可用或没有参数应答"},
    },
)
def parameters(
    side: Side,
    request: Request,
    response: Response,
    arms: Annotated[ArmManager, Depends(get_arm_manager)],
) -> ParameterSnapshot:
    """发送固定的 NERO 参数查询帧，不申请控制权，不配置设备。

    返回本次读取的最后有效应答时间（Unix 秒）和七轴及法兰参数。
    部分应答缺失时对应值为 null。每只臂每秒最多发起一次查询。
    """
    headers = NO_STORE.copy()
    validate_origin(request)
    if (
        request.query_params
        or request.headers.get("content-length", "0") != "0"
        or "transfer-encoding" in request.headers
    ):
        raise HTTPException(400, "该查询不接受参数或请求体", headers=headers)
    response.headers.update(headers)
    try:
        return arms.query_parameters(side)
    except QueryBusy as exc:
        headers["Retry-After"] = "1"
        raise HTTPException(429, str(exc), headers=headers) from exc
    except ParameterUnavailable as exc:
        raise HTTPException(503, str(exc), headers=headers) from exc
