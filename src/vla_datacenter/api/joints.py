from fastapi import APIRouter, HTTPException, Request, Response

from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.drivers.arm.parameters import ParameterUnavailable
from vla_datacenter.runtime.joints import JointSnapshot, read_joints
from vla_datacenter.runtime.parameters import (
    ParameterSnapshot,
    QueryBusy,
    query_parameters,
)

router = APIRouter(tags=["机械臂状态"])


@router.get(
    "/api/arms/{side}/joints",
    summary="读取单臂七轴关节反馈和末端位姿",
    responses={503: {"description": "CAN 通道或完整七轴反馈暂不可用"}},
)
def joints(side: Side, response: Response) -> JointSnapshot:
    """被动读取关节角度、速度、估算力矩、使能、电机诊断和控制器状态。

    每轴分别返回母线电流和有符号电机电流（毫安）、母线电压（伏）、
    驱动与电机温度（摄氏度）及驱动保护标志，缺失的反馈为 null。
    末端法兰在基座坐标系中的位置以米表示，姿态按 Rx、Ry、Rz 返回弧度。
    三组位姿反馈不完整或无效时，位置和姿态同时返回 null。
    """
    response.headers["Cache-Control"] = "no-store"
    try:
        return read_joints(side)
    except FeedbackUnavailable as exc:
        raise HTTPException(
            status_code=503, detail=str(exc), headers={"Cache-Control": "no-store"}
        ) from exc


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
def parameters(side: Side, request: Request, response: Response) -> ParameterSnapshot:
    """发送固定的 NERO 参数查询帧，不申请控制权，不配置设备。

    返回本次读取的最后有效应答时间（Unix 秒）和七轴及法兰参数。
    部分应答缺失时对应值为 null。每只臂每秒最多发起一次查询。
    """
    headers = {"Cache-Control": "no-store"}
    origin = request.headers.get("origin")
    if (
        origin is not None and origin != f"{request.url.scheme}://{request.url.netloc}"
    ) or request.headers.get("sec-fetch-site") == "cross-site":
        raise HTTPException(403, "禁止跨源请求", headers=headers)
    if (
        request.query_params
        or request.headers.get("content-length", "0") != "0"
        or "transfer-encoding" in request.headers
    ):
        raise HTTPException(400, "该查询不接受参数或请求体", headers=headers)
    response.headers.update(headers)
    try:
        return query_parameters(side)
    except QueryBusy as exc:
        headers["Retry-After"] = "1"
        raise HTTPException(429, str(exc), headers=headers) from exc
    except ParameterUnavailable as exc:
        raise HTTPException(503, str(exc), headers=headers) from exc
