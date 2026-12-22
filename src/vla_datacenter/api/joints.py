from fastapi import APIRouter, HTTPException, Response

from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.runtime.joints import JointSnapshot, Side, read_joints

router = APIRouter(tags=["机械臂状态"])


@router.get(
    "/api/arms/{side}/joints",
    summary="读取单臂七轴关节反馈和末端位姿",
    responses={503: {"description": "CAN 通道或完整七轴反馈暂不可用"}},
)
def joints(side: Side, response: Response) -> JointSnapshot:
    """被动读取关节角度、速度、估算力矩、使能和控制器状态。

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
